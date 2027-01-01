// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold

#include <linux/cleanup.h>
#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>
#include "q6afe.h"
#include "q6core.h"
#include "q6cvp.h"
#include "q6cvs.h"
#include "q6mvm.h"
#include "q6voice-cal.h"
#include "q6voice-common.h"

#define VSS_IVOCPROC_TOPOLOGY_ID_TX_SM_ECNS		0x00010F71
#define VSS_IVOCPROC_TOPOLOGY_ID_TX_SM_ECNS_V2		0x00010F89
#define VSS_IVOCPROC_TOPOLOGY_ID_TX_DM_FLUENCE		0x00010F72
#define VSS_IVOCPROC_TOPOLOGY_ID_RX_DEFAULT		0x00010F77

/* Echo cancellers of the topologies above, and the switch all modules have */
#define VOICE_MODULE_SM_ECNS_V2				0x00010F1F
#define VOICE_MODULE_DM_FLUENCE				0x00010EE1
#define VOICE_PARAM_MOD_ENABLE				0x00010E00

/*
 * The echo canceller passes the uplink through when it was switched on before
 * the call was answered, it has to be switched off and on again. That works
 * once the audio of the call flows. An outgoing call has its path since the
 * dialing; an incoming one gets it with the answer, and the ports may start
 * again within the first seconds.
 */
#define Q6VOICE_EC_ANSWER_DELAY_MS	1000
#define Q6VOICE_EC_START_DELAY_MS	3000
/* Off and on within one frame has no effect */
#define Q6VOICE_EC_STEP_MS		1000

/*
 * Userspace switches the output and its port one after the other. Wait for
 * both before a running call gets another calibration.
 */
#define Q6VOICE_RETUNE_DELAY_MS		500

/*
 * When a path does not start again within a call, nobody else notices. Try
 * again after this time, doubled with each of the limited number of retries.
 */
#define Q6VOICE_RETRY_DELAY_MS		500
#define Q6VOICE_MAX_RETRIES		5

struct q6voice_tuning {
	unsigned int settings[Q6VOICE_NUM_SETTINGS];
};

enum q6voice_ec_step {
	Q6VOICE_EC_IDLE,
	Q6VOICE_EC_OFF,
	Q6VOICE_EC_ON,
	Q6VOICE_EC_CALIBRATE,
};

struct q6voice_path_runtime {
	struct q6voice_session *sessions[Q6VOICE_SERVICE_COUNT];
	unsigned int started;
	/* the vocproc is attached to the ports and the voice session runs */
	bool active;
	/*
	 * the path did not start again within the call or did so without one
	 * of its ports, and the retries so far
	 */
	bool restart_failed;
	unsigned int retries;
	/* what the running vocproc was asked for, and its calibration if any */
	struct q6voice_tuning tuning;
	const struct firmware *cal_fw;
	struct q6voice_cal cal;
	/* module ID of the echo canceller if the calibration switches it on */
	u32 ec_module;
	unsigned long started_at;
	/* next step of the restart of the echo canceller and when it is due */
	enum q6voice_ec_step ec_step;
	unsigned long ec_due;
};

struct q6voice_path {
	struct q6voice *v;

	enum q6voice_path_type type;
	int tx_port, rx_port;
	u32 tx_topo, rx_topo;
	/* Serialize access to voice path session */
	struct mutex lock;
	struct q6voice_path_runtime *runtime;
	struct delayed_work retune_work;
	struct delayed_work ec_work;
};

struct q6voice {
	struct device *dev;
	bool cvd_v2_3;
	/* Directory of the calibration files, NULL if there are none */
	const char *cal_path;
	const struct q6voice_port_ops *port_ops;
	void *port_priv;
	/* Protects the settings, taken inside the lock of a path */
	struct mutex settings_lock;
	struct q6voice_tuning tuning;
	bool call_active;
	bool tx_mute;
	struct q6voice_path paths[Q6VOICE_PATH_COUNT];
};

static struct q6voice_session *session_create_v3(enum q6voice_path_type type,
						 const struct q6cvp_config *cfg)
{
	struct q6voice_session *cvp;
	int ret;

	cvp = q6cvp_session_create_v3(type, cfg);
	if (IS_ERR(cvp))
		return cvp;

	ret = q6cvp_send_channel_info(cvp, Q6CVP_RX, &cfg->rx);
	if (!ret)
		ret = q6cvp_send_channel_info(cvp, Q6CVP_TX, &cfg->tx);
	if (!ret && cfg->ec_ref)
		ret = q6cvp_send_channel_info(cvp, Q6CVP_EC_REF, &cfg->rx);
	if (!ret)
		ret = q6cvp_send_media_format(cvp, Q6CVP_RX, cfg->rx_port,
					      &cfg->rx);
	if (!ret)
		ret = q6cvp_send_media_format(cvp, Q6CVP_TX, cfg->tx_port,
					      &cfg->tx);
	if (!ret && cfg->ec_ref)
		ret = q6cvp_send_media_format(cvp, Q6CVP_EC_REF, cfg->rx_port,
					      &cfg->rx);
	if (!ret)
		ret = q6cvp_topology_commit(cvp);
	if (ret) {
		q6voice_session_release(cvp);
		return ERR_PTR(ret);
	}

	return cvp;
}

/* The vocproc with the topologies set for the path, without calibration */
static struct q6voice_session *q6voice_create_default_cvp(struct q6voice_path *p)
{
	struct q6cvp_config cfg = {
		.tx_port = q6afe_get_port_id(p->tx_port),
		.rx_port = q6afe_get_port_id(p->rx_port),
		.tx_topo = p->tx_topo,
		.rx_topo = p->rx_topo,
		.tx = {
			.rate = 48000,
			.num_channels = 1,
			.channel_map = { Q6CVP_CHANNEL_FL },
		},
		.rx = {
			.rate = 48000,
			.num_channels = 2,
			.channel_map = { Q6CVP_CHANNEL_FL, Q6CVP_CHANNEL_FL },
		},
	};

	if (p->v->cvd_v2_3)
		return session_create_v3(p->type, &cfg);

	return q6cvp_session_create(p->type, cfg.tx_port, cfg.rx_port,
				    cfg.tx_topo, cfg.rx_topo);
}

static const char * const q6voice_output_names[] = {
	[Q6VOICE_OUTPUT_EARPIECE] = "earpiece",
	[Q6VOICE_OUTPUT_SPEAKER] = "speaker",
	[Q6VOICE_OUTPUT_HEADPHONES] = "headphones",
	[Q6VOICE_OUTPUT_HEADSET] = "headset",
	[Q6VOICE_OUTPUT_BLUETOOTH] = "bluetooth",
};

static const char * const q6voice_band_names[] = {
	[Q6VOICE_BAND_NARROW] = "nb",
	[Q6VOICE_BAND_WIDE] = "wb",
};

/* The current settings, without differences that do not matter */
static void q6voice_get_tuning(struct q6voice *v, struct q6voice_tuning *t)
{
	mutex_lock(&v->settings_lock);
	*t = v->tuning;
	mutex_unlock(&v->settings_lock);

	switch (t->settings[Q6VOICE_OUTPUT]) {
	case Q6VOICE_OUTPUT_NONE:
		memset(t, 0, sizeof(*t));
		break;
	case Q6VOICE_OUTPUT_HEADSET:
	case Q6VOICE_OUTPUT_BLUETOOTH:
		/* These have a single microphone of their own */
		t->settings[Q6VOICE_MICROPHONES] = Q6VOICE_MICROPHONES_ONE;
		break;
	}
}

static void q6voice_put_cal(struct q6voice_path_runtime *rt)
{
	release_firmware(rt->cal_fw);
	rt->cal_fw = NULL;
}

/* The vocproc runs topologies that are not built into the DSP */
static bool q6voice_is_custom(const struct q6voice_path_runtime *rt)
{
	return rt->cal_fw && rt->cal.tx_topo;
}

/* The topologies of the phone are not built into the DSP, it has to get them */
static int q6voice_register_topologies(struct q6voice_path *p)
{
	struct device *dev = p->v->dev;
	const struct firmware *fw;
	int ret;

	char *name __free(kfree) =
		kasprintf(GFP_KERNEL, "%s/topologies.bin", p->v->cal_path);
	if (!name)
		return -ENOMEM;

	ret = request_firmware_direct(&fw, name, dev);
	if (!ret) {
		ret = q6core_register_topologies(fw->data, fw->size);
		release_firmware(fw);
	}
	if (ret)
		dev_warn(dev, "path %d: the DSP did not get the topologies of %s: %d\n",
			 p->type, name, ret);

	return ret;
}

static int q6voice_load_cal(struct q6voice_path *p, unsigned int num_mics,
			    bool custom)
{
	struct q6voice_path_runtime *rt = p->runtime;
	const unsigned int *settings = rt->tuning.settings;
	struct device *dev = p->v->dev;
	const struct firmware *fw;
	int ret;

	char *name __free(kfree) =
		kasprintf(GFP_KERNEL, "%s/%s%s-%umic-%s.bin", p->v->cal_path,
			  custom ? "custom-" : "",
			  q6voice_output_names[settings[Q6VOICE_OUTPUT]],
			  num_mics,
			  q6voice_band_names[settings[Q6VOICE_BAND]]);
	if (!name)
		return -ENOMEM;

	/* Never wait for userspace here, the call is starting */
	ret = request_firmware_direct(&fw, name, dev);
	if (ret == -ENOENT && custom) {
		dev_dbg(dev, "path %d: no %s\n", p->type, name);
		return ret;
	}
	if (ret) {
		dev_warn(dev, "path %d: calibration %s not loaded: %d\n",
			 p->type, name, ret);
		return ret;
	}

	ret = q6voice_cal_init(&rt->cal, fw->data, fw->size);
	if (!ret && custom != !!rt->cal.tx_topo)
		ret = -EINVAL;
	if (ret) {
		dev_warn(dev, "path %d: calibration %s (%zu bytes) is invalid\n",
			 p->type, name, fw->size);
		release_firmware(fw);
		return ret;
	}

	dev_dbg(dev, "path %d: calibration %s has %u parameters\n",
		p->type, name, rt->cal.num_params);
	rt->cal_fw = fw;

	return 0;
}

static bool q6voice_cal_enables(const struct q6voice_cal *cal, u32 module_id)
{
	struct q6voice_cal_iter iter = {};
	struct q6voice_cal_param param;

	while (q6voice_cal_next(cal, &iter, &param)) {
		if (param.module_id == module_id &&
		    param.param_id == VOICE_PARAM_MOD_ENABLE)
			return memchr_inv(param.data, 0, param.size);
	}

	return false;
}

/*
 * A module that refuses a parameter keeps its default, that is no reason to
 * give up on the others. No answer at all is.
 *
 * With @restart, leave out the switch of the echo canceller.
 *
 * Return: the number of refused parameters, or an error if none was accepted.
 */
static int q6voice_send_cal(struct q6voice_path *p, struct q6voice_session *cvp,
			    bool restart)
{
	struct q6voice_path_runtime *rt = p->runtime;
	struct q6voice_cal_iter iter = {};
	struct q6voice_cal_param param;
	unsigned int accepted = 0;
	int ret;

	while (q6voice_cal_next(&rt->cal, &iter, &param)) {
		if (restart && param.module_id == rt->ec_module &&
		    param.param_id == VOICE_PARAM_MOD_ENABLE)
			continue;

		ret = q6cvp_set_param(cvp, param.module_id, param.param_id,
				      param.data, param.size);
		if (!ret)
			accepted++;
		else if (ret != -EIO)
			return ret;
	}

	dev_dbg(p->v->dev, "path %d: DSP took %u of %u parameters\n",
		p->type, accepted, rt->cal.num_params);

	return accepted ? rt->cal.num_params - accepted : -EIO;
}

static int q6voice_port_format(struct q6voice_path *p, int port,
			       unsigned int *rate, unsigned int *channels)
{
	struct q6voice *v = p->v;
	int ret = -ENODEV;

	*rate = 48000;
	*channels = 2;

	if (v->port_ops)
		ret = v->port_ops->get_format(v->port_priv, port, rate,
					      channels);
	if (ret)
		dev_dbg(v->dev, "path %d: format of port %d unknown: %d\n",
			p->type, port, ret);

	return ret;
}

static void q6voice_init_format(struct q6cvp_format *fmt, unsigned int rate,
				unsigned int channels)
{
	fmt->rate = rate;
	if (channels < 2) {
		fmt->num_channels = 1;
		fmt->channel_map[0] = Q6CVP_CHANNEL_FC;
	} else {
		fmt->num_channels = 2;
		fmt->channel_map[0] = Q6CVP_CHANNEL_FL;
		fmt->channel_map[1] = Q6CVP_CHANNEL_FR;
	}
}

/*
 * The vocproc with a calibration and the topology that belongs to it. The RX
 * port serves as echo reference: with the internal one the echo canceller of
 * these topologies gets no reference signal.
 */
static struct q6voice_session *
q6voice_create_tuned_cvp(struct q6voice_path *p, unsigned int num_mics,
			 bool custom)
{
	struct q6cvp_config cfg = {
		.tx_port = q6afe_get_port_id(p->tx_port),
		.rx_port = q6afe_get_port_id(p->rx_port),
		.tx_topo = num_mics == 2 ? VSS_IVOCPROC_TOPOLOGY_ID_TX_DM_FLUENCE
					 : VSS_IVOCPROC_TOPOLOGY_ID_TX_SM_ECNS_V2,
		.rx_topo = VSS_IVOCPROC_TOPOLOGY_ID_RX_DEFAULT,
		.ec_ref = true,
	};
	struct device *dev = p->v->dev;
	struct q6voice_session *cvp;
	unsigned int rate, channels;
	u32 ec_module;
	int ret;

	ret = q6voice_load_cal(p, num_mics, custom);
	if (ret)
		return ERR_PTR(ret);

	ec_module = num_mics == 2 ? VOICE_MODULE_DM_FLUENCE
				  : VOICE_MODULE_SM_ECNS_V2;
	if (custom) {
		cfg.tx_topo = p->runtime->cal.tx_topo;
		cfg.rx_topo = p->runtime->cal.rx_topo;
		/* These modules need the calibration again, but no restart */
		ec_module = 0;

		ret = q6voice_register_topologies(p);
		if (ret) {
			cvp = ERR_PTR(ret);
			goto put_cal;
		}
	}

	q6voice_port_format(p, p->tx_port, &rate, &channels);
	q6voice_init_format(&cfg.tx, rate, num_mics);
	q6voice_port_format(p, p->rx_port, &rate, &channels);
	q6voice_init_format(&cfg.rx, rate, channels);

	dev_dbg(dev, "path %d: tx port %#x topology %#x %u Hz %u ch, rx port %#x topology %#x %u Hz %u ch\n",
		p->type, cfg.tx_port, cfg.tx_topo, cfg.tx.rate,
		cfg.tx.num_channels, cfg.rx_port, cfg.rx_topo, cfg.rx.rate,
		cfg.rx.num_channels);

	cvp = session_create_v3(p->type, &cfg);
	if (IS_ERR(cvp)) {
		dev_warn(dev, "path %d: no vocproc with topology %#x: %pe\n",
			 p->type, cfg.tx_topo, cvp);
		goto put_cal;
	}

	if (cfg.rx.num_channels == 2) {
		/* When refused, the call may be on one side only */
		ret = q6cvp_send_rx_mixer(cvp, &cfg.rx);
		if (ret && ret != -EIO)
			goto release;
	}

	/* A custom topology gets its calibration once it runs */
	if (!custom) {
		ret = q6voice_send_cal(p, cvp, false);
		if (ret < 0)
			goto release;
	}

	if (ec_module && !q6voice_cal_enables(&p->runtime->cal, ec_module)) {
		dev_info(dev, "path %d: the calibration does not switch on the echo canceller %#x, it is not restarted after the answer\n",
			 p->type, ec_module);
		ec_module = 0;
	}
	p->runtime->ec_module = ec_module;

	return cvp;

release:
	dev_warn(dev, "path %d: calibration failed: %d\n", p->type, ret);
	q6voice_session_release(cvp);
	cvp = ERR_PTR(ret);
put_cal:
	q6voice_put_cal(p->runtime);
	return cvp;
}

static void q6voice_ec_queue(struct q6voice_path *p, enum q6voice_ec_step step,
			     unsigned long due)
{
	unsigned long now = jiffies;

	p->runtime->ec_step = step;
	p->runtime->ec_due = due;
	mod_delayed_work(system_dfl_long_wq, &p->ec_work,
			 time_after(due, now) ? due - now : 0);
}

/* The call is answered, or the vocproc is a new one during the call */
static void q6voice_ec_schedule_restart(struct q6voice_path *p)
{
	struct q6voice_path_runtime *rt = p->runtime;
	unsigned long due, earliest;

	if (q6voice_is_custom(rt)) {
		q6voice_ec_queue(p, Q6VOICE_EC_CALIBRATE, jiffies);
		return;
	}

	if (!rt->cal_fw || !rt->ec_module) {
		dev_dbg(p->v->dev, "path %d: no echo canceller to restart\n",
			p->type);
		return;
	}

	due = jiffies + msecs_to_jiffies(Q6VOICE_EC_ANSWER_DELAY_MS);
	earliest = rt->started_at + msecs_to_jiffies(Q6VOICE_EC_START_DELAY_MS);
	if (time_before(due, earliest))
		due = earliest;

	q6voice_ec_queue(p, Q6VOICE_EC_OFF, due);
}

static int q6voice_ec_switch(struct q6voice_path *p, bool on)
{
	struct q6voice_path_runtime *rt = p->runtime;
	__le32 value = cpu_to_le32(on);
	int ret;

	ret = q6cvp_set_param(rt->sessions[Q6VOICE_SERVICE_CVP], rt->ec_module,
			      VOICE_PARAM_MOD_ENABLE, &value, sizeof(value));
	if (ret)
		dev_warn(p->v->dev, "path %d: failed to switch the echo canceller %s: %d\n",
			 p->type, on ? "on" : "off", ret);
	else
		dev_dbg(p->v->dev, "path %d: echo canceller %s\n",
			p->type, on ? "on" : "off");

	return ret;
}

/*
 * Restart the echo canceller. It starts with values of its own, so it gets
 * its calibration afterwards; sent before, that would keep it passed through.
 *
 * A custom topology only gets its calibration again: the sample rate of an
 * outgoing call may be set after the path started, with new modules then.
 */
static void q6voice_ec_work(struct work_struct *work)
{
	struct q6voice_path *p = container_of(to_delayed_work(work),
					      struct q6voice_path, ec_work);
	unsigned long next = jiffies + msecs_to_jiffies(Q6VOICE_EC_STEP_MS);
	struct q6voice_path_runtime *rt;
	int ret;

	mutex_lock(&p->lock);
	rt = p->runtime;
	/* The path may have stopped or started again meanwhile */
	if (!rt || !rt->active || time_before(jiffies, rt->ec_due))
		goto out;

	switch (rt->ec_step) {
	case Q6VOICE_EC_IDLE:
		break;
	case Q6VOICE_EC_OFF:
		if (q6voice_ec_switch(p, false))
			rt->ec_step = Q6VOICE_EC_IDLE;
		else
			q6voice_ec_queue(p, Q6VOICE_EC_ON, next);
		break;
	case Q6VOICE_EC_ON:
		if (q6voice_ec_switch(p, true))
			rt->ec_step = Q6VOICE_EC_IDLE;
		else
			q6voice_ec_queue(p, Q6VOICE_EC_CALIBRATE, next);
		break;
	case Q6VOICE_EC_CALIBRATE:
		rt->ec_step = Q6VOICE_EC_IDLE;
		ret = q6voice_send_cal(p, rt->sessions[Q6VOICE_SERVICE_CVP],
				       true);
		if (ret < 0)
			dev_warn(p->v->dev, "path %d: calibration after the answer failed: %d\n",
				 p->type, ret);
		else if (q6voice_is_custom(rt) && ret)
			dev_warn(p->v->dev, "path %d: the DSP refused %d of %u parameters\n",
				 p->type, ret, rt->cal.num_params);
		else if (q6voice_is_custom(rt))
			dev_info(p->v->dev, "path %d: calibrated again after the answer\n",
				 p->type);
		else
			dev_info(p->v->dev, "path %d: echo canceller restarted\n",
				 p->type);
		break;
	}
out:
	mutex_unlock(&p->lock);
}

/* Run the voice session with @cvp, release it on failure */
static int q6voice_path_run(struct q6voice_path *p, struct q6voice_session *cvp)
{
	struct q6voice_path_runtime *rt = p->runtime;
	struct q6voice_session *mvm = rt->sessions[Q6VOICE_SERVICE_MVM];
	bool mute = q6voice_get_tx_mute(p->v);
	struct device *dev = p->v->dev;
	int ret;

	ret = q6cvp_enable(cvp, true);
	if (ret) {
		dev_err(dev, "failed to enable cvp: %d\n", ret);
		goto release;
	}

	/* A new vocproc is not muted */
	if (mute && !q6cvp_mute_tx(cvp, true))
		mute = false;

	ret = q6mvm_attach(mvm, cvp, true);
	if (ret) {
		dev_err(dev, "failed to attach cvp to mvm: %d\n", ret);
		goto disable;
	}

	/* No call at all is better than one that is not muted as it should be */
	if (mute) {
		ret = q6cvp_mute_tx(cvp, true);
		if (ret) {
			dev_err(dev, "path %d: not started, failed to mute the microphone: %d\n",
				p->type, ret);
			goto detach;
		}
	}

	ret = q6mvm_start(mvm, true);
	if (ret) {
		dev_err(dev, "failed to start voice: %d\n", ret);
		goto detach;
	}

	/*
	 * The start sets the sample rate of the call. The DSP creates the
	 * modules again for it, and they accept only values that fit the rate.
	 */
	if (q6voice_is_custom(rt)) {
		ret = q6voice_send_cal(p, cvp, false);
		if (ret < 0) {
			dev_err(dev, "path %d: calibration failed: %d\n",
				p->type, ret);
			goto stop;
		}
	}

	rt->sessions[Q6VOICE_SERVICE_CVP] = cvp;
	rt->active = true;
	rt->started_at = jiffies;

	if (!q6voice_is_custom(rt) && q6voice_get_call_active(p->v))
		q6voice_ec_schedule_restart(p);

	return 0;

stop:
	q6mvm_start(mvm, false);
detach:
	q6mvm_attach(mvm, cvp, false);
disable:
	q6cvp_enable(cvp, false);
release:
	q6voice_session_release(cvp);
	return ret;
}

/*
 * The file and the topology always change together. Without a second channel
 * on the port, without the file or when the DSP refuses it, one microphone
 * has to do.
 */
static int q6voice_path_start_tuned(struct q6voice_path *p)
{
	struct q6voice_path_runtime *rt = p->runtime;
	const unsigned int *settings = rt->tuning.settings;
	unsigned int num_mics = 1, rate, channels, attempt;
	struct device *dev = p->v->dev;
	struct q6voice_session *cvp;
	int ret = -ENOENT;

	if (settings[Q6VOICE_MICROPHONES] == Q6VOICE_MICROPHONES_TWO) {
		if (q6voice_port_format(p, p->tx_port, &rate, &channels) ||
		    channels == 2)
			num_mics = 2;
		else
			dev_warn(dev, "path %d: port %d has %u channel(s), using one microphone\n",
				 p->type, p->tx_port, channels);
	}

	/* For each number of microphones first as the phone was made for */
	for (attempt = 0; attempt < 2 * num_mics; attempt++) {
		unsigned int mics = num_mics - attempt / 2;
		bool custom = !(attempt % 2);

		cvp = q6voice_create_tuned_cvp(p, mics, custom);
		if (IS_ERR(cvp)) {
			ret = PTR_ERR(cvp);
			continue;
		}

		ret = q6voice_path_run(p, cvp);
		if (!ret) {
			dev_info(dev, "path %d: calibrated for %s, %u microphone(s), %s%s\n",
				 p->type,
				 q6voice_output_names[settings[Q6VOICE_OUTPUT]],
				 mics,
				 q6voice_band_names[settings[Q6VOICE_BAND]],
				 custom ? ", custom topology" : "");
			return 0;
		}
		q6voice_put_cal(rt);
	}

	dev_warn(dev, "path %d: running without calibration\n", p->type);

	return ret;
}

/*
 * The vocproc (CVP session) is created for a fixed pair of AFE ports. It is
 * created whenever the path starts and released whenever it stops, so that a
 * path started again after a port change uses the current ports.
 */
static int q6voice_path_start(struct q6voice_path *p)
{
	struct q6voice_path_runtime *rt = p->runtime;
	struct device *dev = p->v->dev;
	struct q6voice_session *mvm, *cvp;

	dev_dbg(dev, "start path %d: tx port %d, rx port %d\n",
		p->type, p->tx_port, p->rx_port);

	/* Also when this fails, a retry compares with what was tried */
	q6voice_get_tuning(p->v, &rt->tuning);

	mvm = rt->sessions[Q6VOICE_SERVICE_MVM];
	if (!mvm) {
		mvm = q6mvm_session_create(p->type);
		if (IS_ERR(mvm))
			return PTR_ERR(mvm);
		rt->sessions[Q6VOICE_SERVICE_MVM] = mvm;
	}

	if (rt->tuning.settings[Q6VOICE_OUTPUT] != Q6VOICE_OUTPUT_NONE &&
	    !q6voice_path_start_tuned(p))
		return 0;

	cvp = q6voice_create_default_cvp(p);
	if (IS_ERR(cvp))
		return PTR_ERR(cvp);

	return q6voice_path_run(p, cvp);
}

/*
 * Start the voice session once both directions of the front end are open and
 * both ports are set. A port is unset while its route is switched off.
 */
static int q6voice_path_update(struct q6voice_path *p)
{
	if (!p->runtime || p->runtime->active || p->runtime->started != 3)
		return 0;

	if (!p->tx_port || !p->rx_port) {
		dev_dbg(p->v->dev, "path %d waits for its ports\n", p->type);
		return 0;
	}

	return q6voice_path_start(p);
}

/*
 * Start the path again within a call. On failure this is tried again some
 * times, and after the last retry whenever something changes for the path.
 *
 * When only a port does not run, the other direction may still have sound. Keep
 * it until the port runs, the vocproc is created again then.
 */
static int q6voice_path_restart(struct q6voice_path *p, bool ports_run)
{
	struct q6voice_path_runtime *rt = p->runtime;
	struct device *dev = p->v->dev;
	const char *reason;
	unsigned int delay;
	int ret;

	if (!rt)
		return 0;

	ret = q6voice_path_update(p);
	if (!ret && (ports_run || !rt->active)) {
		if (rt->restart_failed && rt->active)
			dev_info(dev, "path %d: started again\n", p->type);
		rt->restart_failed = false;
		rt->retries = 0;
		return 0;
	}

	/* The next call would get a new session, maybe this call needs one too */
	if (!rt->active && rt->retries && rt->sessions[Q6VOICE_SERVICE_MVM]) {
		q6voice_session_release(rt->sessions[Q6VOICE_SERVICE_MVM]);
		rt->sessions[Q6VOICE_SERVICE_MVM] = NULL;
	}

	reason = rt->active ? "a port does not run"
			    : "failed to start again, the call has no sound";
	if (ret)
		dev_err(dev, "path %d: start failed: %d\n", p->type, ret);

	rt->restart_failed = true;
	if (rt->retries == Q6VOICE_MAX_RETRIES) {
		dev_err(dev, "path %d: %s, gave up\n", p->type, reason);
		return ret;
	}

	delay = Q6VOICE_RETRY_DELAY_MS << rt->retries++;
	dev_warn(dev, "path %d: %s, next try in %u ms\n", p->type, reason,
		 delay);
	mod_delayed_work(system_dfl_long_wq, &p->retune_work,
			 msecs_to_jiffies(delay));

	return ret;
}

/* Something changed that may let a path start that did not before */
static void q6voice_path_retry_now(struct q6voice_path *p)
{
	if (!p->runtime || !p->runtime->restart_failed)
		return;

	p->runtime->retries = 0;
	mod_delayed_work(system_dfl_long_wq, &p->retune_work, 0);
}

int q6voice_start(struct q6voice *v, enum q6voice_path_type path, bool capture)
{
	struct q6voice_path *p = &v->paths[path];
	int ret = 0;

	mutex_lock(&p->lock);
	if (!p->runtime) {
		p->runtime = kzalloc_obj(*p->runtime, GFP_KERNEL);
		if (!p->runtime) {
			ret = -ENOMEM;
			goto out;
		}
	}

	if (p->runtime->started & BIT(capture)) {
		ret = -EALREADY;
		goto out;
	}

	p->runtime->started |= BIT(capture);

	ret = q6voice_path_update(p);
	if (ret) {
		p->runtime->started &= ~BIT(capture);
		dev_err(v->dev, "failed to start path %d: %d\n", path, ret);
		goto out;
	}

out:
	mutex_unlock(&p->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(q6voice_start);

static void q6voice_path_stop(struct q6voice_path *p)
{
	struct q6voice_path_runtime *rt = p->runtime;
	struct device *dev = p->v->dev;
	struct q6voice_session *mvm = rt->sessions[Q6VOICE_SERVICE_MVM];
	struct q6voice_session *cvp = rt->sessions[Q6VOICE_SERVICE_CVP];
	int ret;

	dev_dbg(dev, "stop path %d\n", p->type);

	ret = q6mvm_start(mvm, false);
	if (ret)
		dev_err(dev, "failed to stop voice: %d\n", ret);

	ret = q6mvm_attach(mvm, cvp, false);
	if (ret)
		dev_err(dev, "failed to detach cvp from mvm: %d\n", ret);

	ret = q6cvp_enable(cvp, false);
	if (ret)
		dev_err(dev, "failed to disable cvp: %d\n", ret);

	q6voice_session_release(cvp);
	rt->sessions[Q6VOICE_SERVICE_CVP] = NULL;
	rt->active = false;
	rt->ec_step = Q6VOICE_EC_IDLE;
	q6voice_put_cal(rt);
}

static void q6voice_path_destroy(struct q6voice_path *p)
{
	struct q6voice_path_runtime *runtime = p->runtime;
	enum q6voice_service_type svc;

	for (svc = 0; svc < Q6VOICE_SERVICE_COUNT; ++svc) {
		if (runtime->sessions[svc])
			q6voice_session_release(runtime->sessions[svc]);
	}

	p->runtime = NULL;
	kfree(runtime);
}

int q6voice_stop(struct q6voice *v, enum q6voice_path_type path, bool capture)
{
	struct q6voice_path *p = &v->paths[path];
	int ret = 0;

	mutex_lock(&p->lock);
	if (!p->runtime || !(p->runtime->started & BIT(capture)))
		goto out;

	if (p->runtime->active)
		q6voice_path_stop(p);

	p->runtime->started &= ~BIT(capture);
	p->runtime->restart_failed = false;
	p->runtime->retries = 0;

	if (p->runtime->started == 0)
		q6voice_path_destroy(p);

out:
	mutex_unlock(&p->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(q6voice_stop);

/*
 * A calibration belongs to one topology, so a running path gets a new vocproc
 * for another calibration. Its ports keep running.
 *
 * Also starts a path that failed to start again. A path that is stopped for
 * another reason waits for its ports, leave that to q6voice_resume().
 */
static void q6voice_retune_work(struct work_struct *work)
{
	struct q6voice_path *p = container_of(to_delayed_work(work),
					      struct q6voice_path, retune_work);
	struct q6voice_path_runtime *rt;
	struct q6voice_tuning tuning;
	bool retry, ports_run = true;
	struct q6voice *v = p->v;
	int tx_port, rx_port;

	mutex_lock(&p->lock);
	retry = p->runtime && p->runtime->restart_failed;
	tx_port = p->tx_port;
	rx_port = p->rx_port;
	mutex_unlock(&p->lock);

	/* Opening the front end takes the lock of the path inside that of DPCM */
	if (retry && v->port_ops)
		ports_run = v->port_ops->start(v->port_priv, p->type);

	mutex_lock(&p->lock);
	rt = p->runtime;
	if (!rt || !(rt->active || rt->restart_failed))
		goto out;

	/* Something else started it meanwhile, a new failure has its own retry */
	if (rt->restart_failed != retry || p->tx_port != tx_port ||
	    p->rx_port != rx_port)
		goto out;

	q6voice_get_tuning(p->v, &tuning);
	if (memcmp(&tuning, &rt->tuning, sizeof(tuning))) {
		dev_dbg(p->v->dev, "path %d: new settings\n", p->type);
		rt->retries = 0;
	} else if (rt->active && (!retry || !ports_run)) {
		if (retry)
			q6voice_path_restart(p, false);
		goto out;
	}

	if (rt->active)
		q6voice_path_stop(p);
	q6voice_path_restart(p, ports_run);
out:
	mutex_unlock(&p->lock);
}

static void q6voice_free(void *data)
{
	struct q6voice *v = data;
	enum q6voice_path_type path;

	for (path = 0; path < Q6VOICE_PATH_COUNT; ++path) {
		struct q6voice_path *p = &v->paths[path];

		mutex_lock(&p->lock);
		if (p->runtime) {
			dev_warn(v->dev,
				 "q6voice_remove() called while path %d is active\n",
				 path);

			if (p->runtime->active)
				q6voice_path_stop(p);
			q6voice_path_destroy(p);
		}
		mutex_unlock(&p->lock);
		cancel_delayed_work_sync(&p->retune_work);
		cancel_delayed_work_sync(&p->ec_work);
		mutex_destroy(&p->lock);
	}
	mutex_destroy(&v->settings_lock);
}

/**
 * q6voice_create() - Create a q6voice instance
 * @dev: device of the voice DAIs
 * @cvd_v2_3: set up the vocproc like for CVD 2.3 also without calibration
 * @cal_path: firmware directory of the calibration files or NULL
 *
 * Return: the instance, freed with @dev, or an error pointer.
 */
struct q6voice *q6voice_create(struct device *dev, bool cvd_v2_3,
			       const char *cal_path)
{
	struct q6voice *v;
	enum q6voice_path_type path;
	int ret;

	v = devm_kzalloc(dev, sizeof(*v), GFP_KERNEL);
	if (!v)
		return ERR_PTR(-ENOMEM);

	v->dev = dev;
	v->cvd_v2_3 = cvd_v2_3;
	v->cal_path = cal_path;
	v->tuning.settings[Q6VOICE_BAND] = Q6VOICE_BAND_WIDE;
	mutex_init(&v->settings_lock);

	for (path = 0; path < Q6VOICE_PATH_COUNT; ++path) {
		struct q6voice_path *p = &v->paths[path];

		p->v = v;
		p->type = path;
		p->tx_topo = VSS_IVOCPROC_TOPOLOGY_ID_TX_SM_ECNS;
		p->rx_topo = VSS_IVOCPROC_TOPOLOGY_ID_RX_DEFAULT;
		mutex_init(&p->lock);
		INIT_DELAYED_WORK(&p->retune_work, q6voice_retune_work);
		INIT_DELAYED_WORK(&p->ec_work, q6voice_ec_work);
	}

	ret = devm_add_action(dev, q6voice_free, v);
	if (ret)
		return ERR_PTR(ret);

	return v;
}
EXPORT_SYMBOL_GPL(q6voice_create);

/**
 * q6voice_set_port_ops() - Set the functions that deal with the AFE ports
 * @v: q6voice instance
 * @ops: the functions, or NULL to have none when this returns
 * @priv: passed to the functions
 *
 * Call it only while no path is started.
 */
void q6voice_set_port_ops(struct q6voice *v, const struct q6voice_port_ops *ops,
			  void *priv)
{
	enum q6voice_path_type path;

	if (!ops) {
		for (path = 0; path < Q6VOICE_PATH_COUNT; ++path)
			cancel_delayed_work_sync(&v->paths[path].retune_work);
	}

	v->port_priv = priv;
	v->port_ops = ops;
}
EXPORT_SYMBOL_GPL(q6voice_set_port_ops);

int q6voice_get_port(struct q6voice *v, enum q6voice_path_type path,
		     bool capture)
{
	struct q6voice_path *p = &v->paths[path];

	if (capture)
		return p->tx_port;
	else
		return p->rx_port;
}
EXPORT_SYMBOL_GPL(q6voice_get_port);

/**
 * q6voice_set_port() - Set the AFE port of one direction of a voice path
 * @v: q6voice instance
 * @path: voice path
 * @capture: true for the TX (uplink) port, false for the RX (downlink) port
 * @index: AFE port (DAI ID of q6afe), 0 for none
 *
 * The vocproc of a running path is created for its pair of ports and keeps
 * using them until it is released. A port change therefore stops the voice
 * session and releases the vocproc before the back end of the old port is
 * stopped; q6voice_resume() creates the vocproc for the new ports and starts
 * the session again once their back ends run.
 *
 * Return: true if the port changed.
 */
bool q6voice_set_port(struct q6voice *v, enum q6voice_path_type path,
		      bool capture, int index)
{
	struct q6voice_path *p = &v->paths[path];
	int *port = capture ? &p->tx_port : &p->rx_port;
	bool changed;

	mutex_lock(&p->lock);
	changed = *port != index;
	if (changed) {
		dev_dbg(v->dev, "path %d: %s port %d -> %d\n", path,
			capture ? "tx" : "rx", *port, index);
		if (p->runtime && p->runtime->active)
			q6voice_path_stop(p);
		if (p->runtime) {
			p->runtime->restart_failed = false;
			p->runtime->retries = 0;
		}
		*port = index;
	}
	mutex_unlock(&p->lock);

	return changed;
}
EXPORT_SYMBOL_GPL(q6voice_set_port);

/**
 * q6voice_resume() - Start a voice path stopped for a port change
 * @v: q6voice instance
 * @path: voice path
 * @ports_run: false if DPCM failed to start the back end of a port
 *
 * Starts the voice session if the front end is open in both directions and
 * both ports are set, after their back ends started. If that fails, it is tried
 * again in the background.
 *
 * Return: 0 on success or if there is nothing to start, a negative error code
 * otherwise.
 */
int q6voice_resume(struct q6voice *v, enum q6voice_path_type path,
		   bool ports_run)
{
	struct q6voice_path *p = &v->paths[path];
	int ret;

	mutex_lock(&p->lock);
	ret = q6voice_path_restart(p, ports_run);
	mutex_unlock(&p->lock);

	return ret;
}
EXPORT_SYMBOL_GPL(q6voice_resume);

u32 q6voice_get_topology(struct q6voice *v, enum q6voice_path_type path,
			 bool capture)
{
	struct q6voice_path *p = &v->paths[path];

	if (capture)
		return p->tx_topo;
	else
		return p->rx_topo;
}
EXPORT_SYMBOL_GPL(q6voice_get_topology);

void q6voice_set_topology(struct q6voice *v, enum q6voice_path_type path,
			  bool capture, u32 topo)
{
	struct q6voice_path *p = &v->paths[path];

	if (capture)
		p->tx_topo = topo;
	else
		p->rx_topo = topo;
}
EXPORT_SYMBOL_GPL(q6voice_set_topology);

bool q6voice_has_calibration(struct q6voice *v)
{
	return !!v->cal_path;
}
EXPORT_SYMBOL_GPL(q6voice_has_calibration);

unsigned int q6voice_get_setting(struct q6voice *v,
				 enum q6voice_setting setting)
{
	unsigned int value;

	mutex_lock(&v->settings_lock);
	value = v->tuning.settings[setting];
	mutex_unlock(&v->settings_lock);

	return value;
}
EXPORT_SYMBOL_GPL(q6voice_get_setting);

/**
 * q6voice_change_setting() - Change what the voice processing is tuned for
 * @v: q6voice instance
 * @setting: setting to change
 * @value: value out of the enum of @setting
 *
 * A running call follows shortly after the last change.
 *
 * Return: true if the setting changed.
 */
bool q6voice_change_setting(struct q6voice *v, enum q6voice_setting setting,
			    unsigned int value)
{
	enum q6voice_path_type path;
	bool changed;

	mutex_lock(&v->settings_lock);
	changed = v->tuning.settings[setting] != value;
	v->tuning.settings[setting] = value;
	mutex_unlock(&v->settings_lock);

	if (!changed)
		return false;

	for (path = 0; path < Q6VOICE_PATH_COUNT; ++path)
		mod_delayed_work(system_dfl_long_wq,
				 &v->paths[path].retune_work,
				 msecs_to_jiffies(Q6VOICE_RETUNE_DELAY_MS));

	return true;
}
EXPORT_SYMBOL_GPL(q6voice_change_setting);

bool q6voice_get_call_active(struct q6voice *v)
{
	bool active;

	mutex_lock(&v->settings_lock);
	active = v->call_active;
	mutex_unlock(&v->settings_lock);

	return active;
}
EXPORT_SYMBOL_GPL(q6voice_get_call_active);

/**
 * q6voice_set_call_active() - Tell whether both sides of the call can talk
 * @v: q6voice instance
 * @active: true from the answer to the end of the call
 *
 * The DSP does not report the answer, and only then the echo canceller can be
 * brought to work.
 *
 * Return: true if the state changed.
 */
bool q6voice_set_call_active(struct q6voice *v, bool active)
{
	enum q6voice_path_type path;
	bool changed;

	mutex_lock(&v->settings_lock);
	changed = v->call_active != active;
	v->call_active = active;
	mutex_unlock(&v->settings_lock);

	if (!changed)
		return false;

	dev_dbg(v->dev, "call %s\n", active ? "active" : "not active");

	for (path = 0; path < Q6VOICE_PATH_COUNT; ++path) {
		struct q6voice_path *p = &v->paths[path];

		mutex_lock(&p->lock);
		if (active)
			q6voice_path_retry_now(p);
		if (p->runtime && p->runtime->active) {
			if (active)
				q6voice_ec_schedule_restart(p);
			else if (p->runtime->ec_step == Q6VOICE_EC_OFF)
				p->runtime->ec_step = Q6VOICE_EC_IDLE;
		}
		mutex_unlock(&p->lock);
	}

	return true;
}
EXPORT_SYMBOL_GPL(q6voice_set_call_active);

bool q6voice_get_tx_mute(struct q6voice *v)
{
	bool mute;

	mutex_lock(&v->settings_lock);
	mute = v->tx_mute;
	mutex_unlock(&v->settings_lock);

	return mute;
}
EXPORT_SYMBOL_GPL(q6voice_get_tx_mute);

static int q6voice_apply_tx_mute(struct q6voice *v, bool mute)
{
	enum q6voice_path_type path;
	int ret = 0;

	mutex_lock(&v->settings_lock);
	v->tx_mute = mute;
	mutex_unlock(&v->settings_lock);

	for (path = 0; path < Q6VOICE_PATH_COUNT; ++path) {
		struct q6voice_path *p = &v->paths[path];
		int err = 0;

		mutex_lock(&p->lock);
		if (p->runtime && p->runtime->active)
			err = q6cvp_mute_tx(p->runtime->sessions[Q6VOICE_SERVICE_CVP],
					    mute);
		mutex_unlock(&p->lock);

		if (err) {
			dev_err(v->dev, "path %d: failed to %s the microphone: %d\n",
				path, mute ? "mute" : "unmute", err);
			ret = err;
		}
	}

	return ret;
}

/**
 * q6voice_set_tx_mute() - Mute the microphone in running and later calls
 * @v: q6voice instance
 * @mute: true for silence at the other end
 *
 * The state stays as it was if the DSP refuses the change.
 *
 * Return: 1 if the state changed, 0 if not, a negative error code otherwise.
 */
int q6voice_set_tx_mute(struct q6voice *v, bool mute)
{
	enum q6voice_path_type path;
	int ret;

	if (q6voice_get_tx_mute(v) == mute)
		return 0;

	ret = q6voice_apply_tx_mute(v, mute);
	if (ret) {
		q6voice_apply_tx_mute(v, !mute);
		return ret;
	}

	dev_dbg(v->dev, "microphone %s\n", mute ? "muted" : "on");

	/* A path that failed to mute its microphone did not start */
	for (path = 0; !mute && path < Q6VOICE_PATH_COUNT; ++path) {
		struct q6voice_path *p = &v->paths[path];

		mutex_lock(&p->lock);
		q6voice_path_retry_now(p);
		mutex_unlock(&p->lock);
	}

	return 1;
}
EXPORT_SYMBOL_GPL(q6voice_set_tx_mute);

MODULE_AUTHOR("Stephan Gerhold <stephan@gerhold.net>");
MODULE_DESCRIPTION("Q6Voice driver");
MODULE_LICENSE("GPL");
