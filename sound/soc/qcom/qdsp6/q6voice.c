// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold

#include <linux/device.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include "q6afe.h"
#include "q6cvp.h"
#include "q6cvs.h"
#include "q6mvm.h"
#include "q6voice-common.h"

#define VSS_IVOCPROC_TOPOLOGY_ID_TX_SM_ECNS		0x00010F71
#define VSS_IVOCPROC_TOPOLOGY_ID_RX_DEFAULT		0x00010F77

struct q6voice_path_runtime {
	struct q6voice_session *sessions[Q6VOICE_SERVICE_COUNT];
	unsigned int started;
	/* the vocproc is attached to the ports and the voice session runs */
	bool active;
};

struct q6voice_path {
	struct q6voice *v;

	enum q6voice_path_type type;
	int tx_port, rx_port;
	u32 tx_topo, rx_topo;
	/* Serialize access to voice path session */
	struct mutex lock;
	struct q6voice_path_runtime *runtime;
};

struct q6voice {
	struct device *dev;
	bool cvd_v2_3;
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
	int ret;

	dev_dbg(dev, "start path %d: tx port %d, rx port %d\n",
		p->type, p->tx_port, p->rx_port);

	mvm = rt->sessions[Q6VOICE_SERVICE_MVM];
	if (!mvm) {
		mvm = q6mvm_session_create(p->type);
		if (IS_ERR(mvm))
			return PTR_ERR(mvm);
		rt->sessions[Q6VOICE_SERVICE_MVM] = mvm;
	}

	cvp = q6voice_create_default_cvp(p);
	if (IS_ERR(cvp))
		return PTR_ERR(cvp);

	ret = q6cvp_enable(cvp, true);
	if (ret) {
		dev_err(dev, "failed to enable cvp: %d\n", ret);
		goto release;
	}

	ret = q6mvm_attach(mvm, cvp, true);
	if (ret) {
		dev_err(dev, "failed to attach cvp to mvm: %d\n", ret);
		goto disable;
	}

	ret = q6mvm_start(mvm, true);
	if (ret) {
		dev_err(dev, "failed to start voice: %d\n", ret);
		goto detach;
	}

	rt->sessions[Q6VOICE_SERVICE_CVP] = cvp;
	rt->active = true;

	return 0;

detach:
	q6mvm_attach(mvm, cvp, false);
disable:
	q6cvp_enable(cvp, false);
release:
	q6voice_session_release(cvp);
	return ret;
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

	if (p->runtime->started == 0)
		q6voice_path_destroy(p);

out:
	mutex_unlock(&p->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(q6voice_stop);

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
		mutex_destroy(&p->lock);
	}
}

struct q6voice *q6voice_create(struct device *dev, bool cvd_v2_3)
{
	struct q6voice *v;
	enum q6voice_path_type path;
	int ret;

	v = devm_kzalloc(dev, sizeof(*v), GFP_KERNEL);
	if (!v)
		return ERR_PTR(-ENOMEM);

	v->dev = dev;
	v->cvd_v2_3 = cvd_v2_3;

	for (path = 0; path < Q6VOICE_PATH_COUNT; ++path) {
		struct q6voice_path *p = &v->paths[path];

		p->v = v;
		p->type = path;
		p->tx_topo = VSS_IVOCPROC_TOPOLOGY_ID_TX_SM_ECNS;
		p->rx_topo = VSS_IVOCPROC_TOPOLOGY_ID_RX_DEFAULT;
		mutex_init(&p->lock);
	}

	ret = devm_add_action(dev, q6voice_free, v);
	if (ret)
		return ERR_PTR(ret);

	return v;
}
EXPORT_SYMBOL_GPL(q6voice_create);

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
 *
 * Starts the voice session if the front end is open in both directions and
 * both ports are set, after their back ends started.
 *
 * Return: 0 on success or if there is nothing to start, a negative error code
 * otherwise.
 */
int q6voice_resume(struct q6voice *v, enum q6voice_path_type path)
{
	struct q6voice_path *p = &v->paths[path];
	int ret;

	mutex_lock(&p->lock);
	ret = q6voice_path_update(p);
	mutex_unlock(&p->lock);

	if (ret)
		dev_err(v->dev, "failed to resume path %d: %d\n", path, ret);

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

MODULE_AUTHOR("Stephan Gerhold <stephan@gerhold.net>");
MODULE_DESCRIPTION("Q6Voice driver");
MODULE_LICENSE("GPL");
