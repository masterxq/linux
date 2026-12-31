// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold

#include <linux/module.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/soc/qcom/apr.h>
#include "q6cvp.h"
#include "q6voice-common.h"

#define VSS_IVOCPROC_DIRECTION_RX	0
#define VSS_IVOCPROC_DIRECTION_TX	1
#define VSS_IVOCPROC_DIRECTION_RX_TX	2

#define VSS_IVOCPROC_PORT_ID_NONE	0xFFFF

#define VSS_IVOCPROC_TOPOLOGY_ID_NONE			0x00010F70
#define VSS_IVOCPROC_TOPOLOGY_ID_TX_SM_ECNS		0x00010F71
#define VSS_IVOCPROC_TOPOLOGY_ID_TX_DM_FLUENCE		0x00010F72

#define VSS_IVOCPROC_TOPOLOGY_ID_RX_DEFAULT		0x00010F77

#define VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING		0x00010F7C
#define VSS_IVOCPROC_VOCPROC_MODE_EC_EXT_MIXING		0x00010F7D

#define VSS_ICOMMON_CAL_NETWORK_ID_NONE			0x0001135E

#define VSS_IVOCPROC_CMD_ENABLE				0x000100C6
#define VSS_IVOCPROC_CMD_DISABLE			0x000110E1

#define VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V2	0x000112BF
#define VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V3	0x00013169

#define VSS_IVOCPROC_CMD_TOPOLOGY_COMMIT		0x00013198

#define VSS_ICOMMON_CMD_SET_PARAM_V2			0x0001133D

#define VSS_MODULE_CVD_GENERIC				0x0001316E

#define VSS_PARAM_VOCPROC_RX_CHANNEL_INFO		0x0001328F
#define VSS_PARAM_VOCPROC_TX_CHANNEL_INFO		0x0001328E
#define VSS_PARAM_RX_PORT_ENDPOINT_MEDIA_INFO		0x00013254
#define VSS_PARAM_TX_PORT_ENDPOINT_MEDIA_INFO		0x00013253
#define VSS_PARAM_VOCPROC_EC_REF_CHANNEL_INFO		0x00013290
#define VSS_PARAM_EC_REF_PORT_ENDPOINT_MEDIA_INFO	0x00013255

/* Format converter and channel mixer at the output of the RX path */
#define AUDPROC_MODULE_ID_MFC				0x00010912
#define AUDPROC_PARAM_ID_MFC_OUTPUT_MEDIA_FORMAT	0x00010913
#define AUDPROC_CHMIXER_PARAM_ID_COEFF			0x00010342
#define CHMIXER_UNITY_GAIN				0x4000	/* Q14 */

struct vss_ivocproc_cmd_create_full_control_session_v2_cmd {
	struct apr_hdr hdr;

	/*
	 * Vocproc direction. The supported values:
	 * VSS_IVOCPROC_DIRECTION_RX
	 * VSS_IVOCPROC_DIRECTION_TX
	 * VSS_IVOCPROC_DIRECTION_RX_TX
	 */
	u16 direction;

	/*
	 * Tx device port ID to which the vocproc connects. If a port ID is
	 * not being supplied, set this to #VSS_IVOCPROC_PORT_ID_NONE.
	 */
	u16 tx_port_id;

	/*
	 * Tx path topology ID. If a topology ID is not being supplied, set
	 * this to #VSS_IVOCPROC_TOPOLOGY_ID_NONE.
	 */
	u32 tx_topology_id;

	/*
	 * Rx device port ID to which the vocproc connects. If a port ID is
	 * not being supplied, set this to #VSS_IVOCPROC_PORT_ID_NONE.
	 */
	u16 rx_port_id;

	/*
	 * Rx path topology ID. If a topology ID is not being supplied, set
	 * this to #VSS_IVOCPROC_TOPOLOGY_ID_NONE.
	 */
	u32 rx_topology_id;

	/* Voice calibration profile ID. */
	u32 profile_id;

	/*
	 * Vocproc mode. The supported values:
	 * VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING
	 * VSS_IVOCPROC_VOCPROC_MODE_EC_EXT_MIXING
	 */
	u32 vocproc_mode;

	/*
	 * Port ID to which the vocproc connects for receiving echo
	 * cancellation reference signal. If a port ID is not being supplied,
	 * set this to #VSS_IVOCPROC_PORT_ID_NONE. This parameter value is
	 * ignored when the vocproc_mode parameter is set to
	 * VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING.
	 */
	u16 ec_ref_port_id;

	/*
	 * Session name string used to identify a session that can be shared
	 * with passive controllers (optional).
	 */
	char name[20];
} __packed;

#define VSS_IVOLUME_CMD_MUTE_V2				0x0001138B
#define VSS_IVOLUME_DIRECTION_TX			0
#define VSS_IVOLUME_MUTE_OFF				0
#define VSS_IVOLUME_MUTE_ON				1
#define MUTE_RAMP_MS					20

struct vss_ivolume_cmd_mute_v2_cmd {
	struct apr_hdr hdr;
	u16 direction;
	u16 mute_flag;
	u16 ramp_duration_ms;
} __packed;

struct vss_param_endpoint_media_format_info {
	u32 port_id;
	u16 num_channels;
	u16 bits_per_sample;
	u32 sample_rate;
	u8 channel_mapping[Q6CVP_MAX_CHANNELS];
} __packed;

struct vss_param_vocproc_dev_channel_info {
	u32 num_channels;
	u32 bits_per_sample;
	u8 channel_mapping[Q6CVP_MAX_CHANNELS];
} __packed;

/* One input channel to two output channels */
struct vss_param_channel_mixer_info {
	u32 index;
	u16 num_output_channels;
	u16 num_input_channels;
	u16 out_channel_map[2];
	u16 in_channel_map[1];
	u16 channel_weight_coeff[2][1];
	u16 reserved;
} __packed;

struct vss_param_mfc_config_info {
	u32 sample_rate;
	u16 bits_per_sample;
	u16 num_channels;
	u16 channel_type[Q6CVP_MAX_CHANNELS];
} __packed;

struct vss_icommon_param_data {
	u32 module_id;
	u32 param_id;
	/* Size of the data, a multiple of 4 */
	u16 param_size;
	u16 reserved;
	u8 data[];
} __packed;

struct vss_icommon_cmd_set_param_v2_cmd {
	struct apr_hdr hdr;

	/* Handle of the shared memory that holds the data, 0 if it follows here */
	u32 mem_handle;

	/* Address in the shared memory, ignored for data in the packet */
	u64 mem_address;

	/* Size of param_data in bytes */
	u32 mem_size;

	struct vss_icommon_param_data param_data;
} __packed;

struct q6voice_session *q6cvp_session_create(enum q6voice_path_type path,
					     u16 tx_port, u16 rx_port,
					     u32 tx_topo, u32 rx_topo)
{
	struct vss_ivocproc_cmd_create_full_control_session_v2_cmd cmd = {};

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V2;

	cmd.tx_topology_id = tx_topo;
	cmd.rx_topology_id = rx_topo;

	cmd.direction = VSS_IVOCPROC_DIRECTION_RX_TX;
	cmd.tx_port_id = tx_port;
	cmd.rx_port_id = rx_port;
	cmd.profile_id = VSS_ICOMMON_CAL_NETWORK_ID_NONE;
	cmd.vocproc_mode = VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING;
	cmd.ec_ref_port_id = VSS_IVOCPROC_PORT_ID_NONE;

	return q6voice_session_create(Q6VOICE_SERVICE_CVP, path, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvp_session_create);

struct q6voice_session *q6cvp_session_create_v3(enum q6voice_path_type path,
						const struct q6cvp_config *cfg)
{
	/*
	 * According to downstream, the v3 parameters are the exact same, with
	 * the only difference being the opcode.
	 */
	struct vss_ivocproc_cmd_create_full_control_session_v2_cmd cmd = {};

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V3;

	cmd.tx_topology_id = cfg->tx_topo;
	cmd.rx_topology_id = cfg->rx_topo;

	cmd.direction = VSS_IVOCPROC_DIRECTION_RX_TX;
	cmd.tx_port_id = cfg->tx_port;
	cmd.rx_port_id = cfg->rx_port;
	cmd.profile_id = VSS_ICOMMON_CAL_NETWORK_ID_NONE;
	if (cfg->ec_ref) {
		cmd.vocproc_mode = VSS_IVOCPROC_VOCPROC_MODE_EC_EXT_MIXING;
		cmd.ec_ref_port_id = cfg->rx_port;
	} else {
		cmd.vocproc_mode = VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING;
		cmd.ec_ref_port_id = VSS_IVOCPROC_PORT_ID_NONE;
	}

	return q6voice_session_create(Q6VOICE_SERVICE_CVP, path, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvp_session_create_v3);

/**
 * q6cvp_set_param() - Set a parameter of a module of the vocproc
 * @cvp: vocproc session
 * @module_id: module in the vocproc
 * @param_id: parameter of the module
 * @data: value of the parameter
 * @size: size of @data in bytes, at most Q6CVP_MAX_PARAM_SIZE
 *
 * The value goes along in the packet, padded with zeros to a multiple of 4.
 *
 * Return: 0 on success, -EIO if the DSP refused the parameter, another
 * negative error code if there was no answer.
 */
int q6cvp_set_param(struct q6voice_session *cvp, u32 module_id, u32 param_id,
		    const void *data, size_t size)
{
	struct vss_icommon_cmd_set_param_v2_cmd *cmd;
	size_t param_size = ALIGN(size, 4);
	int ret;

	if (size > Q6CVP_MAX_PARAM_SIZE)
		return -EINVAL;

	cmd = kzalloc_flex(*cmd, param_data.data, param_size);
	if (!cmd)
		return -ENOMEM;

	cmd->hdr.pkt_size = sizeof(*cmd) + param_size;
	cmd->hdr.opcode = VSS_ICOMMON_CMD_SET_PARAM_V2;
	cmd->mem_size = sizeof(cmd->param_data) + param_size;
	cmd->param_data.module_id = module_id;
	cmd->param_data.param_id = param_id;
	cmd->param_data.param_size = param_size;
	memcpy(cmd->param_data.data, data, size);

	ret = q6voice_common_send(cvp, &cmd->hdr);
	if (ret == -EIO)
		dev_warn(cvp->dev,
			 "module %#x refused parameter %#x (%zu bytes): status %#x\n",
			 module_id, param_id, size, cvp->result);

	kfree(cmd);

	return ret;
}
EXPORT_SYMBOL_GPL(q6cvp_set_param);

/**
 * q6cvp_send_channel_info() - Set the channels one end of the vocproc works on
 * @cvp: vocproc session
 * @dir: end of the vocproc
 * @fmt: format, the rate does not matter here
 *
 * Return: 0 on success, a negative error code otherwise.
 */
int q6cvp_send_channel_info(struct q6voice_session *cvp,
			    enum q6cvp_direction dir,
			    const struct q6cvp_format *fmt)
{
	static const u32 params[] = {
		[Q6CVP_RX] = VSS_PARAM_VOCPROC_RX_CHANNEL_INFO,
		[Q6CVP_TX] = VSS_PARAM_VOCPROC_TX_CHANNEL_INFO,
		[Q6CVP_EC_REF] = VSS_PARAM_VOCPROC_EC_REF_CHANNEL_INFO,
	};
	struct vss_param_vocproc_dev_channel_info info = {
		.num_channels = fmt->num_channels,
		.bits_per_sample = 16,
	};

	memcpy(info.channel_mapping, fmt->channel_map,
	       sizeof(info.channel_mapping));

	return q6cvp_set_param(cvp, VSS_MODULE_CVD_GENERIC, params[dir],
			       &info, sizeof(info));
}
EXPORT_SYMBOL_GPL(q6cvp_send_channel_info);

/**
 * q6cvp_send_media_format() - Set the format of a port of the vocproc
 * @cvp: vocproc session
 * @dir: end of the vocproc
 * @port_id: AFE port at this end
 * @fmt: format of the port
 *
 * Return: 0 on success, a negative error code otherwise.
 */
int q6cvp_send_media_format(struct q6voice_session *cvp,
			    enum q6cvp_direction dir, u16 port_id,
			    const struct q6cvp_format *fmt)
{
	static const u32 params[] = {
		[Q6CVP_RX] = VSS_PARAM_RX_PORT_ENDPOINT_MEDIA_INFO,
		[Q6CVP_TX] = VSS_PARAM_TX_PORT_ENDPOINT_MEDIA_INFO,
		[Q6CVP_EC_REF] = VSS_PARAM_EC_REF_PORT_ENDPOINT_MEDIA_INFO,
	};
	struct vss_param_endpoint_media_format_info info = {
		.port_id = port_id,
		.num_channels = fmt->num_channels,
		.bits_per_sample = 16,
		.sample_rate = fmt->rate,
	};

	memcpy(info.channel_mapping, fmt->channel_map,
	       sizeof(info.channel_mapping));

	return q6cvp_set_param(cvp, VSS_MODULE_CVD_GENERIC, params[dir],
			       &info, sizeof(info));
}
EXPORT_SYMBOL_GPL(q6cvp_send_media_format);

/**
 * q6cvp_send_rx_mixer() - Play the call on both channels of a stereo port
 * @cvp: vocproc session with a committed topology
 * @fmt: format of the RX port, two channels
 *
 * The vocproc processes the downlink in mono.
 *
 * Return: 0 on success, a negative error code otherwise.
 */
int q6cvp_send_rx_mixer(struct q6voice_session *cvp,
			const struct q6cvp_format *fmt)
{
	struct vss_param_channel_mixer_info mixer = {
		.num_output_channels = 2,
		.num_input_channels = 1,
		.out_channel_map = { fmt->channel_map[0], fmt->channel_map[1] },
		.in_channel_map = { Q6CVP_CHANNEL_FL },
		.channel_weight_coeff = {
			{ CHMIXER_UNITY_GAIN }, { CHMIXER_UNITY_GAIN },
		},
	};
	struct vss_param_mfc_config_info mfc = {
		.sample_rate = fmt->rate,
		.bits_per_sample = 16,
		.num_channels = 2,
		.channel_type = { fmt->channel_map[0], fmt->channel_map[1] },
	};
	int ret;

	ret = q6cvp_set_param(cvp, AUDPROC_MODULE_ID_MFC,
			      AUDPROC_CHMIXER_PARAM_ID_COEFF,
			      &mixer, sizeof(mixer));
	if (ret)
		return ret;

	return q6cvp_set_param(cvp, AUDPROC_MODULE_ID_MFC,
			       AUDPROC_PARAM_ID_MFC_OUTPUT_MEDIA_FORMAT,
			       &mfc, sizeof(mfc));
}
EXPORT_SYMBOL_GPL(q6cvp_send_rx_mixer);

/**
 * q6cvp_mute_tx() - Mute the uplink of a vocproc
 * @cvp: vocproc session
 * @mute: true for silence, false for the microphone
 *
 * Return: 0 on success, a negative error code otherwise.
 */
int q6cvp_mute_tx(struct q6voice_session *cvp, bool mute)
{
	struct vss_ivolume_cmd_mute_v2_cmd cmd = {
		.hdr.pkt_size = sizeof(cmd),
		.hdr.opcode = VSS_IVOLUME_CMD_MUTE_V2,
		.direction = VSS_IVOLUME_DIRECTION_TX,
		.mute_flag = mute ? VSS_IVOLUME_MUTE_ON : VSS_IVOLUME_MUTE_OFF,
		.ramp_duration_ms = MUTE_RAMP_MS,
	};

	return q6voice_common_send(cvp, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvp_mute_tx);

int q6cvp_topology_commit(struct q6voice_session *cvp)
{
	struct apr_pkt cmd;

	cmd.hdr.pkt_size = APR_HDR_SIZE;
	cmd.hdr.opcode = VSS_IVOCPROC_CMD_TOPOLOGY_COMMIT;

	return q6voice_common_send(cvp, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvp_topology_commit);

int q6cvp_enable(struct q6voice_session *cvp, bool state)
{
	struct apr_pkt cmd;

	cmd.hdr.pkt_size = APR_HDR_SIZE;
	cmd.hdr.opcode = state ? VSS_IVOCPROC_CMD_ENABLE : VSS_IVOCPROC_CMD_DISABLE;

	return q6voice_common_send(cvp, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvp_enable);

static int q6cvp_probe(struct apr_device *adev)
{
	return q6voice_common_probe(adev, Q6VOICE_SERVICE_CVP);
}

static const struct of_device_id q6cvp_device_id[]  = {
	{ .compatible = "qcom,q6cvp" },
	{},
};
MODULE_DEVICE_TABLE(of, q6cvp_device_id);

static struct apr_driver qcom_q6cvp_driver = {
	.probe = q6cvp_probe,
	.remove = q6voice_common_remove,
	.callback = q6voice_common_callback,
	.driver = {
		.name = "qcom-q6cvp",
		.of_match_table = of_match_ptr(q6cvp_device_id),
	},
};

module_apr_driver(qcom_q6cvp_driver);

MODULE_AUTHOR("Stephan Gerhold <stephan@gerhold.net>");
MODULE_DESCRIPTION("Q6 Core Voice Processor");
MODULE_LICENSE("GPL");
