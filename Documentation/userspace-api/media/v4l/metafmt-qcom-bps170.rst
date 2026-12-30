.. SPDX-License-Identifier: GPL-2.0-only

.. _v4l2-meta-fmt-qcom-bps170-params:

*******************************************
V4L2_META_FMT_QCOM_BPS170_PARAMS ('QB7P')
*******************************************

Configuration parameters
========================

The Bayer processing segment (BPS) of the Qualcomm SDM845 takes the settings of
its blocks from the metadata output node `qcom-bps-params`. The buffers follow
the generic :ref:`ISP parameters <v4l2-isp>` format, the blocks are those of enum
:c:type:`bps170_params_block_type`.

While the node is streaming each frame takes one buffer from it. The buffer only
needs to contain the blocks that change, they apply to this frame and the next
ones. All blocks are off when the node starts to stream, and as long as it does
not stream.

Qualcomm BPS 170 uAPI data types
================================

.. kernel-doc:: include/uapi/linux/media/qcom/bps170-config.h
