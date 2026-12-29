.. SPDX-License-Identifier: GPL-2.0-only

.. _v4l2-meta-fmt-qcom-ipe170-params:

*******************************************
V4L2_META_FMT_QCOM_IPE170_PARAMS ('QI7P')
*******************************************

Configuration parameters
========================

The image processing engine (IPE) of the Qualcomm SDM845 takes the settings of
its blocks from the metadata output node `qcom-ipe-params`. The buffers follow
the generic :ref:`ISP parameters <v4l2-isp>` format, the blocks are those of enum
:c:type:`ipe170_params_block_type`.

While the node is streaming each frame takes one buffer from it. The buffer only
needs to contain the blocks that change, they apply to this frame and the next
ones. All blocks are off when the node starts to stream, and as long as it does
not stream.

There are two media devices with a set of nodes each, so that two streams with
their own formats and parameters can share the engine. `qcom-ipe` is for live
images. `qcom-ipe-offline` is for images that may take longer, like still images
next to a preview. A live image waits for a single one of these at most.

Qualcomm IPE 170 uAPI data types
================================

.. kernel-doc:: include/uapi/linux/media/qcom/ipe170-config.h
