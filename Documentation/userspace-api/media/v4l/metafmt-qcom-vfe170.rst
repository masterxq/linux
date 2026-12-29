.. SPDX-License-Identifier: GPL-2.0-only

.. _v4l2-meta-fmt-qcom-vfe170-params:
.. _v4l2-meta-fmt-qcom-vfe170-stats:

************************************************************************************
V4L2_META_FMT_QCOM_VFE170_PARAMS ('QV7P'), V4L2_META_FMT_QCOM_VFE170_STATS ('QV7S')
************************************************************************************

Configuration parameters
========================

The VFE 170 of the Qualcomm SDM845 takes the settings of its image signal
processor from the metadata output node `msm_vfe<n>_pix_params`. The buffers
follow the generic :ref:`ISP parameters <v4l2-isp>` format, the blocks are those
of enum :c:type:`vfe170_params_block_type`.

A buffer only needs to contain the blocks that change. All blocks of a buffer
take effect with the same frame. The driver returns the buffer when it has
written the settings, its sequence number announces the first frame that is
processed with them.

Lens shading table
------------------

The position of the nodes of the lens shading table depends on the size of the
image at the input. With the size of one Bayer channel w x h, that is half the
size of the image, the cells of the mesh measure

.. code-block:: none

	cw = ALIGN(DIV_ROUND_UP(w, 16), m)
	ch = ALIGN(DIV_ROUND_UP(h, 12), m)

where m is the largest of 8, 4, 2 and 1 that meets all of these conditions, with
rest = (16 * cw - w + 1) / 2:

.. code-block:: none

	cw / m >= 9 and ch / m >= 9 and cw >= 18
	16 * cw - w < cw and 12 * ch - h < ch
	cw - rest >= 18
	cw / m - rest % (cw / m) >= 9

A buffer with a table that was made for other cells is refused. When there is no
such m, the image size does not allow lens shading correction.

Statistics
==========

The metadata capture node `msm_vfe<n>_pix_stats` delivers one buffer per frame.
It uses the same serialization as the parameters and contains one block of each
type of enum :c:type:`vfe170_stats_block_type`. The sequence number is the one of
the frame the statistics were taken from.

New types are added at the end. Which of them a driver knows follows from the
size of the metadata buffers that VIDIOC_G_FMT returns: it covers one block of
each type, in the order of the enumerations.

Qualcomm VFE 170 uAPI data types
================================

.. kernel-doc:: include/uapi/linux/media/qcom/vfe170-config.h
