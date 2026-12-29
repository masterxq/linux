.. SPDX-License-Identifier: GPL-2.0-only

.. _v4l2-meta-fmt-qcom-lrme-vectors:

****************************************
V4L2_META_FMT_QCOM_LRME_VECTORS ('QLMV')
****************************************

Motion vectors of the low resolution motion estimation (LRME) of Qualcomm
platforms.

The LRME compares each image that is queued to `qcom-lrme-input` with the one
before. The images have the format :ref:`V4L2_PIX_FMT_QCOM_P010_DS
<V4L2-PIX-FMT-QCOM-P010-DS>`, one of the two reduced images in the buffer is
searched: the one whose number of pixels is closest to 240 x 136, provided that
it measures at least 36 x 24 and at most 540 x 360 pixels.

The metadata capture node `qcom-lrme-output` delivers one buffer per image, with
the timestamp of the image. The buffer is empty if there is no image before, or
if the search has failed. As the driver needs each image again for the next one,
it returns the buffer of an image together with the vectors of the following
image.

The format is line based. The searched image consists of blocks of 12 x 8
pixels. There is one data unit per block, one line per row of blocks. Blocks at
the right and lower border that are not covered completely by the image are moved
into the image. The lines follow each other without padding.

A data unit has three signed 16 bit values in little endian byte order:

.. flat-table:: Data unit
    :header-rows: 1
    :stub-columns: 0

    * - Offset
      - Meaning
    * - 0
      - Horizontal motion in 1/16 pixel of the searched image. The content of
        the block is found in the image before at the position of the block plus
        the motion.
    * - 2
      - Vertical motion, likewise
    * - 4
      - Bits 15:1 are the confidence, the block has no match if it is not
        positive. Bit 0 is reserved.
