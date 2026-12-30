/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Layout of V4L2_PIX_FMT_QCOM_P010_DS, which the VFE writes for the IPE: the
 * image in P010, followed by the image reduced to a quarter and to a sixteenth
 * of its width and height. V4L2_PIX_FMT_QCOM_P010_DS64, which the BPS writes, has
 * got a further one.
 */
#ifndef __QCOM_TITAN_PYRAMID_H__
#define __QCOM_TITAN_PYRAMID_H__

#include <linux/align.h>
#include <linux/types.h>

#define TITAN_PYRAMID_ALIGN		64
#define TITAN_PYRAMID_REDUCED		2
#define TITAN_PYRAMID_REDUCED_MAX	3
/*
 * The IPE reads further than the last line of an image. There has to be memory
 * up to a multiple of 4 lines in a reduced image and of 16 lines of chroma.
 */
#define TITAN_READ_AHEAD_LINES		16

/**
 * struct titan_reduced_image - Reduced image
 *
 * 8 bytes hold 2x2 pixels, so that a line of memory has two lines of the image.
 *
 * @offset: Position in the buffer
 * @width: Width in pixels
 * @height: Height in pixels
 * @stride: Bytes from one line of memory to the next
 */
struct titan_reduced_image {
	u32 offset;
	u32 width;
	u32 height;
	u32 stride;
};

/**
 * titan_pyramid_layout_num() - Calculate the position of the reduced images
 * @width: Width of the image in pixels
 * @height: Height of the image in pixels
 * @stride: Bytes from one line of the image to the next
 * @num: Number of reduced images
 * @reduced: Reduced images, largest one first
 *
 * Return: Size of the buffer, with room for the IPE to read ahead
 */
static inline u32 titan_pyramid_layout_num(u32 width, u32 height, u32 stride,
					   unsigned int num,
					   struct titan_reduced_image *reduced)
{
	u32 offset = stride * height / 2 * 3;
	unsigned int i;

	for (i = 0; i < num; i++) {
		width = ALIGN(width, 8) / 4;
		height = ALIGN(height, 8) / 4;
		reduced[i].offset = offset;
		reduced[i].width = width;
		reduced[i].height = height;
		reduced[i].stride = ALIGN(width * 4, TITAN_PYRAMID_ALIGN);
		offset += reduced[i].stride * height / 2;
	}

	return offset + TITAN_READ_AHEAD_LINES * reduced[i - 1].stride;
}

/* The same for the two reduced images of V4L2_PIX_FMT_QCOM_P010_DS */
static inline u32 titan_pyramid_layout(u32 width, u32 height, u32 stride,
				       struct titan_reduced_image *reduced)
{
	return titan_pyramid_layout_num(width, height, stride,
					TITAN_PYRAMID_REDUCED, reduced);
}

#endif
