/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Mesh of the lens shading correction, which is the same in the VFE and the BPS.
 */
#ifndef __QCOM_TITAN_LSC_H__
#define __QCOM_TITAN_LSC_H__

#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/types.h>

#define TITAN_LSC_CELLS_X		16
#define TITAN_LSC_CELLS_Y		12

/**
 * struct titan_lsc_mesh - Mesh for an image size
 *
 * The mesh has 16 x 12 cells centred on the image, in pixels of one Bayer
 * channel. The hardware interpolates bicubically between the nodes of cells
 * divided by 2^subdiv and linearly in between.
 *
 * @subdiv: Division of the cells as a power of two
 * @cell_w: Width of a cell
 * @cell_h: Height of a cell
 * @sub_w: Width of a part of a cell
 * @sub_h: Height of a part of a cell
 * @delta_x: Step of the linear interpolation in a line, Q20
 * @delta_y: Step of the linear interpolation in a column, Q20
 * @column: Cell of the first pixel
 * @row: Cell of the first line
 * @sub_column: Part of the cell of the first pixel
 * @sub_row: Part of the cell of the first line
 * @x: Position of the first pixel in the part
 * @y: Position of the first line in the part
 */
struct titan_lsc_mesh {
	u32 subdiv;
	u32 cell_w;
	u32 cell_h;
	u32 sub_w;
	u32 sub_h;
	u32 delta_x;
	u32 delta_y;
	u32 column;
	u32 row;
	u32 sub_column;
	u32 sub_row;
	u32 x;
	u32 y;
};

/**
 * titan_lsc_mesh_init() - Find the mesh for an image size
 * @width: Width of the image in pixels
 * @height: Height of the image in pixels
 * @m: Mesh
 *
 * The finest division that keeps the parts large enough gives the best result.
 *
 * Return: False if the correction is not possible for the size
 */
static inline bool titan_lsc_mesh_init(u32 width, u32 height,
				       struct titan_lsc_mesh *m)
{
	u32 w = width / 2;
	u32 h = height / 2;
	int subdiv;

	for (subdiv = 3; subdiv >= 0; subdiv--) {
		u32 over_x, over_y, off_x, off_y;

		m->subdiv = subdiv;
		m->sub_w = DIV_ROUND_UP(DIV_ROUND_UP(w, TITAN_LSC_CELLS_X),
					1 << subdiv);
		m->sub_h = DIV_ROUND_UP(DIV_ROUND_UP(h, TITAN_LSC_CELLS_Y),
					1 << subdiv);
		m->cell_w = m->sub_w << subdiv;
		m->cell_h = m->sub_h << subdiv;
		over_x = TITAN_LSC_CELLS_X * m->cell_w - w;
		over_y = TITAN_LSC_CELLS_Y * m->cell_h - h;
		off_x = (over_x + 1) / 2;
		off_y = (over_y + 1) / 2;

		if (m->sub_w < 9 || m->sub_h < 9 || m->cell_w < 18 ||
		    over_x >= m->cell_w || over_y >= m->cell_h ||
		    m->cell_w - off_x < 18 || m->sub_w - off_x % m->sub_w < 9)
			continue;

		m->delta_x = clamp_t(u32, (1U << 20) / m->sub_w, 0x200, 0x1c71c);
		m->delta_y = clamp_t(u32, (1U << 20) / m->sub_h, 0x400, 0x1c71c);
		m->column = off_x / m->cell_w;
		m->row = off_y / m->cell_h;
		m->sub_column = (off_x / m->sub_w) & ((1U << subdiv) - 1);
		m->sub_row = (off_y / m->sub_h) & ((1U << subdiv) - 1);
		m->x = off_x % m->sub_w;
		m->y = off_y % m->sub_h;
		return true;
	}

	return false;
}

#endif
