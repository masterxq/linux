/* SPDX-License-Identifier: GPL-2.0-only */
/* Qualcomm Titan 170 IPE and BPS - programs of the command DMA */

#ifndef __QCOM_IPE_PROGRAM_H__
#define __QCOM_IPE_PROGRAM_H__

#include <linux/stddef.h>
#include <linux/types.h>

#include "ipe-fw.h"

/* Memory for commands and tables in a packet */
struct ipe_program_writer {
	__le32 *commands;
	/* Address for the hardware */
	u32 commands_addr;
	unsigned int num_commands;
	unsigned int max_commands;
	__le32 *tables;
	u32 tables_addr;
	unsigned int num_tables;
	unsigned int max_tables;
};

void ipe_program_registers(struct ipe_program_writer *w, u32 offset,
			   const u32 *values, unsigned int count);
__le32 *ipe_program_table(struct ipe_program_writer *w, u32 offset,
			  unsigned int select, unsigned int count);
void ipe_program_end(struct ipe_program_writer *w,
		     struct ipe_fw_program_list *list, unsigned int max,
		     u32 type, unsigned int start);

/* An array of values in consecutive bit fields and registers */
struct ipe_field {
	u16 offset;
	u8 size;
	bool is_signed;
	u8 count;
	/* Index into the registers of the block */
	u16 reg;
	u8 shift;
	u8 width;
	u8 per_reg;
	u8 step;
};

#define IPE_ARRAY(type, member, _count, _reg, _shift, _width, _per_reg, _step)	\
	{									\
		.offset = offsetof(struct type, member),			\
		.size = sizeof(((struct type *)NULL)->member),			\
		.is_signed = is_signed_type(typeof(((struct type *)NULL)->member)), \
		.count = _count,						\
		.reg = _reg,							\
		.shift = _shift,						\
		.width = _width,						\
		.per_reg = _per_reg,						\
		.step = _step,							\
	}
#define IPE_FIELD(type, member, reg, shift, width)			\
	IPE_ARRAY(type, member, 1, reg, shift, width, 1, 0)

int ipe_check_fields(const struct ipe_field *f, unsigned int num,
		     const void *block);
void ipe_set_fields(const struct ipe_field *f, unsigned int num,
		    const void *block, u32 *regs);
int ipe_check_max(const u16 *values, unsigned int count, u16 max);
int ipe_check_signed(const s16 *values, unsigned int count, s16 limit);

#endif
