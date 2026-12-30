// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm Titan 170 IPE and BPS - programs of the command DMA
 *
 * The values of the parameters go into bit fields of registers and into tables.
 * A command DMA for each core loads them from the packet.
 */

#include <linux/bitfield.h>
#include <linux/bug.h>
#include <linux/errno.h>
#include <linux/string.h>

#include "ipe-program.h"

#define CDM_CMD			GENMASK(31, 24)
#define CDM_CMD_DMI		0x1
#define CDM_CMD_REGISTERS	0x3
/* Number of registers, or of bytes minus one */
#define CDM_COUNT		GENMASK(15, 0)
#define CDM_OFFSET		GENMASK(23, 0)
#define CDM_DMI_SELECT		GENMASK(31, 24)

/* Load registers that follow each other */
void ipe_program_registers(struct ipe_program_writer *w, u32 offset,
			   const u32 *values, unsigned int count)
{
	__le32 *cmd = &w->commands[w->num_commands];
	unsigned int i;

	if (WARN_ON_ONCE(w->num_commands + count + 2 > w->max_commands))
		return;
	*cmd++ = cpu_to_le32(FIELD_PREP(CDM_CMD, CDM_CMD_REGISTERS) |
			     FIELD_PREP(CDM_COUNT, count));
	*cmd++ = cpu_to_le32(FIELD_PREP(CDM_OFFSET, offset));
	for (i = 0; i < count; i++)
		*cmd++ = cpu_to_le32(values[i]);
	w->num_commands += count + 2;
}

/* Load a table. Returns its memory, which is cleared. */
__le32 *ipe_program_table(struct ipe_program_writer *w, u32 offset,
			  unsigned int select, unsigned int count)
{
	__le32 *cmd = &w->commands[w->num_commands];
	__le32 *table = &w->tables[w->num_tables];

	if (WARN_ON_ONCE(w->num_commands + 3 > w->max_commands ||
			 w->num_tables + count > w->max_tables))
		return w->tables;
	cmd[0] = cpu_to_le32(FIELD_PREP(CDM_CMD, CDM_CMD_DMI) |
			     FIELD_PREP(CDM_COUNT, count * 4 - 1));
	cmd[1] = cpu_to_le32(w->tables_addr + w->num_tables * 4);
	cmd[2] = cpu_to_le32(FIELD_PREP(CDM_OFFSET, offset) |
			     FIELD_PREP(CDM_DMI_SELECT, select));
	w->num_commands += 3;
	w->num_tables += count;
	memset(table, 0, count * 4);
	return table;
}

/**
 * ipe_program_end() - Make a program of the last commands
 * @w: Commands
 * @list: List that gets the program
 * @max: Number of programs that @list has room for
 * @type: Tells the firmware what the program contains
 * @start: First command
 */
void ipe_program_end(struct ipe_program_writer *w,
		     struct ipe_fw_program_list *list, unsigned int max,
		     u32 type, unsigned int start)
{
	unsigned int num = le32_to_cpu(list->num);
	struct ipe_fw_program *program = &list->programs[num];

	if (w->num_commands == start || WARN_ON_ONCE(num >= max))
		return;
	program->addr = cpu_to_le32(w->commands_addr + start * 4);
	program->len = cpu_to_le32(IPE_FW_PROGRAM_LEN((w->num_commands - start) * 4));
	program->type = cpu_to_le32(type);
	list->num = cpu_to_le32(num + 1);
}

/* -----------------------------------------------------------------------------
 * Values in registers
 */

static s64 field_value(const struct ipe_field *f, const void *block, unsigned int i)
{
	const void *value = block + f->offset + i * f->size;

	switch (f->size) {
	case 1:
		return f->is_signed ? *(const s8 *)value : *(const u8 *)value;
	case 2:
		return f->is_signed ? *(const s16 *)value : *(const u16 *)value;
	default:
		return f->is_signed ? (s64)*(const s32 *)value : *(const u32 *)value;
	}
}

int ipe_check_fields(const struct ipe_field *f, unsigned int num,
		     const void *block)
{
	unsigned int i;

	for (; num; num--, f++) {
		s64 min = f->is_signed ? -BIT_ULL(f->width - 1) : 0;
		s64 max = BIT_ULL(f->width - f->is_signed) - 1;

		for (i = 0; i < f->count; i++) {
			s64 value = field_value(f, block, i);

			if (value < min || value > max)
				return -EINVAL;
		}
	}
	return 0;
}

void ipe_set_fields(const struct ipe_field *f, unsigned int num,
		    const void *block, u32 *regs)
{
	unsigned int i;

	for (; num; num--, f++)
		for (i = 0; i < f->count; i++) {
			unsigned int shift = f->shift + i % f->per_reg * f->step;
			u32 value = field_value(f, block, i);

			regs[f->reg + i / f->per_reg] |=
				(value & GENMASK(f->width - 1, 0)) << shift;
		}
}

int ipe_check_max(const u16 *values, unsigned int count, u16 max)
{
	unsigned int i;

	for (i = 0; i < count; i++)
		if (values[i] > max)
			return -EINVAL;
	return 0;
}

int ipe_check_signed(const s16 *values, unsigned int count, s16 limit)
{
	unsigned int i;

	for (i = 0; i < count; i++)
		if (values[i] < -limit || values[i] >= limit)
			return -EINVAL;
	return 0;
}
