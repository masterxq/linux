/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * aw88258.h  --  interface of the AW88258 amplifier driver to a machine or platform driver
 */
#ifndef _AW88258_H
#define _AW88258_H

#include <linux/errno.h>
#include <linux/kconfig.h>

struct snd_soc_component;

/* "Amp Volume" steps of 0.5 dB, the last one is 0 dB */
#define AW88258_VOLUME_MAX	180

#if IS_REACHABLE(CONFIG_SND_SOC_AW88258)
int aw88258_set_volume_limit(struct snd_soc_component *component, unsigned int limit);
int aw88258_enable_sense(struct snd_soc_component *component, bool on);
int aw88258_set_protected(struct snd_soc_component *component, bool on);
#else
static inline int aw88258_set_volume_limit(struct snd_soc_component *component,
					   unsigned int limit)
{
	return -ENODEV;
}

static inline int aw88258_enable_sense(struct snd_soc_component *component, bool on)
{
	return -ENODEV;
}

static inline int aw88258_set_protected(struct snd_soc_component *component, bool on)
{
	return -ENODEV;
}
#endif

#endif
