/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Speaker protection in the HiFi3 firmware
 */
#ifndef _MT6785_SPK_GUARD_H_
#define _MT6785_SPK_GUARD_H_

#include <linux/ktime.h>

#include "mt6785-dsp-link.h"

/* Parameter blocks of the tuning file, one per task */
enum mt6785_spk_tuning {
	MT6785_SPK_TUNING_MUSIC,
	MT6785_SPK_TUNING_VOICE,
	MT6785_SPK_TUNINGS,
};

enum mt6785_spk_file {
	MT6785_SPK_FILE_MISSING,
	MT6785_SPK_FILE_INVALID,
	MT6785_SPK_FILE_VALID,
};

enum mt6785_spk_verdict {
	MT6785_SPK_KEEP,	/* nothing new, such as in silence */
	MT6785_SPK_GOOD,	/* the protection measures the speaker */
	MT6785_SPK_BAD,		/* it does not; see reason */
};

struct mt6785_spk_guard {
	struct device *dev;
	struct mt6785_dsp_link *link;

	/* files, kept once they are valid */
	enum mt6785_spk_file tuning_state;
	enum mt6785_spk_file calibration_state;
	void *tuning[MT6785_SPK_TUNINGS];
	u32 nominal;			/* resistance measured in the factory, private */
	bool reported;
	unsigned int rejected;		/* starts in a row that failed with the tuning */

	u32 table_boots;		/* the core start that knows the library table */
	bool active;			/* the library runs in this session */
	const char *reason;

	/* last answers of the firmware */
	bool signal;
	ktime_t signal_since;
	ktime_t changed;		/* last new measurement */
	ktime_t checked;		/* last answer */
	unsigned int blind_ms;		/* time with a signal since the last new measurement */
	unsigned int changes;
	u32 resistance;
	u32 permille;			/* of the factory value, 0 without a measurement */
	u32 permille_fast;
	int temperature;
	int temperature_fast;
	bool heard;			/* a signal in this session */
	bool measured;			/* a plausible new value in this session */
	unsigned int settled;		/* checks in a row with a settled resistance */
	unsigned int outside;		/* checks in a row with a fast value out of range */
	s32 threshold;			/* voltage limit of the tuning, dB, Q20 */
	s32 headroom;			/* the library adds this to it */
};

void mt6785_spk_guard_init(struct mt6785_spk_guard *guard, struct device *dev,
			   struct mt6785_dsp_link *link);
void mt6785_spk_guard_exit(struct mt6785_spk_guard *guard);
bool mt6785_spk_guard_load(struct mt6785_spk_guard *guard);
void mt6785_spk_guard_reject(struct mt6785_spk_guard *guard);
int mt6785_spk_guard_setup(struct mt6785_spk_guard *guard, u8 scene);
int mt6785_spk_guard_begin(struct mt6785_spk_guard *guard, u8 scene);
int mt6785_spk_guard_set_headroom(struct mt6785_spk_guard *guard, u8 scene, s32 headroom);
enum mt6785_spk_verdict mt6785_spk_guard_check(struct mt6785_spk_guard *guard, u8 scene);

#endif
