// SPDX-License-Identifier: GPL-2.0-only
//
// aw88258.c  --  Awinic AW88258 (chip ID 0x1852) smart power amplifier, without DSP
//
// Register map, power sequence and the register profile format follow the Awinic aw882xx
// vendor driver v0.2.6 (Copyright (c) 2019 AWINIC Technology CO., LTD, Nick Li, GPL-2.0 or
// later), aw882xx.[ch] and aw882xx_reg.h. The chip itself only reports the ID 0x1852.
//
// The vendor design protects the loudspeaker with a DSP algorithm (excursion and temperature
// via the I/V sense feedback). That is up to the driver of the speaker path; this driver only
// keeps the hardware within the vendor settings:
//  - the amplifier starts muted and powered down, and is only powered up with "Amp Switch" on
//  - "Amp Volume" covers the full attenuation range down to 0 dB, as the vendor driver runs it
//    during a speakerphone call; it starts at the mute end. A lower limit for media playback is
//    a policy of the user of the control (UCM, sound server), not of this driver. The driver of
//    the speaker path can set a hard limit with aw88258_set_volume_limit()
//  - the profile cannot raise the speaker gain or the boost peak current above the caps below
//  - a low battery and a cold chip lower the level and the boost peak current while playing, as
//    the tables of the vendor say (aw882xx_monitor.bin)
//  - while playing, the status flags (over-temperature, over-current, boost over-current,
//    over/under voltage) are polled; any of them powers the amplifier down until the next start.
//    A status that cannot be read says nothing about the amplifier and is only read again; the
//    polling pauses while the system sleeps, when the I2C controller is not available
//  - when the bus stays away or a volume cannot be confirmed, the amplifier is silenced with its
//    reset line and set up again when the bus works
// The vendor files are loaded with request_firmware() and are not part of this driver.

#include <linux/bitfield.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/workqueue.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/tlv.h>

#include "aw88258.h"

#define AW_REG_ID		0x00
#define AW_REG_SYSST		0x01
#define AW_REG_SYSINT		0x02
#define AW_REG_SYSINTM		0x03
#define AW_REG_SYSCTRL		0x04
#define AW_REG_SYSCTRL2		0x05
#define AW_REG_I2SCTRL		0x06
#define AW_REG_I2SCFG1		0x07
#define AW_REG_HAGCCFG4		0x0c
#define AW_REG_VBAT		0x12
#define AW_REG_TEMP		0x13
#define AW_REG_VTMCTRL3		0x56
#define AW_REG_PLLCTRL1		0x66
#define AW_REG_TESTCTRL2	0x71
#define AW_REG_EFCTRL1		0x72
#define AW_REG_EFRH		0x78
#define AW_REG_EFRM1		0x7a
#define AW_REG_EFRL		0x7b
#define AW_REG_MAX		0x7d

#define AW_CHIP_ID		0x1852

/* SYSST */
#define AW_SYSST_PLLS		BIT(0)
#define AW_SYSST_OTHS		BIT(1)
#define AW_SYSST_OCDS		BIT(3)
#define AW_SYSST_CLKS		BIT(4)
#define AW_SYSST_BSTOCS		BIT(11)
#define AW_SYSST_UVLS		BIT(14)
#define AW_SYSST_OVP2S		BIT(15)
#define AW_SYSST_FAULTS		(AW_SYSST_OTHS | AW_SYSST_OCDS | AW_SYSST_BSTOCS | \
				 AW_SYSST_UVLS | AW_SYSST_OVP2S)
/* SYSCTRL */
#define AW_SPK_GAIN_MASK	GENMASK(14, 12)
#define AW_AMPPD		BIT(1)
#define AW_PWDN			BIT(0)
/* SYSCTRL2 */
#define AW_HMUTE		BIT(4)
#define AW_BST_IPEAK_MASK	GENMASK(3, 0)
/* I2SCTRL */
#define AW_CHSEL_MASK		GENMASK(11, 10)
#define AW_I2SFS_MASK		GENMASK(7, 6)
#define AW_I2SBCK_MASK		GENMASK(5, 4)
#define AW_I2SSR_MASK		GENMASK(3, 0)
/* I2SCFG1 */
#define AW_DOHZ			BIT(4)
#define AW_I2STXEN		BIT(0)
/* EFRH, EFRM1: deviation of the voltage and current sense in 1/1000, from the factory */
#define AW_EF_SENSE_MASK	GENMASK(9, 0)
/* VTMCTRL3: factor of the voltage sense */
#define AW_SENSE_UNITY		8192
/* HAGCCFG4 */
#define AW_VOL_MASK		GENMASK(15, 8)
#define AW_VOL_MUTE		0xf0	/* 90 dB attenuation */
/* PLLCTRL1 */
#define AW_CCO_MUX		BIT(14)
/* TESTCTRL2 */
#define AW_DITHER_EN		BIT(7)

#define AW_SYSINTM_ALL		0xefbf	/* vendor: all interrupts masked */

/*
 * I2SCTRL CHSEL: which slot of the stereo I2S frame the amplifier plays. The vendor profile
 * selects the left slot and relies on the Android HAL to downmix to mono for the single
 * loudspeaker. Without that HAL the amplifier mixes the slots itself ((L + R) / 2), so a
 * stereo stream is played completely; left or right only are kept for stereo pairs.
 */
enum {
	AW_CHSEL_LEFT = 1,
	AW_CHSEL_RIGHT = 2,
	AW_CHSEL_MONO = 3,
};

/*
 * Caps on the register profile. The tables for battery and temperature replace the peak
 * current; above its cap only for a stream with a protection of the speaker.
 */
#define AW_SPK_GAIN_MAX		4
#define AW_BST_IPEAK_MAX	8	/* 3.5 A */
#define AW_BST_IPEAK_TABLE_MAX	10	/* 4 A */

/* "Amp Volume": 0.5 dB steps from 90 dB attenuation (step 0, treated as mute) to 0 dB */
#define AW_MAX_ATTEN_HALF_DB	AW88258_VOLUME_MAX
#define AW_VOL_STEPS		AW_MAX_ATTEN_HALF_DB

#define AW_FAULT_POLL_MS	1000
/* So many failed status reads in a row are not a short disturbance any more. */
#define AW_BUS_ERRORS_MAX	3
/* So often a stream tries to get a lost amplifier back, once per poll. */
#define AW_RECOVER_MAX		30
#define AW_PROFILE_MAX_LEN	512
/* The first look at battery and temperature, when the converter had time for them */
#define AW_FIRST_POLL_MS	100

/* File with the limits for a low battery and for the cold */
#define AW_MONITOR_FILE		"aw882xx_monitor.bin"
#define AW_MONITOR_VERSION	0x00010000
#define AW_MONITOR_LEVELS	8
#define AW_MONITOR_ALPHA	1000	/* no smoothing over the mean value */

struct aw88258_monitor_table {
	__le32 enable;
	__le32 alpha;
	__le32 count;
	__le32 size;
	__le32 offset;
};

struct aw88258_monitor_file {
	__le32 checksum;		/* of all bytes after it */
	__le32 version;
	char chip[8];
	__le32 tool;
	__le32 enable;
	__le32 interval;		/* ms */
	__le32 samples;			/* for a mean value */
	__le32 use_ipeak;
	__le32 use_volume;
	__le32 use_headroom;
	struct aw88258_monitor_table temperature;	/* degrees */
	struct aw88258_monitor_table battery;		/* mV */
};

struct aw88258_monitor_entry {
	__le16 min;
	__le16 max;
	__le16 ipeak;
	__le16 volume;			/* like the VOL field */
	__le32 headroom;
};

static_assert(sizeof(struct aw88258_monitor_file) == 0x54);
static_assert(sizeof(struct aw88258_monitor_entry) == 12);

/* A range of the battery or the temperature. Between two ranges the last one holds. */
struct aw88258_level {
	int min;
	int max;
	unsigned int ipeak;
	unsigned int steps;		/* attenuation, 0.5 dB */
	s32 headroom;			/* dB, Q20, for the protection of the speaker */
};

struct aw88258_monitor {
	enum aw88258_file file;
	bool reported;
	unsigned int interval_ms;
	int samples;
	struct aw88258_level battery[AW_MONITOR_LEVELS];
	struct aw88258_level temperature[AW_MONITOR_LEVELS];
	unsigned int batteries, temperatures;

	unsigned int fresh;		/* so many samples count at once, without hysteresis */
	ktime_t next;
	int count;			/* samples in the sums */
	int sum_mv, sum_celsius;
	int mv, celsius;		/* last mean values */
	const struct aw88258_level *by_battery, *by_temperature;
	struct aw88258_level now;	/* the stricter value of both, ipeak 0: none yet */
};

struct aw88258 {
	struct device *dev;
	struct regmap *regmap;
	struct gpio_desc *reset;
	const char *fw_name;
	struct delayed_work fault_work;
	struct mutex lock;		/* state, controls, register sequences */
	struct dentry *debugfs;
	bool profile_loaded;
	bool stream_on;			/* playback stream unmuted by ASoC */
	bool running;
	bool fault;
	bool spk_switch;		/* "Amp Switch", default off */
	unsigned int chsel;		/* "Amp Channel": I2S slot(s) played, AW_CHSEL_* */
	unsigned int vol;		/* "Amp Volume" steps, starts at 0 = 90 dB attenuation */
	unsigned int vol_limit;		/* upper bound of the steps that reach the amplifier */
	struct aw88258_monitor monitor;
	unsigned int last_sysst;
	bool protected;			/* see aw88258_set_protected() */
	bool sense;			/* return current and voltage over I2S */
	bool suspended;			/* system sleep: no status polling */
	bool lost;			/* reset to be silent, waits for the bus */
	bool was_reset;			/* the profile got lost with that */
	unsigned int recoveries;	/* attempts since it was lost */
	unsigned int i2sctrl;		/* I2S format of the running stream */
	unsigned int pllctrl1;
	unsigned int bus_failures;	/* failed status reads in a row */
	int bus_error;			/* result of the last status read */
	unsigned int bus_errors;	/* failed status reads since probe */
	ktime_t bus_error_time;		/* boot time of the last one */
};

static const struct regmap_config aw88258_regmap = {
	.reg_bits = 8,
	.val_bits = 16,
	.max_register = AW_REG_MAX,
	.cache_type = REGCACHE_NONE,
};

/* vendor conversions */
static int aw88258_millivolt(unsigned int reg)
{
	return (reg & 0x3ff) * 6025 / 1023;
}

static int aw88258_celsius(unsigned int reg)
{
	return sign_extend32(reg & 0x3ff, 9);
}

/* attenuation in 0.5 dB steps -> VOL field: upper nibble 6 dB, lower nibble 0.5 dB (0..11) */
static unsigned int aw88258_vol_reg(unsigned int steps)
{
	unsigned int att = AW_MAX_ATTEN_HALF_DB - min(steps, AW_VOL_STEPS);

	return ((att / 12) << 4) | (att % 12);
}

/* The limits do not add up: the lowest of them holds. */
static unsigned int aw88258_limit(struct aw88258 *aw)
{
	return min(aw->vol_limit, AW_VOL_STEPS - aw->monitor.now.steps);
}

static int aw88258_apply_volume(struct aw88258 *aw)
{
	unsigned int vol = AW_VOL_MUTE, val;
	int ret;

	if (aw->spk_switch)
		vol = aw88258_vol_reg(min(aw->vol, aw88258_limit(aw)));
	ret = regmap_update_bits(aw->regmap, AW_REG_HAGCCFG4, AW_VOL_MASK, vol << 8);
	if (!ret)
		ret = regmap_read(aw->regmap, AW_REG_HAGCCFG4, &val);
	if (ret)
		return ret;
	if (FIELD_GET(AW_VOL_MASK, val) != vol)
		return -EIO;
	return regmap_update_bits(aw->regmap, AW_REG_SYSCTRL2, AW_HMUTE,
				  aw->spk_switch ? 0 : AW_HMUTE);
}

/*
 * The amplifier sends the current in the left and the voltage in the right
 * slot. The profile sets the contents; without a listener the output is Hi-Z.
 */
static int aw88258_apply_sense(struct aw88258 *aw)
{
	return regmap_update_bits(aw->regmap, AW_REG_I2SCFG1, AW_I2STXEN | AW_DOHZ,
				  aw->sense ? AW_I2STXEN : AW_DOHZ);
}

/* Correct the ratio of voltage and current by the values measured in the factory. */
static int aw88258_calibrate_sense(struct aw88258 *aw)
{
	unsigned int i, v;
	int current_dev, voltage_dev;
	int ret;

	ret = regmap_read(aw->regmap, AW_REG_EFRM1, &i);
	if (!ret)
		ret = regmap_read(aw->regmap, AW_REG_EFRH, &v);
	if (ret)
		return ret;

	current_dev = sign_extend32(FIELD_GET(AW_EF_SENSE_MASK, i), 9);
	voltage_dev = sign_extend32(FIELD_GET(AW_EF_SENSE_MASK, v), 9);
	return regmap_write(aw->regmap, AW_REG_VTMCTRL3,
			    AW_SENSE_UNITY * (1000 + current_dev) / (1000 + voltage_dev));
}

/* Before the first look at the battery the peak current of the capped profile holds. */
static int aw88258_apply_ipeak(struct aw88258 *aw)
{
	unsigned int ipeak = aw->monitor.now.ipeak;

	if (!ipeak)
		return 0;
	if (!aw->protected)
		ipeak = min(ipeak, AW_BST_IPEAK_MAX);
	return regmap_update_bits(aw->regmap, AW_REG_SYSCTRL2, AW_BST_IPEAK_MASK, ipeak);
}

static unsigned int aw88258_chsel(struct aw88258 *aw)
{
	return FIELD_PREP(AW_CHSEL_MASK, aw->protected ? AW_CHSEL_LEFT : aw->chsel);
}

/* Tries every step, and returns the first error. */
static int aw88258_power_down(struct aw88258 *aw)
{
	int ret, err;

	ret = regmap_update_bits(aw->regmap, AW_REG_HAGCCFG4, AW_VOL_MASK, AW_VOL_MUTE << 8);
	err = regmap_update_bits(aw->regmap, AW_REG_SYSCTRL2, AW_HMUTE, AW_HMUTE);
	ret = ret ?: err;
	err = regmap_update_bits(aw->regmap, AW_REG_I2SCFG1, AW_I2STXEN | AW_DOHZ, AW_DOHZ);
	ret = ret ?: err;
	err = regmap_update_bits(aw->regmap, AW_REG_SYSCTRL, AW_PWDN, AW_PWDN);
	return ret ?: err;
}

/*
 * Vendor profile: records of 4 bytes, register address and value as little-endian u16, no
 * header and no checksum. Written in file order with the caps applied; ID/status/interrupt
 * registers and the efuse block are never written (0x00 = soft reset, 0x72.. = efuse program).
 */
static int aw88258_load_profile(struct aw88258 *aw)
{
	const struct firmware *fw;
	unsigned int i, written = 0;
	int ret;

	ret = request_firmware(&fw, aw->fw_name, aw->dev);
	if (ret) {
		dev_err(aw->dev, "profile %s: %d\n", aw->fw_name, ret);
		return ret;
	}
	if (!fw->size || fw->size % 4 || fw->size > AW_PROFILE_MAX_LEN) {
		dev_err(aw->dev, "profile %s: bad size %zu\n", aw->fw_name, fw->size);
		ret = -EINVAL;
		goto out;
	}

	for (i = 0; i < fw->size; i += 4) {
		unsigned int reg = fw->data[i] | fw->data[i + 1] << 8;
		unsigned int val = fw->data[i + 2] | fw->data[i + 3] << 8;

		if (reg <= AW_REG_SYSINT || reg > AW_REG_MAX ||
		    (reg >= AW_REG_EFCTRL1 && reg <= AW_REG_EFRL)) {
			dev_warn(aw->dev, "profile: register 0x%02x skipped\n", reg);
			continue;
		}

		switch (reg) {
		case AW_REG_SYSINTM:
			val = AW_SYSINTM_ALL;
			break;
		case AW_REG_SYSCTRL:
			if (FIELD_GET(AW_SPK_GAIN_MASK, val) > AW_SPK_GAIN_MAX)
				val = (val & ~AW_SPK_GAIN_MASK) |
				      FIELD_PREP(AW_SPK_GAIN_MASK, AW_SPK_GAIN_MAX);
			val |= AW_PWDN;
			break;
		case AW_REG_SYSCTRL2:
			if (FIELD_GET(AW_BST_IPEAK_MASK, val) > AW_BST_IPEAK_MAX)
				val = (val & ~AW_BST_IPEAK_MASK) | AW_BST_IPEAK_MAX;
			val |= AW_HMUTE;
			break;
		case AW_REG_I2SCTRL:
			val = (val & ~AW_CHSEL_MASK) | aw88258_chsel(aw);
			break;
		case AW_REG_I2SCFG1:
			/* I/V sense feedback only while playing, see aw88258_apply_sense() */
			val = (val & ~AW_I2STXEN) | AW_DOHZ;
			break;
		case AW_REG_HAGCCFG4:
			val = (val & ~AW_VOL_MASK) | (AW_VOL_MUTE << 8);
			break;
		case AW_REG_TESTCTRL2:
			ret = regmap_update_bits(aw->regmap, reg, AW_DITHER_EN, val & AW_DITHER_EN);
			if (ret)
				goto out;
			written++;
			continue;
		}

		ret = regmap_write(aw->regmap, reg, val);
		if (ret)
			goto out;
		written++;
	}
	ret = aw88258_calibrate_sense(aw);
	if (ret)
		goto out;
	aw->profile_loaded = true;
	aw->was_reset = false;
	dev_info(aw->dev, "profile %s: %u registers written (capped, muted)\n",
		 aw->fw_name, written);
out:
	release_firmware(fw);
	return ret;
}

/* vendor: reset low 1 ms, high, 2 ms */
static void aw88258_reset(struct aw88258 *aw)
{
	gpiod_set_value_cansleep(aw->reset, 1);
	usleep_range(1000, 1500);
	gpiod_set_value_cansleep(aw->reset, 0);
	usleep_range(2000, 2500);
}

/* Called with the lock held; the resume callback restarts the polling after system sleep. */
static void aw88258_poll(struct aw88258 *aw, unsigned int delay_ms)
{
	if ((aw->running || aw->lost) && !aw->suspended)
		schedule_delayed_work(&aw->fault_work, msecs_to_jiffies(delay_ms));
}

/* Silence the amplifier without the bus: after the reset it is muted and powered down. */
static void aw88258_silence(struct aw88258 *aw)
{
	if (aw->reset)
		aw88258_reset(aw);
	else
		aw88258_power_down(aw);
	aw->running = false;
	aw->profile_loaded = false;
	aw->was_reset = true;
}

/* The level of the amplifier is not known: silence it. The poll sets it up again. */
static void aw88258_lose(struct aw88258 *aw, int err)
{
	if (!aw->lost) {
		dev_err(aw->dev, "level not certain (%d): amplifier reset\n", err);
		aw->recoveries = 0;
	}
	aw88258_silence(aw);
	aw->lost = true;
	if (aw->recoveries < AW_RECOVER_MAX)
		aw88258_poll(aw, AW_FAULT_POLL_MS);
}

/*
 * Bring a changed volume or limit to the running amplifier. Returns 1 when it
 * confirmed the level, 0 when it is off.
 */
static int aw88258_update_volume(struct aw88258 *aw)
{
	int ret;

	if (!aw->running)
		return 0;

	ret = aw88258_apply_volume(aw);
	if (ret) {
		aw88258_lose(aw, ret);
		return ret;
	}
	return 1;
}

/* Battery and temperature */

static int aw88258_parse_table(const struct firmware *fw,
			       const struct aw88258_monitor_table *table,
			       struct aw88258_level *levels, unsigned int *levels_count)
{
	u32 count = le32_to_cpu(table->count), offset = le32_to_cpu(table->offset), i;
	const struct aw88258_monitor_entry *entry = (const void *)(fw->data + offset);

	if (le32_to_cpu(table->enable) != 1 || le32_to_cpu(table->alpha) != AW_MONITOR_ALPHA ||
	    le32_to_cpu(table->size) != sizeof(*entry) || !count || count > AW_MONITOR_LEVELS ||
	    !IS_ALIGNED(offset, sizeof(u32)) || offset > fw->size ||
	    fw->size - offset < count * sizeof(*entry))
		return -EINVAL;

	for (i = 0; i < count; i++) {
		unsigned int volume = le16_to_cpu(entry[i].volume);

		levels[i] = (struct aw88258_level) {
			.min = (s16)le16_to_cpu(entry[i].min),
			.max = (s16)le16_to_cpu(entry[i].max),
			.ipeak = le16_to_cpu(entry[i].ipeak),
			.steps = (volume >> 4) * 12 + (volume & 0xf),
			.headroom = (s32)le32_to_cpu(entry[i].headroom),
		};
		/* from good to bad, and no value that would raise anything */
		if (levels[i].min > levels[i].max || (i && levels[i].max >= levels[i - 1].min) ||
		    !levels[i].ipeak || levels[i].ipeak > AW_BST_IPEAK_TABLE_MAX ||
		    volume > AW_VOL_MUTE || (volume & 0xf) >= 12 || levels[i].headroom > 0)
			return -EINVAL;
	}
	*levels_count = count;
	return 0;
}

static int aw88258_parse_monitor(struct aw88258_monitor *monitor, const struct firmware *fw)
{
	const struct aw88258_monitor_file *file = (const void *)fw->data;
	u32 sum = 0;
	size_t i;
	int ret;

	if (fw->size < sizeof(*file) || le32_to_cpu(file->version) != AW_MONITOR_VERSION)
		return -EINVAL;
	for (i = sizeof(file->checksum); i < fw->size; i++)
		sum += fw->data[i];
	monitor->interval_ms = le32_to_cpu(file->interval);
	monitor->samples = le32_to_cpu(file->samples);
	/* Limits that are switched off in part are none. */
	if (sum != le32_to_cpu(file->checksum) || le32_to_cpu(file->enable) != 1 ||
	    le32_to_cpu(file->use_ipeak) != 1 || le32_to_cpu(file->use_volume) != 1 ||
	    le32_to_cpu(file->use_headroom) != 1 || !monitor->interval_ms ||
	    monitor->interval_ms > 60 * MSEC_PER_SEC ||
	    monitor->samples <= 0 || monitor->samples > 60)
		return -EINVAL;

	ret = aw88258_parse_table(fw, &file->battery, monitor->battery, &monitor->batteries);
	if (ret)
		return ret;
	return aw88258_parse_table(fw, &file->temperature, monitor->temperature,
				   &monitor->temperatures);
}

/* The file may appear long after the driver: try again with each stream. */
static void aw88258_load_monitor(struct aw88258 *aw)
{
	struct aw88258_monitor *monitor = &aw->monitor;
	const struct firmware *fw;

	if (monitor->file == AW88258_FILE_VALID)
		return;
	if (firmware_request_nowarn(&fw, AW_MONITOR_FILE, aw->dev)) {
		monitor->file = AW88258_FILE_MISSING;
	} else {
		monitor->file = aw88258_parse_monitor(monitor, fw) ? AW88258_FILE_INVALID :
								     AW88258_FILE_VALID;
		release_firmware(fw);
	}
	if (monitor->file != AW88258_FILE_VALID && !monitor->reported) {
		dev_warn(aw->dev, "no limits for battery and cold: %s %s\n", AW_MONITOR_FILE,
			 monitor->file == AW88258_FILE_MISSING ? "missing" : "invalid");
		monitor->reported = true;
	}
}

static const struct aw88258_level *aw88258_find_level(const struct aw88258_level *levels,
						      unsigned int count, int value,
						      const struct aw88258_level *last)
{
	unsigned int i;

	for (i = 0; i < count; i++)
		if (value >= levels[i].min && (!last || value <= levels[i].max))
			return &levels[i];
	return last ?: &levels[count - 1];
}

/* Take over new mean values. */
static void aw88258_monitor_set(struct aw88258 *aw, int mv, int celsius)
{
	struct aw88258_monitor *monitor = &aw->monitor;
	const struct aw88258_level *a, *b;
	struct aw88258_level old = monitor->now;

	monitor->mv = mv;
	monitor->celsius = celsius;
	a = aw88258_find_level(monitor->battery, monitor->batteries, mv,
			       monitor->fresh ? NULL : monitor->by_battery);
	b = aw88258_find_level(monitor->temperature, monitor->temperatures, celsius,
			       monitor->fresh ? NULL : monitor->by_temperature);
	if (monitor->fresh)
		monitor->fresh--;
	monitor->by_battery = a;
	monitor->by_temperature = b;
	monitor->now.ipeak = min(a->ipeak, b->ipeak);
	monitor->now.steps = max(a->steps, b->steps);
	monitor->now.headroom = min(a->headroom, b->headroom);

	if (monitor->now.ipeak != old.ipeak) {
		int ret = aw88258_apply_ipeak(aw);

		/* While it is off, the next start does this again. */
		if (ret && aw->running) {
			aw88258_lose(aw, ret);
			return;
		}
	}
	if (monitor->now.steps != old.steps)
		aw88258_update_volume(aw);
}

/* Called with every poll while the amplifier plays; the values need its converter. */
static void aw88258_monitor_poll(struct aw88258 *aw)
{
	struct aw88258_monitor *monitor = &aw->monitor;
	unsigned int battery, temperature;
	ktime_t now = ktime_get();

	if (monitor->file != AW88258_FILE_VALID ||
	    (!monitor->fresh && ktime_before(now, monitor->next)))
		return;
	if (regmap_read(aw->regmap, AW_REG_VBAT, &battery) ||
	    regmap_read(aw->regmap, AW_REG_TEMP, &temperature))
		return;

	monitor->next = ktime_add_ms(now, monitor->interval_ms);
	monitor->sum_mv += aw88258_millivolt(battery);
	monitor->sum_celsius += aw88258_celsius(temperature);
	monitor->count++;
	if (!monitor->fresh && monitor->count < monitor->samples)
		return;
	aw88258_monitor_set(aw, monitor->sum_mv / monitor->count,
			    monitor->sum_celsius / monitor->count);
	monitor->count = 0;
	monitor->sum_mv = 0;
	monitor->sum_celsius = 0;
}

static int aw88258_apply_format(struct aw88258 *aw)
{
	int ret;

	ret = regmap_update_bits(aw->regmap, AW_REG_I2SCTRL,
				 AW_CHSEL_MASK | AW_I2SFS_MASK | AW_I2SBCK_MASK | AW_I2SSR_MASK,
				 aw88258_chsel(aw) | aw->i2sctrl);
	if (ret)
		return ret;
	return regmap_update_bits(aw->regmap, AW_REG_PLLCTRL1, AW_CCO_MUX, aw->pllctrl1);
}

/*
 * After a pause battery and temperature may be anything: the first sample
 * counts at once, and so does the second in case the converter was not ready
 * for the first. Until then the last limits hold.
 */
static int aw88258_start(struct aw88258 *aw)
{
	unsigned int sysst = 0;
	int ret, i;

	if (aw->running)
		return 0;
	if (!aw->profile_loaded) {
		if (!aw->was_reset)
			return -ENODEV;
		/* The poll writes the profile again and comes back. */
		aw->lost = true;
		aw->recoveries = 0;
		aw88258_poll(aw, 0);
		return 0;
	}

	regmap_update_bits(aw->regmap, AW_REG_SYSCTRL2, AW_HMUTE, AW_HMUTE);
	aw88258_apply_sense(aw);
	ret = aw88258_apply_ipeak(aw);
	if (!ret)
		ret = regmap_update_bits(aw->regmap, AW_REG_I2SCTRL, AW_CHSEL_MASK,
					 aw88258_chsel(aw));
	if (!ret)
		ret = regmap_update_bits(aw->regmap, AW_REG_SYSCTRL, AW_PWDN, 0);
	if (ret) {
		aw88258_lose(aw, ret);
		return ret;
	}
	usleep_range(2000, 2500);

	/* vendor: up to 10 x 2 ms for PLL lock and clock OK (needs BCK/WS from the AFE) */
	for (i = 0; i < 10; i++) {
		ret = regmap_read(aw->regmap, AW_REG_SYSST, &sysst);
		if (!ret && (sysst & (AW_SYSST_PLLS | AW_SYSST_CLKS)) ==
			    (AW_SYSST_PLLS | AW_SYSST_CLKS) && !(sysst & AW_SYSST_FAULTS))
			break;
		usleep_range(2000, 2500);
	}
	aw->last_sysst = sysst;
	if (i == 10) {
		dev_err(aw->dev, "start: SYSST 0x%04x (PLL/clock not ok or fault), staying off\n",
			sysst);
		ret = ret ?: aw88258_power_down(aw);
		if (ret)
			aw88258_lose(aw, ret);
		return -EIO;
	}

	/* read-to-clear interrupt status, then volume/unmute as the controls say */
	regmap_read(aw->regmap, AW_REG_SYSINT, &sysst);
	regmap_read(aw->regmap, AW_REG_SYSINT, &sysst);
	ret = aw88258_apply_volume(aw);
	if (ret) {
		aw88258_lose(aw, ret);
		return ret;
	}
	aw->running = true;
	aw->fault = false;
	aw->lost = false;
	aw->bus_error = 0;
	aw->bus_failures = 0;
	aw->monitor.fresh = 2;
	aw->monitor.count = 0;
	aw->monitor.sum_mv = 0;
	aw->monitor.sum_celsius = 0;
	aw88258_poll(aw, AW_FIRST_POLL_MS);
	return 0;
}

static void aw88258_stop(struct aw88258 *aw)
{
	int ret;

	aw->running = false;
	aw->lost = false;
	ret = aw88258_power_down(aw);
	if (ret) {
		dev_err(aw->dev, "not switched off (%d): amplifier reset\n", ret);
		aw88258_silence(aw);
	}
}

/* Try to get the amplifier back after a reset; it stays silent until this succeeds. */
static void aw88258_recover(struct aw88258 *aw)
{
	int ret;

	if (!aw->stream_on || !aw->spk_switch) {
		aw->lost = false;
		return;
	}

	aw->recoveries++;
	ret = aw88258_load_profile(aw);
	if (!ret)
		ret = aw88258_apply_format(aw);
	if (!ret)
		ret = aw88258_start(aw);
	if (ret) {
		aw->profile_loaded = false;
		if (aw->recoveries < AW_RECOVER_MAX)
			aw88258_poll(aw, AW_FAULT_POLL_MS);
		else
			dev_err(aw->dev, "amplifier stays silent: %d\n", ret);
		return;
	}
	dev_info(aw->dev, "amplifier plays again\n");
}

static void aw88258_fault_work(struct work_struct *work)
{
	struct aw88258 *aw = container_of(work, struct aw88258, fault_work.work);
	unsigned int sysst;
	int ret;

	mutex_lock(&aw->lock);
	if (aw->suspended)
		goto out;
	if (aw->lost)
		aw88258_recover(aw);
	if (!aw->running)
		goto out;

	ret = regmap_read(aw->regmap, AW_REG_SYSST, &sysst);
	if (ret) {
		/*
		 * A single failure says nothing about the amplifier. When it
		 * lasts, nobody knows any more what the amplifier does.
		 */
		if (!aw->bus_error)
			dev_warn(aw->dev, "status not readable: %d\n", ret);
		aw->bus_error = ret;
		aw->bus_errors++;
		aw->bus_error_time = ktime_get_boottime();
		if (++aw->bus_failures >= AW_BUS_ERRORS_MAX) {
			aw88258_lose(aw, ret);
			goto out;
		}
		goto poll;
	}
	aw->bus_failures = 0;
	if (aw->bus_error) {
		dev_info(aw->dev, "status readable again, SYSST 0x%04x\n", sysst);
		aw->bus_error = 0;
	}

	aw->last_sysst = sysst;
	if (sysst & AW_SYSST_FAULTS) {
		dev_err(aw->dev, "fault, SYSST 0x%04x: amplifier powered down\n", sysst);
		aw->fault = true;
		aw88258_stop(aw);
		goto out;
	}
	aw88258_monitor_poll(aw);
poll:
	aw88258_poll(aw, AW_FAULT_POLL_MS);
out:
	mutex_unlock(&aw->lock);
}

static int aw88258_hw_params(struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params, struct snd_soc_dai *dai)
{
	struct aw88258 *aw = snd_soc_component_get_drvdata(dai->component);
	unsigned int rate = params_rate(params), sr, fs, bck, frame;
	int ret = 0;

	switch (rate) {
	case 8000:
		sr = 0;
		break;
	case 16000:
		sr = 3;
		break;
	case 32000:
		sr = 6;
		break;
	case 44100:
		sr = 7;
		break;
	case 48000:
		sr = 8;
		break;
	default:
		return -EINVAL;
	}
	switch (params_width(params)) {
	case 16:
		fs = 0;
		break;
	case 24:
		fs = 2;
		break;
	case 32:
		fs = 3;
		break;
	default:
		return -EINVAL;
	}
	frame = params_physical_width(params) * 2;
	switch (frame) {
	case 32:
		bck = 0;
		break;
	case 48:
		bck = 1;
		break;
	case 64:
		bck = 2;
		break;
	default:
		return -EINVAL;
	}

	mutex_lock(&aw->lock);
	/*
	 * Without the profile the amplifier is never powered up, but the I2S
	 * link keeps working (e.g. for an AFE loopback test).
	 */
	if (!aw->profile_loaded && aw88258_load_profile(aw))
		dev_warn(aw->dev, "no profile: amplifier stays powered down\n");
	aw88258_load_monitor(aw);
	aw->i2sctrl = FIELD_PREP(AW_I2SFS_MASK, fs) | FIELD_PREP(AW_I2SBCK_MASK, bck) |
		      FIELD_PREP(AW_I2SSR_MASK, sr);
	/* vendor: CCO_MUX 0 for 8/16/32 kHz, 1 otherwise */
	aw->pllctrl1 = rate == 8000 || rate == 16000 || rate == 32000 ? 0 : AW_CCO_MUX;
	ret = aw88258_apply_format(aw);
	mutex_unlock(&aw->lock);
	return ret;
}

static int aw88258_mute_stream(struct snd_soc_dai *dai, int mute, int stream)
{
	struct aw88258 *aw = snd_soc_component_get_drvdata(dai->component);
	int ret = 0;

	if (stream != SNDRV_PCM_STREAM_PLAYBACK)
		return 0;

	mutex_lock(&aw->lock);
	aw->stream_on = !mute;
	if (mute) {
		cancel_delayed_work(&aw->fault_work);
		aw88258_stop(aw);
	} else if (aw->spk_switch) {
		/* "Amp Switch" off: the amplifier stays powered down */
		ret = aw88258_start(aw);
		/*
		 * Without profile or clock the amplifier stays powered down;
		 * that is the safe state, so do not fail the whole stream.
		 */
		if (ret) {
			dev_warn_ratelimited(aw->dev, "amplifier stays off: %d\n", ret);
			ret = 0;
		}
	}
	mutex_unlock(&aw->lock);
	return ret;
}

static int aw88258_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	if ((fmt & SND_SOC_DAIFMT_FORMAT_MASK) != SND_SOC_DAIFMT_I2S ||
	    (fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) != SND_SOC_DAIFMT_CBC_CFC)
		return -EINVAL;
	return 0;
}

static const struct snd_soc_dai_ops aw88258_dai_ops = {
	.hw_params = aw88258_hw_params,
	.set_fmt = aw88258_set_fmt,
	.mute_stream = aw88258_mute_stream,
	.no_capture_mute = 1,
};

static struct snd_soc_dai_driver aw88258_dai = {
	.name = "aw88258-aif",
	.playback = {
		.stream_name = "Speaker_Playback",
		.channels_min = 1,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000 | SNDRV_PCM_RATE_32000 |
			 SNDRV_PCM_RATE_44100 | SNDRV_PCM_RATE_48000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE |
			   SNDRV_PCM_FMTBIT_S32_LE,
	},
	.ops = &aw88258_dai_ops,
};

static int aw88258_vol_get(struct snd_kcontrol *kc, struct snd_ctl_elem_value *uc)
{
	struct aw88258 *aw = snd_soc_component_get_drvdata(snd_kcontrol_chip(kc));

	uc->value.integer.value[0] = aw->vol;
	return 0;
}

static int aw88258_vol_put(struct snd_kcontrol *kc, struct snd_ctl_elem_value *uc)
{
	struct aw88258 *aw = snd_soc_component_get_drvdata(snd_kcontrol_chip(kc));
	long v = uc->value.integer.value[0];
	int ret = 0;

	if (v < 0 || v > AW_VOL_STEPS)
		return -EINVAL;
	mutex_lock(&aw->lock);
	if (aw->vol != v) {
		aw->vol = v;
		ret = 1;
		aw88258_update_volume(aw);
	}
	mutex_unlock(&aw->lock);
	return ret;
}

static int aw88258_vol_limit_get(struct snd_kcontrol *kc, struct snd_ctl_elem_value *uc)
{
	struct aw88258 *aw = snd_soc_component_get_drvdata(snd_kcontrol_chip(kc));

	uc->value.integer.value[0] = aw88258_limit(aw);
	return 0;
}

static int aw88258_switch_get(struct snd_kcontrol *kc, struct snd_ctl_elem_value *uc)
{
	struct aw88258 *aw = snd_soc_component_get_drvdata(snd_kcontrol_chip(kc));

	uc->value.integer.value[0] = aw->spk_switch;
	return 0;
}

static int aw88258_switch_put(struct snd_kcontrol *kc, struct snd_ctl_elem_value *uc)
{
	struct aw88258 *aw = snd_soc_component_get_drvdata(snd_kcontrol_chip(kc));
	bool on = !!uc->value.integer.value[0];
	int ret = 0;

	mutex_lock(&aw->lock);
	if (aw->spk_switch != on) {
		aw->spk_switch = on;
		ret = 1;
		if (!on && aw->running) {
			cancel_delayed_work(&aw->fault_work);
			aw88258_stop(aw);
		} else if (on && aw->stream_on && !aw->running && aw88258_start(aw)) {
			dev_err(aw->dev, "amplifier start failed\n");
		}
	}
	mutex_unlock(&aw->lock);
	return ret;
}

static const char * const aw88258_chsel_texts[] = { "Left", "Right", "Mono" };

static int aw88258_chsel_get(struct snd_kcontrol *kc, struct snd_ctl_elem_value *uc)
{
	struct aw88258 *aw = snd_soc_component_get_drvdata(snd_kcontrol_chip(kc));

	uc->value.enumerated.item[0] = aw->chsel - AW_CHSEL_LEFT;
	return 0;
}

static int aw88258_chsel_put(struct snd_kcontrol *kc, struct snd_ctl_elem_value *uc)
{
	struct aw88258 *aw = snd_soc_component_get_drvdata(snd_kcontrol_chip(kc));
	unsigned int item = uc->value.enumerated.item[0];
	int ret = 0;

	if (item >= ARRAY_SIZE(aw88258_chsel_texts))
		return -EINVAL;
	mutex_lock(&aw->lock);
	if (aw->chsel != item + AW_CHSEL_LEFT) {
		aw->chsel = item + AW_CHSEL_LEFT;
		regmap_update_bits(aw->regmap, AW_REG_I2SCTRL, AW_CHSEL_MASK, aw88258_chsel(aw));
		ret = 1;
	}
	mutex_unlock(&aw->lock);
	return ret;
}

static SOC_ENUM_SINGLE_EXT_DECL(aw88258_chsel_enum, aw88258_chsel_texts);

/* 0 = -90 dB (muted), each step +0.5 dB, top = 0 dB */
static const DECLARE_TLV_DB_SCALE(aw88258_vol_tlv, -9000, 50, 1);

static const struct snd_kcontrol_new aw88258_controls[] = {
	SOC_SINGLE_EXT_TLV("Amp Volume", SND_SOC_NOPM, 0, AW_VOL_STEPS, 0,
			   aw88258_vol_get, aw88258_vol_put, aw88258_vol_tlv),
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Amp Volume Limit",
		.access = SNDRV_CTL_ELEM_ACCESS_READ | SNDRV_CTL_ELEM_ACCESS_VOLATILE,
		.info = snd_soc_info_volsw,
		.get = aw88258_vol_limit_get,
		.private_value = SOC_SINGLE_VALUE(SND_SOC_NOPM, 0, 0, AW_VOL_STEPS, 0, 0),
	},
	SOC_SINGLE_BOOL_EXT("Amp Switch", 0, aw88258_switch_get, aw88258_switch_put),
	SOC_ENUM_EXT("Amp Channel", aw88258_chsel_enum, aw88258_chsel_get, aw88258_chsel_put),
};

static const struct snd_soc_dapm_widget aw88258_widgets[] = {
	SND_SOC_DAPM_AIF_IN("AMP_AIF_RX", "Speaker_Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_OUTPUT("SPK"),
};

static const struct snd_soc_dapm_route aw88258_routes[] = {
	{ "SPK", NULL, "AMP_AIF_RX" },
};

static const struct snd_soc_component_driver aw88258_component = {
	.controls = aw88258_controls,
	.num_controls = ARRAY_SIZE(aw88258_controls),
	.dapm_widgets = aw88258_widgets,
	.num_dapm_widgets = ARRAY_SIZE(aw88258_widgets),
	.dapm_routes = aw88258_routes,
	.num_dapm_routes = ARRAY_SIZE(aw88258_routes),
	.endianness = 1,
};

/*
 * Keep the amplifier at or below @limit steps, whatever "Amp Volume" says. The
 * driver of the speaker path knows whether something protects the speaker.
 * Returns 1 when the amplifier confirmed its level, 0 when it is off.
 */
int aw88258_set_volume_limit(struct snd_soc_component *component, unsigned int limit)
{
	struct aw88258 *aw;
	int ret;

	if (component->driver != &aw88258_component)
		return -ENODEV;

	aw = snd_soc_component_get_drvdata(component);
	mutex_lock(&aw->lock);
	aw->vol_limit = min(limit, AW_VOL_STEPS);
	ret = aw88258_update_volume(aw);
	mutex_unlock(&aw->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(aw88258_set_volume_limit);

/* What battery and temperature take away now. The tables are loaded with the first stream. */
int aw88258_get_reduction(struct snd_soc_component *component,
			  struct aw88258_reduction *reduction)
{
	struct aw88258 *aw;

	if (component->driver != &aw88258_component)
		return -ENODEV;

	aw = snd_soc_component_get_drvdata(component);
	mutex_lock(&aw->lock);
	reduction->file = aw->monitor.file;
	reduction->steps = aw->monitor.now.steps;
	reduction->headroom = aw->monitor.now.headroom;
	mutex_unlock(&aw->lock);
	return 0;
}
EXPORT_SYMBOL_GPL(aw88258_get_reduction);

/*
 * The stream comes from a protection of the speaker. Play its left slot,
 * whatever "Amp Channel" says: the protection mixes the channels itself and
 * knows the speaker as the one of the left channel; half of the right one
 * would pass by its limits.
 */
int aw88258_set_protected(struct snd_soc_component *component, bool on)
{
	struct aw88258 *aw;
	int ret = 0;

	if (component->driver != &aw88258_component)
		return -ENODEV;

	aw = snd_soc_component_get_drvdata(component);
	mutex_lock(&aw->lock);
	if (aw->protected != on) {
		aw->protected = on;
		ret = regmap_update_bits(aw->regmap, AW_REG_I2SCTRL, AW_CHSEL_MASK,
					 aw88258_chsel(aw));
		if (!ret)
			ret = aw88258_apply_ipeak(aw);
		if (ret && aw->running)
			aw88258_lose(aw, ret);
	}
	mutex_unlock(&aw->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(aw88258_set_protected);

/* Return the current and the voltage of the speaker over I2S while playing. */
int aw88258_enable_sense(struct snd_soc_component *component, bool on)
{
	struct aw88258 *aw;
	int ret = 0;

	if (component->driver != &aw88258_component)
		return -ENODEV;

	aw = snd_soc_component_get_drvdata(component);
	mutex_lock(&aw->lock);
	aw->sense = on;
	if (aw->running)
		ret = aw88258_apply_sense(aw);
	mutex_unlock(&aw->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(aw88258_enable_sense);

static int aw88258_status_show(struct seq_file *s, void *data)
{
	struct aw88258 *aw = s->private;
	static const struct { u8 reg; const char *name; } regs[] = {
		{ AW_REG_SYSST, "SYSST" }, { AW_REG_SYSCTRL, "SYSCTRL" },
		{ AW_REG_SYSCTRL2, "SYSCTRL2" }, { AW_REG_I2SCTRL, "I2SCTRL" },
		{ AW_REG_I2SCFG1, "I2SCFG1" }, { AW_REG_HAGCCFG4, "HAGCCFG4" },
		{ AW_REG_VTMCTRL3, "VTMCTRL3" }, { AW_REG_PLLCTRL1, "PLLCTRL1" },
	};
	unsigned int i, v;

	mutex_lock(&aw->lock);
	seq_printf(s, "profile %s, running %d, fault %d, lost %d, switch %d, volume step %u (-%u.%u dB), limit %u\n",
		   aw->profile_loaded ? "loaded" : "not loaded", aw->running, aw->fault, aw->lost,
		   aw->spk_switch, aw->vol, (AW_MAX_ATTEN_HALF_DB - aw->vol) / 2,
		   (AW_MAX_ATTEN_HALF_DB - aw->vol) % 2 ? 5 : 0, aw88258_limit(aw));
	seq_printf(s, "status read errors %u, last at %lld ms, now %d, last SYSST 0x%04x\n",
		   aw->bus_errors, ktime_to_ms(aw->bus_error_time), aw->bus_error,
		   aw->last_sysst);
	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		if (regmap_read(aw->regmap, regs[i].reg, &v))
			seq_printf(s, "0x%02x %-9s read error\n", regs[i].reg, regs[i].name);
		else
			seq_printf(s, "0x%02x %-9s 0x%04x\n", regs[i].reg, regs[i].name, v);
	}
	seq_printf(s, "limits for battery and cold: %s, %d mV, %d C, -%u.%u dB, headroom %d mdB\n",
		   aw->monitor.file == AW88258_FILE_VALID ? "loaded" : "none", aw->monitor.mv,
		   aw->monitor.celsius, aw->monitor.now.steps / 2,
		   aw->monitor.now.steps % 2 ? 5 : 0,
		   (int)((s64)aw->monitor.now.headroom * 1000 >> 20));
	if (!regmap_read(aw->regmap, AW_REG_VBAT, &v))
		seq_printf(s, "VBAT %d mV\n", aw88258_millivolt(v));
	if (!regmap_read(aw->regmap, AW_REG_TEMP, &v))
		seq_printf(s, "TEMP %d C\n", aw88258_celsius(v));
	mutex_unlock(&aw->lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(aw88258_status);

static int aw88258_probe(struct i2c_client *i2c)
{
	struct device *dev = &i2c->dev;
	struct aw88258 *aw;
	unsigned int id = 0;
	int ret, i;

	aw = devm_kzalloc(dev, sizeof(*aw), GFP_KERNEL);
	if (!aw)
		return -ENOMEM;
	aw->dev = dev;
	aw->chsel = AW_CHSEL_MONO;
	aw->vol_limit = AW_VOL_STEPS;
	mutex_init(&aw->lock);
	INIT_DELAYED_WORK(&aw->fault_work, aw88258_fault_work);
	i2c_set_clientdata(i2c, aw);

	aw->fw_name = "aw882xx_spk_reg.bin";
	device_property_read_string(dev, "firmware-name", &aw->fw_name);

	aw->regmap = devm_regmap_init_i2c(i2c, &aw88258_regmap);
	if (IS_ERR(aw->regmap))
		return dev_err_probe(dev, PTR_ERR(aw->regmap), "regmap\n");

	aw->reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(aw->reset))
		return dev_err_probe(dev, PTR_ERR(aw->reset), "reset gpio\n");
	if (aw->reset)
		aw88258_reset(aw);

	for (i = 0; i < 5; i++) {
		ret = regmap_read(aw->regmap, AW_REG_ID, &id);
		if (!ret && id == AW_CHIP_ID)
			break;
		usleep_range(5000, 6000);
	}
	if (ret || id != AW_CHIP_ID) {
		ret = ret ?: -ENODEV;
		dev_err(dev, "chip ID 0x%04x (expected 0x%04x): %d\n", id, AW_CHIP_ID, ret);
		goto err_reset;
	}

	/* after reset the chip is powered down and muted; make sure of it */
	aw88258_power_down(aw);

	ret = devm_snd_soc_register_component(dev, &aw88258_component, &aw88258_dai, 1);
	if (ret)
		goto err_reset;

	aw->debugfs = debugfs_create_file(dev_name(dev), 0444, NULL, aw, &aw88258_status_fops);
	dev_info(dev, "AW88258 (ID 0x%04x), muted\n", id);
	return 0;

err_reset:
	if (aw->reset)
		gpiod_set_value_cansleep(aw->reset, 1);
	return ret;
}

static void aw88258_remove(struct i2c_client *i2c)
{
	struct aw88258 *aw = i2c_get_clientdata(i2c);

	debugfs_remove(aw->debugfs);
	cancel_delayed_work_sync(&aw->fault_work);
	mutex_lock(&aw->lock);
	aw88258_stop(aw);
	mutex_unlock(&aw->lock);
	if (aw->reset)
		gpiod_set_value_cansleep(aw->reset, 1);
}

static int aw88258_suspend(struct device *dev)
{
	struct aw88258 *aw = dev_get_drvdata(dev);

	mutex_lock(&aw->lock);
	aw->suspended = true;
	mutex_unlock(&aw->lock);
	/* The amplifier may keep playing, but the I2C controller goes to sleep. */
	cancel_delayed_work_sync(&aw->fault_work);
	return 0;
}

static int aw88258_resume(struct device *dev)
{
	struct aw88258 *aw = dev_get_drvdata(dev);

	mutex_lock(&aw->lock);
	aw->suspended = false;
	/* A fault during the sleep shows in the status now. */
	aw88258_poll(aw, 0);
	mutex_unlock(&aw->lock);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(aw88258_pm_ops, aw88258_suspend, aw88258_resume);

static const struct of_device_id aw88258_of_match[] = {
	{ .compatible = "awinic,aw88258" },
	{ }
};
MODULE_DEVICE_TABLE(of, aw88258_of_match);

static const struct i2c_device_id aw88258_i2c_id[] = {
	{ "aw88258" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, aw88258_i2c_id);

static struct i2c_driver aw88258_driver = {
	.driver = {
		.name = "aw88258",
		.of_match_table = aw88258_of_match,
		.pm = pm_sleep_ptr(&aw88258_pm_ops),
	},
	.probe = aw88258_probe,
	.remove = aw88258_remove,
	.id_table = aw88258_i2c_id,
};
module_i2c_driver(aw88258_driver);

MODULE_DESCRIPTION("Awinic AW88258 (ID 0x1852) amplifier without DSP");
MODULE_LICENSE("GPL");
