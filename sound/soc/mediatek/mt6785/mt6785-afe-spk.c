// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6785 speaker path through the HiFi3 firmware
 *
 * With "Speaker DSP Mode" the signal of the DL1 front end reaches the I2S3
 * back end either through the firmware or directly:
 *
 *   DSP:	DL1 -> VUL4 -> firmware -> DL4 -> I2S3
 *   direct:	DL1 -> I2S3
 *
 * AWB2 records the current and the voltage of the amplifier from I2S0 for the
 * speaker protection in the firmware. VUL4, AWB2 and DL4 have no PCM here;
 * the firmware switches them itself.
 *
 * Both ways look the same to ASoC, which only sees a route from DL1 to I2S3.
 * This file sets the interconnection behind that route. When the firmware
 * fails, the sound moves to the direct way while the stream goes on. The driver
 * tries the firmware again with the next start of the speaker or after a while.
 *
 * In a call the modem joins DL1, both ways. The modem gets what the firmware
 * plays as the reference for its echo canceller; on the direct way there is no
 * reference. User space tells the modem about that and follows the control
 * "Speaker DSP State".
 *
 * All steps of a session run in one work item. The DAPM event and the control
 * only record what is wanted and wait for the work, so the work must take
 * neither the DAPM mutex nor the control semaphore.
 */
#include <linux/bits.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/ktime.h>
#include <linux/math.h>
#include <linux/mutex.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/workqueue.h>
#include <sound/control.h>
#include <sound/pcm.h>
#include <sound/soc.h>

#include "../../codecs/aw88258.h"
#include "../common/mtk-afe-fe-dai.h"
#include "../common/mtk-afe-platform-driver.h"
#include "mt6785-afe-common.h"
#include "mt6785-dsp-link.h"
#include "mt6785-interconnection.h"
#include "mt6785-spk-guard.h"

#define SPK_IN_MEMIF		MT6785_MEMIF_VUL4
#define SPK_OUT_MEMIF		MT6785_MEMIF_DL4
#define SPK_SENSE_MEMIF		MT6785_MEMIF_AWB2

#define SPK_RATE		48000
#define SPK_CHANNELS		2
#define SPK_FRAME		(SPK_CHANNELS * sizeof(s32))
/* The firmware processes blocks of 512 frames and starts to play with two of them. */
#define SPK_PERIOD		256
#define SPK_PERIODS		4
#define SPK_FRAMES		(SPK_PERIOD * SPK_PERIODS)
#define SPK_START_FRAMES	1024

static_assert(SPK_FRAMES * SPK_FRAME <= MT6785_DSP_RING_BYTES);

/*
 * Settings of the processing library, all zero without one. The firmware
 * takes a block of 0x2d8 bytes or less for a broken one and stops.
 */
#define SPK_PROCESS_BYTES	0x2e0

/*
 * What the library adds to SPK_START_FRAMES from VUL4 to DL4, in frames,
 * measured by the position of known noise in both rings. The first part is its
 * look-ahead, the second the time it takes for a block, by which the firmware
 * starts DL4 later. Both are properties of the tuning.
 */
#define SPK_DELAY_MUSIC		(1441 + 400)
#define SPK_DELAY_VOICE		(486 + 228)

#define SPK_CHECK_MS		500
/*
 * After an error the firmware restarts its interfaces itself. Until DL4 plays
 * again it stands still for 30 ms.
 */
#define SPK_STILL_MS		100
/* The place of VUL4 in its ring is this exact against the clock, a restart moves it. */
#define SPK_PHASE_FRAMES	24
/* So many checks in a row with a restart: the firmware does not get going. */
#define SPK_RESTARTS_MAX	3
#define SPK_FIRST_CHECK_MS	100
/* After this many failed starts in a row the firmware gets a break. */
#define SPK_FAILURES_MAX	3
#define SPK_RETRY_SECS		60
/* A stream that lost the firmware gets it back after this time. */
#define SPK_RETURN_SECS		10

#define SPK_EVENTS		256

enum spk_mode {
	SPK_MODE_OFF,
	SPK_MODE_MEDIA,
	SPK_MODE_CALL,
};

enum spk_state {
	SPK_IDLE,
	SPK_DIRECT,
	SPK_UNPROTECTED,
	SPK_PROTECTED,
};

/*
 * Highest amplifier level per mode while nothing protects the speaker. A
 * voice may be as loud as it can, music only up to -12 dB.
 */
static const unsigned int spk_limits[] = {
	[SPK_MODE_OFF] = AW88258_VOLUME_MAX,	/* left to user space */
	[SPK_MODE_MEDIA] = 156,
	[SPK_MODE_CALL] = AW88258_VOLUME_MAX,
};

/*
 * Whether music may go above its limit. It needs a protection that measured
 * long enough to know the temperature. The next session may start with the
 * approval of the last one, or every short sound out of the silence would be
 * quiet: limiting the excursion needs no measurement, and one that fails is
 * found after three seconds of sound.
 */
enum spk_approval {
	SPK_APPROVAL_NONE,
	SPK_APPROVAL_CARRIED,
	SPK_APPROVAL_MEASURED,
};

/* So many checks in a row have to find a settled resistance. */
#define SPK_SETTLED_CHECKS	4
/* One step of 0.5 dB each up to the full level */
#define SPK_RAMP_MS		100
/* So many sessions in a row may carry an approval without any measurement. */
#define SPK_CARRY_MAX		10
/*
 * The level is not raised for a hot coil. A new session takes the coil for
 * cold until it has measured: after a hot one it does not start loud before
 * the coil had time to cool down.
 */
#define SPK_HOT_DEGREES		70
#define SPK_COOL_SECS		30

static const char * const spk_mode_texts[] = { "Off", "Media", "Call" };
static const char * const spk_state_texts[] = { "Idle", "Direct", "Unprotected", "Protected" };
static const char * const spk_approval_texts[] = { "none", "carried", "measured" };

static const char spk_to_dsp[] = "to DSP";
static const char spk_from_dsp[] = "from DSP";

/* Kinds of the interfaces in the messages of the firmware */
enum {
	SPK_DIR_OUT = 1,
	SPK_DIR_IN = 2,
	SPK_DIR_SENSE = 4,
};

struct spk_event {
	u64 time;		/* boot time, ns */
	const char *name;
	const char *detail;
	bool hex;
	u32 value[3];
};

struct mt6785_afe_spk {
	struct mtk_base_afe *afe;
	struct mt6785_dsp_link link;
	struct workqueue_struct *wq;
	struct work_struct work;
	struct delayed_work check_work;

	spinlock_t lock;		/* wanted state, against interrupt context */
	bool active;			/* DAPM powers the route */
	enum spk_mode mode;		/* "Speaker DSP Mode" */
	bool capture_open;		/* a PCM uses VUL4 */
	bool asleep;			/* system sleep, no session */

	/* only changed by the work */
	struct mutex route_lock;	/* state and interconnection, against DAPM */
	enum spk_state state;
	enum spk_mode run_mode;
	bool session;			/* the core is requested */
	bool checked;			/* the session was seen playing */
	u32 phase;			/* where VUL4 was, against the clock, in frames */
	unsigned int restarts_row;	/* checks in a row that found a restart */
	bool sense;			/* the session has the speaker protection */
	u8 scene;
	const char *reason;		/* why the direct way is used */
	unsigned int failures;
	time64_t failure_time;
	u32 sessions;
	u32 fallbacks;
	u32 crashes;
	u32 withdrawn;			/* protection lost without a change of the way */
	u32 restarts;			/* of the interfaces by the firmware */
	struct mt6785_spk_guard guard;

	enum spk_approval approval;	/* of this session */
	bool carry;			/* the last sessions were approved */
	u32 carry_boots;		/* core start of that */
	unsigned int unmeasured;	/* sessions in a row with a sound, but no measurement */
	time64_t cool_time;		/* boot time when the coil is cool again */
	struct delayed_work ramp_work;
	unsigned int ramp_from;
	struct aw88258_reduction reduction;

	struct snd_soc_component *amp;
	struct mutex limit_lock;	/* limit, control against work */
	unsigned int limit;
	struct snd_card *card;
	struct snd_kcontrol *state_kctl;

	struct dentry *debugfs;
	bool verbose;
	spinlock_t event_lock;		/* the event ring */
	u32 event_count;
	struct spk_event events[SPK_EVENTS];
};

static struct mt6785_afe_spk *spk_of(struct mtk_base_afe *afe)
{
	struct mt6785_afe_private *afe_priv = afe->platform_priv;

	return afe_priv->spk;
}

static struct mt6785_afe_spk *spk_of_kcontrol(struct snd_kcontrol *kcontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);

	return spk_of(snd_soc_component_get_drvdata(component));
}

/* @name and @detail must be string constants. */
static void spk_event_detail(struct mt6785_afe_spk *spk, const char *name, const char *detail,
			     u32 a, u32 b, u32 c)
{
	struct spk_event *event;

	guard(spinlock_irqsave)(&spk->event_lock);
	event = &spk->events[spk->event_count++ % SPK_EVENTS];
	event->time = ktime_get_boottime_ns();
	event->name = name;
	event->detail = detail;
	event->hex = name == spk_to_dsp || name == spk_from_dsp;
	event->value[0] = a;
	event->value[1] = b;
	event->value[2] = c;
}

static void spk_event(struct mt6785_afe_spk *spk, const char *name, u32 a, u32 b, u32 c)
{
	spk_event_detail(spk, name, "", a, b, c);
}

/*
 * The firmware switches its memory interfaces and interrupts in the same
 * registers as the host. Without a running core this only disables interrupts.
 * Returns what the unlock needs: the first session finds the core.
 */
static struct mt6785_adsp *spk_lock_registers(struct mt6785_afe_spk *spk, unsigned long *flags)
{
	struct mt6785_adsp *adsp = READ_ONCE(spk->link.adsp);

	if (adsp)
		mt6785_adsp_lock_registers(adsp, flags);
	return adsp;
}

static void spk_unlock_registers(struct mt6785_adsp *adsp, unsigned long flags)
{
	if (adsp)
		mt6785_adsp_unlock_registers(adsp, flags);
}

/* Interconnection */

static void spk_connect(struct mt6785_afe_spk *spk, enum spk_state state, enum spk_mode mode)
{
	struct regmap *regmap = spk->afe->regmap;
	unsigned int modem = mode == SPK_MODE_CALL ? BIT(I_PCM_2_CAP_CH1) : 0;
	unsigned int left = BIT(I_DL1_CH1) | modem, right = BIT(I_DL1_CH2) | modem;
	unsigned int all_left = BIT(I_DL1_CH1) | BIT(I_PCM_2_CAP_CH1);
	unsigned int all_right = BIT(I_DL1_CH2) | BIT(I_PCM_2_CAP_CH1);
	bool dsp = state == SPK_UNPROTECTED || state == SPK_PROTECTED;
	bool direct = state == SPK_DIRECT;
	bool reference = dsp && mode == SPK_MODE_CALL;
	bool sense = dsp && spk->sense;

	/* the firmware reads VUL4 ... */
	regmap_update_bits(regmap, AFE_CONN46, all_left, dsp ? left : 0);
	regmap_update_bits(regmap, AFE_CONN47, all_right, dsp ? right : 0);
	/* ... and the current (left) and voltage (right) of the speaker from AWB2 */
	regmap_update_bits(regmap, AFE_CONN38, BIT(I_I2S0_CH1), sense ? BIT(I_I2S0_CH1) : 0);
	regmap_update_bits(regmap, AFE_CONN39, BIT(I_I2S0_CH2), sense ? BIT(I_I2S0_CH2) : 0);
	/* The modem cancels the echo of what the firmware plays. */
	regmap_update_bits(regmap, AFE_CONN24_1, BIT(I_DL4_CH1), reference ? BIT(I_DL4_CH1) : 0);
	regmap_update_bits(regmap, AFE_CONN25_1, BIT(I_DL4_CH2), reference ? BIT(I_DL4_CH2) : 0);
	/* ... and writes DL4; never both ways at a time */
	if (!dsp) {
		regmap_update_bits(regmap, AFE_CONN0_1, BIT(I_DL4_CH1), 0);
		regmap_update_bits(regmap, AFE_CONN1_1, BIT(I_DL4_CH2), 0);
	}
	regmap_update_bits(regmap, AFE_CONN0, all_left, direct ? left : 0);
	regmap_update_bits(regmap, AFE_CONN1, all_right, direct ? right : 0);
	if (dsp) {
		regmap_update_bits(regmap, AFE_CONN0_1, BIT(I_DL4_CH1), BIT(I_DL4_CH1));
		regmap_update_bits(regmap, AFE_CONN1_1, BIT(I_DL4_CH2), BIT(I_DL4_CH2));
	}
}

static void spk_set_state(struct mt6785_afe_spk *spk, enum spk_state state, enum spk_mode mode)
{
	struct snd_kcontrol *kctl;

	scoped_guard(mutex, &spk->route_lock) {
		spk_connect(spk, state, mode);
		if (state == spk->state)
			return;
		WRITE_ONCE(spk->state, state);
	}
	spk_event(spk, spk_state_texts[state], mode, 0, 0);
	/* The control was looked up before: this may run while a control is written. */
	kctl = READ_ONCE(spk->state_kctl);
	if (kctl)
		snd_ctl_notify(spk->card, SNDRV_CTL_EVENT_MASK_VALUE, &kctl->id);
}

/*
 * The switches of the interconnection are "autodisable" controls: whenever a
 * source like DL1 is powered up, DAPM writes the value of each of its
 * switches, off for all that belong to this path.
 */
static void spk_reconnect(struct mt6785_afe_spk *spk)
{
	guard(mutex)(&spk->route_lock);
	if (spk->state != SPK_IDLE)
		spk_connect(spk, spk->state, spk->run_mode);
}

/* Memory interfaces */

static const struct mtk_base_irq_data *spk_irq(struct mt6785_afe_spk *spk, int id)
{
	return spk->afe->irqs[spk->afe->memif[id].irq_usage].irq_data;
}

/* Set up everything of the interface but its enable bits; those belong to the firmware. */
static int spk_setup_memif(struct mt6785_afe_spk *spk, int id, unsigned int ring, u32 direction,
			   struct mt6785_dsp_pcm *pcm)
{
	struct mtk_base_afe *afe = spk->afe;
	const struct mtk_base_memif_data *data = afe->memif[id].data;
	const struct mtk_base_irq_data *irq = spk_irq(spk, id);
	unsigned int fs = mt6785_general_rate_transform(afe->dev, SPK_RATE);
	size_t bytes = SPK_FRAMES * SPK_FRAME;
	dma_addr_t addr;
	void *area = mt6785_dsp_link_ring(&spk->link, ring, &addr);
	int ret;

	/* The pattern shows in the core's debugfs file "memory" what was never written. */
	memset(area, READ_ONCE(spk->verbose) && direction == SPK_DIR_IN ? 0x11 : 0, bytes);
	ret = mtk_memif_set_addr(afe, id, area, addr, bytes);
	if (!ret)
		ret = mtk_memif_set_channel(afe, id, SPK_CHANNELS);
	if (!ret)
		ret = mtk_memif_set_format(afe, id, SNDRV_PCM_FORMAT_S24_LE);
	if (!ret)
		ret = regmap_update_bits(afe->regmap, data->fs_reg,
					 data->fs_maskbit << data->fs_shift, fs << data->fs_shift);
	if (!ret)
		ret = regmap_update_bits(afe->regmap, irq->irq_cnt_reg,
					 irq->irq_cnt_maskbit << irq->irq_cnt_shift,
					 SPK_PERIOD << irq->irq_cnt_shift);
	if (!ret)
		ret = regmap_update_bits(afe->regmap, irq->irq_fs_reg,
					 irq->irq_fs_maskbit << irq->irq_fs_shift,
					 fs << irq->irq_fs_shift);
	if (ret)
		return ret;

	*pcm = (struct mt6785_dsp_pcm) {
		.base = addr,
		.end = addr + bytes - 1,
		.read = addr,
		.write = addr,
		.size = bytes,
		.format = (__force u32)SNDRV_PCM_FORMAT_S24_LE,
		.rate = SPK_RATE,
		.channels = SPK_CHANNELS,
		.direction = direction,
		.start_threshold = SPK_START_FRAMES,
		.stop_threshold = ~0U,
		.period_size = SPK_PERIOD,
		.period_count = SPK_PERIODS,
		.is_memif = 1,
		.memif = id,
		.irq = irq->id,
		.in_dram = 1,
	};
	return 0;
}

/* Take the interfaces and their interrupts back, whatever the firmware left behind. */
static void spk_release_memifs(struct mt6785_afe_spk *spk)
{
	static const int ids[] = { SPK_OUT_MEMIF, SPK_IN_MEMIF, SPK_SENSE_MEMIF };
	struct regmap *regmap = spk->afe->regmap;
	unsigned int memifs = 0, irqs = 0, i;
	struct mt6785_adsp *adsp;
	unsigned long flags;

	for (i = 0; i < ARRAY_SIZE(ids); i++) {
		memifs |= BIT(spk->afe->memif[ids[i]].data->enable_shift);
		irqs |= BIT(spk_irq(spk, ids[i])->irq_en_shift);
	}

	adsp = spk_lock_registers(spk, &flags);
	regmap_update_bits(regmap, AFE_DAC_CON0, memifs, 0);
	regmap_update_bits(regmap, AFE_IRQ_MCU_CON0, irqs, 0);
	regmap_update_bits(regmap, AFE_IRQ_MCU_DSP_EN, irqs, 0);
	regmap_update_bits(regmap, AFE_IRQ_MCU_EN, irqs, irqs);
	regmap_write(regmap, AFE_IRQ_MCU_CLR, irqs);
	spk_unlock_registers(adsp, flags);
}

/* Position in the ring in frames, SPK_FRAMES when it is outside */
static u32 spk_position(struct mt6785_afe_spk *spk, int id)
{
	const struct mtk_base_memif_data *data = spk->afe->memif[id].data;
	unsigned int base, cur;

	if (regmap_read(spk->afe->regmap, data->reg_ofs_base, &base) ||
	    regmap_read(spk->afe->regmap, data->reg_ofs_cur, &cur) || cur < base)
		return SPK_FRAMES;
	return min_t(u32, (cur - base) / SPK_FRAME, SPK_FRAMES);
}

/* Level of the amplifier */

/* The event tells whether the amplifier confirmed the limit (1) or was off (0). */
static void spk_set_limit(struct mt6785_afe_spk *spk, unsigned int limit, const char *reason)
{
	unsigned int old;
	int ret = -ENODEV;

	guard(mutex)(&spk->limit_lock);
	old = spk->limit;
	if (old == limit)
		return;
	spk->limit = limit;
	if (spk->amp)
		ret = aw88258_set_volume_limit(spk->amp, limit);
	spk_event_detail(spk, "limit", reason, old, limit, ret);
}

/* Back to the limit without protection; the sound is not changed otherwise yet. */
static void spk_drop_approval(struct mt6785_afe_spk *spk, const char *reason)
{
	cancel_delayed_work(&spk->ramp_work);
	spk->approval = SPK_APPROVAL_NONE;
	if (spk->run_mode == SPK_MODE_MEDIA && spk->limit > spk_limits[SPK_MODE_MEDIA])
		spk_set_limit(spk, spk_limits[SPK_MODE_MEDIA], reason);
}

/* The protection failed: the next session has to prove it from the start. */
static void spk_revoke(struct mt6785_afe_spk *spk, const char *reason)
{
	spk->carry = false;
	spk->guard.settled = 0;
	spk_drop_approval(spk, reason);
}

/* Raise the limit slowly while the sound plays. */
static void spk_ramp_work(struct work_struct *work)
{
	struct mt6785_afe_spk *spk = container_of(work, struct mt6785_afe_spk, ramp_work.work);
	int ret = -ENODEV;

	if (spk->approval == SPK_APPROVAL_NONE)
		return;

	scoped_guard(mutex, &spk->limit_lock) {
		if (spk->limit >= AW88258_VOLUME_MAX)
			return;
		spk->limit++;
		if (spk->amp)
			ret = aw88258_set_volume_limit(spk->amp, spk->limit);
		if (ret >= 0 && spk->limit < AW88258_VOLUME_MAX) {
			mod_delayed_work(spk->wq, &spk->ramp_work, msecs_to_jiffies(SPK_RAMP_MS));
			return;
		}
		spk_event_detail(spk, "limit", "raised", spk->ramp_from, spk->limit, ret);
	}
	if (ret < 0)
		spk_revoke(spk, "amplifier lost");
}

/* Battery and cold: the amplifier lowers its level itself, the library gets the rest. */
static int spk_update_reduction(struct mt6785_afe_spk *spk)
{
	struct aw88258_reduction reduction = { };

	if (!spk->amp || aw88258_get_reduction(spk->amp, &reduction))
		return 0;
	if (reduction.steps != spk->reduction.steps ||
	    reduction.headroom != spk->reduction.headroom)
		spk_event(spk, "reduction", spk->reduction.steps * 50, reduction.steps * 50,
			  (s64)reduction.headroom * 100 >> 20);
	spk->reduction = reduction;
	if (!spk->session || !spk->guard.active || reduction.file != AW88258_FILE_VALID)
		return 0;
	return mt6785_spk_guard_set_headroom(&spk->guard, spk->scene, reduction.headroom);
}

/* The protection is set up, but it has not measured yet. */
static void spk_carry_approval(struct mt6785_afe_spk *spk)
{
	if (spk->run_mode != SPK_MODE_MEDIA || !spk->carry ||
	    spk->carry_boots != spk->link.boots || spk->unmeasured >= SPK_CARRY_MAX ||
	    ktime_get_boottime_seconds() < spk->cool_time)
		return;
	spk->approval = SPK_APPROVAL_CARRIED;
	spk_event_detail(spk, "approved", "carried", spk->unmeasured, 0, 0);
	spk_set_limit(spk, AW88258_VOLUME_MAX, "carried");
}

static void spk_approve(struct mt6785_afe_spk *spk)
{
	bool carried = spk->approval == SPK_APPROVAL_CARRIED;

	spk->approval = SPK_APPROVAL_MEASURED;
	spk->carry = true;
	spk->carry_boots = spk->link.boots;
	spk_event_detail(spk, "approved", "measured", spk->guard.permille,
			 spk->guard.temperature, 0);
	if (carried)
		return;
	spk->ramp_from = spk->limit;
	mod_delayed_work(spk->wq, &spk->ramp_work, 0);
}

/* The slow value of a short session is still on the way, the fast one is there. */
static bool spk_hot(struct mt6785_afe_spk *spk)
{
	return max(spk->guard.temperature, spk->guard.temperature_fast) >= SPK_HOT_DEGREES;
}

/* The session ends well: remember what the next one has to know. */
static void spk_end_approval(struct mt6785_afe_spk *spk)
{
	if (spk->guard.active && spk_hot(spk))
		spk->cool_time = ktime_get_boottime_seconds() + SPK_COOL_SECS;
	if (spk->approval != SPK_APPROVAL_NONE) {
		if (spk->guard.measured)
			spk->unmeasured = 0;
		else if (spk->guard.heard)
			spk->unmeasured++;
	}
	spk_drop_approval(spk, "end");
}

/* Session with the firmware */

static int spk_request(struct mt6785_afe_spk *spk, u16 id, u32 param1)
{
	return mt6785_dsp_command(&spk->link, spk->scene, id, MT6785_DSP_ACK_REQUEST, param1, 0);
}

/* Describe an interface to the task and let the firmware take its interrupt. */
static int spk_give_memif(struct mt6785_afe_spk *spk, int id, unsigned int ring, u32 direction,
			  struct mt6785_dsp_pcm *pcm)
{
	int ret;

	ret = spk_setup_memif(spk, id, ring, direction, pcm);
	if (!ret)
		ret = mt6785_dsp_send_pcm(&spk->link, spk->scene, MT6785_DSP_MEMIF_HW_PARAMS, pcm);
	if (!ret)
		ret = mt6785_dsp_send_pcm(&spk->link, spk->scene, MT6785_DSP_MEMIF_PREPARE, pcm);
	return ret;
}

static int spk_session_start(struct mt6785_afe_spk *spk)
{
	static const u8 no_process[SPK_PROCESS_BYTES];
	struct mt6785_dsp_link *link = &spk->link;
	struct mt6785_dsp_pcm out, in, sense;
	bool playing = spk->state != SPK_IDLE;
	int ret;

	spk->guard.active = false;
	spk->guard.reason = "no tuning";
	spk->sense = mt6785_spk_guard_load(&spk->guard);

	ret = mt6785_dsp_link_start(link);
	if (ret) {
		spk->reason = "core not available";
		return ret;
	}
	spk->session = true;
	spk->checked = false;
	spk->restarts_row = 0;
	spk_event(spk, "core", link->boots, 0, 0);

	spk->reason = "open failed";
	ret = spk_request(spk, MT6785_DSP_OPEN, 0);
	if (ret)
		return ret;

	spk->reason = "library setup failed";
	if (spk->sense) {
		ret = mt6785_spk_guard_setup(&spk->guard, spk->scene);
		if (ret && mt6785_dsp_link_lost(link))
			mt6785_spk_guard_reject(&spk->guard);
	} else {
		ret = mt6785_dsp_send_data(link, spk->scene, MT6785_DSP_PROCESS_INIT, no_process,
					   sizeof(no_process));
	}
	if (ret)
		return ret;

	spk->reason = "interface setup failed";
	/* A smaller prefetch runs dry while the memory leaves its low power states. */
	ret = regmap_update_bits(spk->afe->regmap, AFE_DL4_CON0,
				 DL4_MINLEN_MASK_SFT | DL4_PBUF_SIZE_MASK_SFT,
				 MT6785_MEMIF_PBUF_SIZE_256_BYTES << DL4_MINLEN_SFT |
				 MT6785_MEMIF_PBUF_SIZE_256_BYTES << DL4_PBUF_SIZE_SFT);
	if (!ret)
		ret = spk_give_memif(spk, SPK_OUT_MEMIF, 0, SPK_DIR_OUT, &out);
	if (!ret && spk->sense)
		ret = spk_give_memif(spk, SPK_SENSE_MEMIF, 2, SPK_DIR_SENSE, &sense);
	if (!ret)
		ret = spk_give_memif(spk, SPK_IN_MEMIF, 1, SPK_DIR_IN, &in);
	/* The firmware only keeps this one for its log. */
	if (!ret)
		ret = mt6785_dsp_send_pcm(link, spk->scene, MT6785_DSP_HW_PARAMS, &in);
	if (!ret)
		ret = mt6785_dsp_send_pcm(link, spk->scene, MT6785_DSP_PREPARE, &in);
	if (ret)
		return ret;

	/* Without an answer of the library the sound goes on unprotected. */
	if (spk->sense) {
		spk->reason = "library setup failed";
		ret = mt6785_spk_guard_begin(&spk->guard, spk->scene);
		spk_event_detail(spk, "protection", spk->guard.reason, -ret, 0, 0);
		if (!ret)
			ret = spk_update_reduction(spk);
		if (mt6785_dsp_link_lost(link))
			return -EIO;
		if (ret || spk->guard.calibration_state != MT6785_SPK_FILE_VALID)
			spk_revoke(spk, spk->guard.reason);
		else if (!playing)
			spk_carry_approval(spk);
	}
	/* The library mixes the channels and protects the left one. */
	if (spk->amp)
		aw88258_set_protected(spk->amp, spk->guard.active);

	spk->reason = "start failed";
	spk_set_state(spk, SPK_UNPROTECTED, spk->run_mode);
	ret = mt6785_dsp_command(link, spk->scene, MT6785_DSP_START, MT6785_DSP_ACK_DIRECT, 1, 0);
	if (ret)
		return ret;

	spk->reason = spk->guard.reason;
	spk->sessions++;
	mod_delayed_work(spk->wq, &spk->check_work, msecs_to_jiffies(SPK_FIRST_CHECK_MS));
	return 0;
}

/* Errors are found at the end: a lost core takes no message any more. */
static void spk_session_stop(struct mt6785_afe_spk *spk)
{
	struct mt6785_dsp_link *link = &spk->link;

	if (!spk->session)
		return;

	cancel_delayed_work(&spk->check_work);
	mt6785_dsp_command(link, spk->scene, MT6785_DSP_STOP, MT6785_DSP_ACK_DIRECT, 1, 0);
	spk_request(spk, MT6785_DSP_MEMIF_HW_FREE, SPK_DIR_OUT);
	if (spk->sense)
		spk_request(spk, MT6785_DSP_MEMIF_HW_FREE, SPK_DIR_SENSE);
	spk_request(spk, MT6785_DSP_MEMIF_HW_FREE, SPK_DIR_IN);
	spk_request(spk, MT6785_DSP_HW_FREE, 1);
	spk_request(spk, MT6785_DSP_PROCESS_DEINIT, 0);
	spk_request(spk, MT6785_DSP_CLOSE, 0);
	mt6785_dsp_link_stop(link);
	spk_release_memifs(spk);
	spk->session = false;
	spk->guard.active = false;
	spk->guard.signal = false;
	spk_event(spk, "closed", mt6785_dsp_link_lost(link), 0, 0);
}

/* Go to the direct way, lower first; the sound goes on before the session is cleaned up. */
static void spk_fall_back(struct mt6785_afe_spk *spk, const char *reason)
{
	spk->reason = reason;
	spk->fallbacks++;
	spk->failures++;
	spk->failure_time = ktime_get_boottime_seconds();
	spk_revoke(spk, reason);
	spk_set_state(spk, SPK_DIRECT, spk->run_mode);
	if (spk->amp)
		aw88258_set_protected(spk->amp, false);
	spk_event(spk, reason, spk->failures, 0, 0);
	dev_warn_ratelimited(spk->afe->dev, "speaker: %s, playing without DSP\n", reason);
	spk_session_stop(spk);
	mod_delayed_work(spk->wq, &spk->check_work,
			 secs_to_jiffies(spk->failures < SPK_FAILURES_MAX ? SPK_RETURN_SECS :
									    SPK_RETRY_SECS));
}

/* A reason not to try the firmware now, NULL if there is none */
static const char *spk_refusal(struct mt6785_afe_spk *spk)
{
	if (READ_ONCE(spk->capture_open))
		return "VUL4 in use";
	if (spk->failures >= SPK_FAILURES_MAX &&
	    ktime_get_boottime_seconds() < spk->failure_time + SPK_RETRY_SECS)
		return "too many failures";
	return NULL;
}

/* The direct way stays in use until the firmware is ready to play. */
static void spk_try_session(struct mt6785_afe_spk *spk)
{
	const char *refusal = spk_refusal(spk);
	int ret;

	if (refusal) {
		spk->reason = refusal;
		spk_set_state(spk, SPK_DIRECT, spk->run_mode);
		mod_delayed_work(spk->wq, &spk->check_work, secs_to_jiffies(SPK_RETURN_SECS));
		return;
	}

	ret = spk_session_start(spk);
	if (!ret)
		return;

	spk_event(spk, "error", -ret, 0, 0);
	if (ret == -EOPNOTSUPP || ret == -ENODEV) {
		/* There is no such firmware on this system: not a failure. */
		spk_set_state(spk, SPK_DIRECT, spk->run_mode);
		return;
	}
	spk_fall_back(spk, spk->reason);
}

static void spk_start(struct mt6785_afe_spk *spk, enum spk_mode mode)
{
	int ret;

	/* The firmware uses the interfaces without telling the host. */
	ret = pm_runtime_resume_and_get(spk->afe->dev);
	if (ret) {
		dev_err_ratelimited(spk->afe->dev, "speaker: no power: %d\n", ret);
		return;
	}

	spk->run_mode = mode;
	spk->scene = mode == SPK_MODE_CALL ? MT6785_DSP_CALL_FINAL : MT6785_DSP_PLAYBACK;
	spk_try_session(spk);
}

static void spk_stop(struct mt6785_afe_spk *spk)
{
	/* A stream that ended well ends the row of failures. */
	if (spk->session && spk->checked && !mt6785_dsp_link_lost(&spk->link))
		spk->failures = 0;
	cancel_delayed_work(&spk->check_work);
	spk_end_approval(spk);
	spk_session_stop(spk);
	spk_set_state(spk, SPK_IDLE, spk->run_mode);
	if (spk->amp)
		aw88258_set_protected(spk->amp, false);
	spk->run_mode = SPK_MODE_OFF;
	pm_runtime_put(spk->afe->dev);
}

static void spk_work(struct work_struct *work)
{
	struct mt6785_afe_spk *spk = container_of(work, struct mt6785_afe_spk, work);
	enum spk_mode want;

	scoped_guard(spinlock_irqsave, &spk->lock)
		want = spk->active && !spk->asleep ? spk->mode : SPK_MODE_OFF;

	if (spk->state != SPK_IDLE && want != spk->run_mode)
		spk_stop(spk);
	if (spk->state == SPK_IDLE && want != SPK_MODE_OFF)
		spk_start(spk, want);
	else if (spk->session && mt6785_dsp_link_lost(&spk->link))
		spk_fall_back(spk, "core lost");
	else
		spk_reconnect(spk);
}

/*
 * Grant or withdraw the state "Protected" and the full level for music.
 * Silence changes nothing: a sound after it is measured again within two
 * seconds.
 */
static void spk_judge(struct mt6785_afe_spk *spk)
{
	enum mt6785_spk_verdict verdict = mt6785_spk_guard_check(&spk->guard, spk->scene);

	if (verdict == MT6785_SPK_BAD)
		spk_revoke(spk, spk->guard.reason);
	if (verdict == MT6785_SPK_GOOD && spk->state == SPK_UNPROTECTED) {
		spk_event_detail(spk, "granted", "", spk->guard.permille, spk->guard.temperature,
				 0);
		spk_set_state(spk, SPK_PROTECTED, spk->run_mode);
	} else if (verdict == MT6785_SPK_BAD && spk->state == SPK_PROTECTED) {
		spk->withdrawn++;
		spk_event_detail(spk, "withdrawn", spk->guard.reason, spk->guard.permille,
				 spk->guard.temperature, 0);
		spk_set_state(spk, SPK_UNPROTECTED, spk->run_mode);
	}
	spk->reason = spk->guard.reason;

	if (spk_update_reduction(spk)) {
		spk->reason = "headroom not taken";
		spk_revoke(spk, spk->reason);
	} else if (verdict == MT6785_SPK_GOOD && spk->run_mode == SPK_MODE_MEDIA &&
		   spk->approval != SPK_APPROVAL_MEASURED &&
		   spk->guard.settled >= SPK_SETTLED_CHECKS &&
		   !spk_hot(spk) &&
		   spk->reduction.file == AW88258_FILE_VALID) {
		spk_approve(spk);
	}
}

/* Whether both interfaces run. A restart by the firmware does not count as a standstill. */
static bool spk_moves(struct mt6785_afe_spk *spk)
{
	ktime_t end = ktime_add_ms(ktime_get(), SPK_STILL_MS);
	u32 out, in;

	do {
		in = spk_position(spk, SPK_IN_MEMIF);
		out = spk_position(spk, SPK_OUT_MEMIF);
		usleep_range(2000, 3000);
		if (in != spk_position(spk, SPK_IN_MEMIF) &&
		    out != spk_position(spk, SPK_OUT_MEMIF))
			return true;
	} while (ktime_before(ktime_get(), end));

	spk_event(spk, "stuck at", in, out, 0);
	return false;
}

/*
 * The firmware tells nobody when it restarted the interfaces, but that is a gap
 * in the sound. VUL4 fills its ring at a constant rate from the same crystal as
 * the raw clock: when it is not where it should be, it was started again. The
 * other clocks run faster or slower while the time is set.
 */
static bool spk_restarted(struct mt6785_afe_spk *spk)
{
	unsigned int tries = 3;
	u32 phase, moved;
	u64 before, now;

	do {
		before = ktime_get_raw_ns();
		phase = spk_position(spk, SPK_IN_MEMIF);
		now = ktime_get_raw_ns();
	} while (now - before > 100 * NSEC_PER_USEC && --tries);
	if (!tries)
		return false;

	phase -= (u32)div_u64(before * (SPK_RATE / 1000), NSEC_PER_MSEC);
	phase %= SPK_FRAMES;
	moved = (phase - spk->phase) % SPK_FRAMES;
	spk->phase = phase;
	if (!spk->checked || min(moved, SPK_FRAMES - moved) <= SPK_PHASE_FRAMES)
		return false;

	spk->restarts++;
	spk_event(spk, "restarted", moved, spk->restarts, 0);
	return true;
}

/*
 * The firmware restarts the interfaces itself after an error. This finds a
 * firmware that neither plays nor stops and watches the protection. The
 * interfaces go round in their rings without the task, so it has to answer,
 * too: the requests of the protection, or else one that changes nothing. A
 * missing answer ends the session like a crash.
 */
static void spk_check_work(struct work_struct *work)
{
	struct mt6785_afe_spk *spk = container_of(work, struct mt6785_afe_spk, check_work.work);

	if (!spk->session) {
		if (spk->state == SPK_DIRECT)
			spk_try_session(spk);
		return;
	}

	if (!spk_moves(spk)) {
		spk_fall_back(spk, "firmware does not play");
		return;
	}
	spk->restarts_row = spk_restarted(spk) ? spk->restarts_row + 1 : 0;
	if (spk->restarts_row >= SPK_RESTARTS_MAX) {
		spk_fall_back(spk, "firmware restarts again and again");
		return;
	}

	spk->checked = true;
	if (ktime_get_boottime_seconds() > spk->failure_time + SPK_RETRY_SECS)
		spk->failures = 0;
	if (spk->sense)
		spk_judge(spk);
	if (!spk->guard.active)
		spk_request(spk, MT6785_DSP_RECORD, 0);
	/* A core that got lost meanwhile has queued the other work. */
	mod_delayed_work(spk->wq, &spk->check_work, msecs_to_jiffies(SPK_CHECK_MS));
}

/* Link callbacks, interrupt context */

static void spk_lost(void *priv)
{
	struct mt6785_afe_spk *spk = priv;

	spk->crashes++;
	spk_event(spk, "core lost", 0, 0, 0);
	queue_work(spk->wq, &spk->work);
}

static void spk_trace(void *priv, const struct mt6785_dsp_msg *msg, bool received)
{
	struct mt6785_afe_spk *spk = priv;

	if (READ_ONCE(spk->verbose))
		spk_event(spk, received ? spk_from_dsp : spk_to_dsp, msg->scene << 16 | msg->id,
			  msg->ack_type, msg->param1);
}

static const struct mt6785_dsp_link_ops spk_link_ops = {
	.lost = spk_lost,
	.trace = spk_trace,
};

/* DAPM and controls */

static int spk_dapm_event(struct snd_soc_dapm_widget *w, struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);
	struct mt6785_afe_spk *spk = spk_of(snd_soc_component_get_drvdata(component));

	scoped_guard(spinlock_irqsave, &spk->lock)
		spk->active = event == SND_SOC_DAPM_PRE_PMU;
	queue_work(spk->wq, &spk->work);
	/* After the stop the system may go to sleep and the core with it. */
	flush_work(&spk->work);
	return 0;
}

/* Runs after DAPM wrote everything for the start of a stream. */
static int spk_dapm_done(struct snd_soc_dapm_widget *w, struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);

	if (event == SND_SOC_DAPM_POST_PMU)
		spk_reconnect(spk_of(snd_soc_component_get_drvdata(component)));
	return 0;
}

/* The audio registers kept their content if the front end is still switched on. */
static bool spk_registers_lost(struct mt6785_afe_spk *spk)
{
	unsigned int val = 0;

	if (pm_runtime_get_if_active(spk->afe->dev) <= 0)
		return true;
	regmap_read(spk->afe->regmap, AFE_DAC_CON0, &val);
	pm_runtime_put(spk->afe->dev);
	return !(val & AFE_ON_MASK_SFT);
}

/*
 * System sleep takes the power of the audio registers away, also from a
 * running stream. The firmware would hang on them: end the session before
 * any device is suspended. A stream that was open has to be set up again
 * after that, and the session starts with it. When the system did not sleep
 * after all, the stream goes on and needs its session back.
 */
void mt6785_afe_spk_sleep(struct mtk_base_afe *afe, bool asleep)
{
	struct mt6785_afe_spk *spk = spk_of(afe);
	bool lost = !asleep && spk_registers_lost(spk);

	scoped_guard(spinlock_irqsave, &spk->lock) {
		spk->asleep = asleep;
		if (lost)
			spk->active = false;
	}
	queue_work(spk->wq, &spk->work);
	flush_work(&spk->work);
}

static int spk_mode_get(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_soc_dapm_kcontrol_to_component(kcontrol);
	struct mt6785_afe_spk *spk = spk_of(snd_soc_component_get_drvdata(component));

	ucontrol->value.enumerated.item[0] = spk->mode;
	return 0;
}

static int spk_mode_put(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_soc_dapm_kcontrol_to_component(kcontrol);
	struct mt6785_afe_spk *spk = spk_of(snd_soc_component_get_drvdata(component));
	unsigned int mode = ucontrol->value.enumerated.item[0];
	int ret;

	if (mode >= ARRAY_SIZE(spk_mode_texts))
		return -EINVAL;
	if (mode == spk->mode)
		return 0;

	/* The lower limit of both modes holds until the new one is in use. */
	if (spk_limits[mode] < READ_ONCE(spk->limit))
		spk_set_limit(spk, spk_limits[mode], spk_mode_texts[mode]);

	/* The amplifier returns current and voltage as long as this path may use them. */
	if (spk->amp)
		aw88258_enable_sense(spk->amp, mode != SPK_MODE_OFF);

	spk_event(spk, "mode", mode, 0, 0);
	scoped_guard(spinlock_irqsave, &spk->lock)
		spk->mode = mode;
	ret = snd_soc_dapm_put_enum_double(kcontrol, ucontrol);
	/*
	 * Between two modes the route may stay powered without a DAPM event,
	 * and a source powered up here has just reset the interconnection.
	 */
	queue_work(spk->wq, &spk->work);
	flush_work(&spk->work);

	if (spk_limits[mode] > READ_ONCE(spk->limit))
		spk_set_limit(spk, spk_limits[mode], spk_mode_texts[mode]);
	return ret < 0 ? ret : 1;
}

static int spk_state_get(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *ucontrol)
{
	ucontrol->value.enumerated.item[0] = READ_ONCE(spk_of_kcontrol(kcontrol)->state);
	return 0;
}

static SOC_ENUM_SINGLE_VIRT_DECL(spk_mode_enum, spk_mode_texts);
static SOC_ENUM_SINGLE_EXT_DECL(spk_state_enum, spk_state_texts);

static const struct snd_kcontrol_new spk_mode_mux =
	SOC_DAPM_ENUM_EXT("Mode", spk_mode_enum, spk_mode_get, spk_mode_put);

static const struct snd_kcontrol_new spk_controls[] = {
	{
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Speaker DSP State",
		.access = SNDRV_CTL_ELEM_ACCESS_READ | SNDRV_CTL_ELEM_ACCESS_VOLATILE,
		.info = snd_soc_info_enum_double,
		.get = spk_state_get,
		.private_value = (unsigned long)&spk_state_enum,
	},
};

static const struct snd_soc_dapm_widget spk_widgets[] = {
	SND_SOC_DAPM_MUX_E("Speaker DSP Mode", SND_SOC_NOPM, 0, 0, &spk_mode_mux, spk_dapm_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_POST("Speaker DSP Reconnect", spk_dapm_done),
};

static const struct snd_soc_dapm_route spk_routes[] = {
	{ "Speaker DSP Mode", "Media", "DL1" },
	{ "Speaker DSP Mode", "Call", "DL1" },
	{ "Speaker DSP Mode", "Call", "Hostless Speech DL" },
	{ "I2S3", NULL, "Speaker DSP Mode" },
	{ "Speaker DSP Mode", NULL, "I2S0_EN" },
};

/* Front ends that touch this path */

static int spk_capture_startup(struct snd_pcm_substream *substream, struct snd_soc_dai *dai)
{
	struct mt6785_afe_spk *spk = spk_of(snd_soc_dai_get_drvdata(dai));
	int ret;

	scoped_guard(spinlock_irqsave, &spk->lock) {
		if (spk->mode != SPK_MODE_OFF)
			return -EBUSY;
		spk->capture_open = true;
	}
	ret = mtk_afe_fe_startup(substream, dai);
	if (ret)
		WRITE_ONCE(spk->capture_open, false);
	return ret;
}

static void spk_capture_shutdown(struct snd_pcm_substream *substream, struct snd_soc_dai *dai)
{
	mtk_afe_fe_shutdown(substream, dai);
	WRITE_ONCE(spk_of(snd_soc_dai_get_drvdata(dai))->capture_open, false);
}

static int spk_fe_trigger(struct snd_pcm_substream *substream, int cmd, struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	struct mt6785_adsp *adsp;
	unsigned long flags;
	int ret;

	adsp = spk_lock_registers(spk_of(afe), &flags);
	ret = mtk_afe_fe_trigger(substream, cmd, dai);
	spk_unlock_registers(adsp, flags);

	/* Not under the semaphore: the HiFi3 may wait for it with interrupts off. */
	if (cmd == SNDRV_PCM_TRIGGER_STOP || cmd == SNDRV_PCM_TRIGGER_SUSPEND)
		mt6785_afe_clear_memif_irq(afe, dai->id);
	return ret;
}

const struct snd_soc_dai_ops mt6785_afe_fe_ops = {
	.startup	= mtk_afe_fe_startup,
	.shutdown	= mtk_afe_fe_shutdown,
	.hw_params	= mtk_afe_fe_hw_params,
	.hw_free	= mtk_afe_fe_hw_free,
	.prepare	= mtk_afe_fe_prepare,
	.trigger	= spk_fe_trigger,
};

/* What the firmware adds to the way of DL1, for the synchronisation with a picture */
static snd_pcm_sframes_t spk_delay(struct snd_pcm_substream *substream, struct snd_soc_dai *dai)
{
	struct mt6785_afe_spk *spk = spk_of(snd_soc_dai_get_drvdata(dai));
	enum spk_state state = READ_ONCE(spk->state);
	unsigned int frames = SPK_START_FRAMES;

	if (state != SPK_UNPROTECTED && state != SPK_PROTECTED)
		return 0;
	if (READ_ONCE(spk->sense))
		frames += READ_ONCE(spk->run_mode) == SPK_MODE_CALL ? SPK_DELAY_VOICE :
								     SPK_DELAY_MUSIC;
	return mult_frac(frames, substream->runtime->rate, SPK_RATE);
}

const struct snd_soc_dai_ops mt6785_afe_spk_dl_ops = {
	.startup	= mtk_afe_fe_startup,
	.shutdown	= mtk_afe_fe_shutdown,
	.hw_params	= mtk_afe_fe_hw_params,
	.hw_free	= mtk_afe_fe_hw_free,
	.prepare	= mtk_afe_fe_prepare,
	.trigger	= spk_fe_trigger,
	.delay		= spk_delay,
};

const struct snd_soc_dai_ops mt6785_afe_spk_ul_ops = {
	.startup	= spk_capture_startup,
	.shutdown	= spk_capture_shutdown,
	.hw_params	= mtk_afe_fe_hw_params,
	.hw_free	= mtk_afe_fe_hw_free,
	.prepare	= mtk_afe_fe_prepare,
	.trigger	= spk_fe_trigger,
};

/* debugfs */

static void spk_show_registers(struct mt6785_afe_spk *spk, struct seq_file *m)
{
	static const struct { const char *name; unsigned int reg; } regs[] = {
		{ "DAC_CON0", AFE_DAC_CON0 },
		{ "CONN0", AFE_CONN0 }, { "CONN1", AFE_CONN1 },
		{ "CONN0_1", AFE_CONN0_1 }, { "CONN1_1", AFE_CONN1_1 },
		{ "CONN46", AFE_CONN46 }, { "CONN47", AFE_CONN47 },
		{ "CONN24_1", AFE_CONN24_1 }, { "CONN25_1", AFE_CONN25_1 },
		{ "CONN38", AFE_CONN38 }, { "CONN39", AFE_CONN39 },
		{ "I2S_CON", AFE_I2S_CON }, { "I2S_CON3", AFE_I2S_CON3 },
		{ "DL4_CON0", AFE_DL4_CON0 }, { "DL4_BASE", AFE_DL4_BASE },
		{ "DL4_CUR", AFE_DL4_CUR }, { "DL4_END", AFE_DL4_END },
		{ "VUL4_CON0", AFE_VUL4_CON0 }, { "VUL4_BASE", AFE_VUL4_BASE },
		{ "VUL4_CUR", AFE_VUL4_CUR }, { "VUL4_END", AFE_VUL4_END },
		{ "VUL4_BASE_MSB", AFE_VUL4_BASE_MSB }, { "VUL4_LCH_MON", AFE_VUL4_LCH_MON },
		{ "DL4_LCH_MON", AFE_DL4_LCH_MON }, { "DL1_LCH_MON", AFE_DL1_LCH_MON },
		{ "IRQ_CON0", AFE_IRQ_MCU_CON0 }, { "IRQ_MCU_EN", AFE_IRQ_MCU_EN },
		{ "IRQ_DSP_EN", AFE_IRQ_MCU_DSP_EN },
	};
	unsigned int i, val;

	for (i = 0; i < ARRAY_SIZE(regs); i++)
		if (!regmap_read_bypassed(spk->afe->regmap, regs[i].reg, &val))
			seq_printf(m, "%s: %#x\n", regs[i].name, val);
}

static int spk_status_show(struct seq_file *m, void *unused)
{
	struct mt6785_afe_spk *spk = m->private;
	static const char * const file[] = { "missing", "invalid", "valid" };
	struct mt6785_dsp_link *link = &spk->link;
	struct mt6785_spk_guard *guard = &spk->guard;

	seq_printf(m, "mode: %s\nstate: %s\nreason: %s\nscene: %u\nlimit: %u\n",
		   spk_mode_texts[spk->mode], spk_state_texts[spk->state],
		   spk->reason ?: "", spk->session ? spk->scene : 0, spk->limit);
	/* All of this is what the last check found: reading asks nobody. */
	seq_printf(m, "tuning: %s\ncalibration: %s\nsignal: %d\n", file[guard->tuning_state],
		   file[guard->calibration_state], guard->signal);
	if (guard->active && guard->permille)
		seq_printf(m, "resistance: %u\nresistance now: %u\ntemperature: %d\nage: %lld\n",
			   guard->permille, guard->permille_fast, guard->temperature,
			   ktime_ms_delta(ktime_get(), guard->changed));
	else
		seq_puts(m, "resistance: none\ntemperature: none\nage: none\n");
	seq_printf(m, "approval: %s\nmonitor: %s\nreduction: %u\nwithdrawn: %u\n",
		   spk_approval_texts[spk->approval], file[spk->reduction.file],
		   spk->reduction.steps * 50, spk->withdrawn);
	seq_printf(m, "sessions: %u\nfallbacks: %u\ncrashes: %u\nfailures: %u\ncore boots: %u\n",
		   spk->sessions, spk->fallbacks, spk->crashes, spk->failures, link->boots);
	seq_printf(m, "restarts: %u\n", spk->restarts);
	seq_printf(m, "unexpected messages: %u\n", link->unexpected);
	/* Without power the registers read as cached or not at all. */
	if (pm_runtime_get_if_active(spk->afe->dev) > 0) {
		if (spk->session)
			seq_printf(m, "position in: %u\nposition out: %u\nposition sense: %u\n",
				   spk_position(spk, SPK_IN_MEMIF),
				   spk_position(spk, SPK_OUT_MEMIF),
				   spk->sense ? spk_position(spk, SPK_SENSE_MEMIF) : 0);
		if (spk->verbose)
			spk_show_registers(spk, m);
		pm_runtime_put(spk->afe->dev);
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(spk_status);

static int spk_events_show(struct seq_file *m, void *unused)
{
	struct mt6785_afe_spk *spk = m->private;
	u32 count = READ_ONCE(spk->event_count), i;

	for (i = count > SPK_EVENTS ? count - SPK_EVENTS : 0; i != count; i++) {
		struct spk_event event;
		u32 us;

		scoped_guard(spinlock_irqsave, &spk->event_lock)
			event = spk->events[i % SPK_EVENTS];
		event.time = div_u64_rem(div_u64(event.time, NSEC_PER_USEC), USEC_PER_SEC, &us);
		seq_printf(m, event.hex ? "%llu.%06u %s %#x %#x %#x%s%s\n" :
				       "%llu.%06u %s %d %d %d%s%s\n",
			   event.time, us, event.name,
			   event.value[0], event.value[1], event.value[2],
			   *event.detail ? " " : "", event.detail);
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(spk_events);

/* Setup */

/* Called once by the machine driver when the back end of the speaker is set up. */
int mt6785_afe_spk_init_link(struct snd_soc_pcm_runtime *rtd)
{
	struct snd_soc_component *component = snd_soc_rtdcom_lookup(rtd, AFE_PCM_NAME);
	struct mt6785_afe_spk *spk = spk_of(snd_soc_component_get_drvdata(component));

	spk->amp = snd_soc_rtd_to_codec(rtd, 0)->component;
	spk->card = rtd->card->snd_card;
	spk->state_kctl = snd_soc_component_get_kcontrol(component, "Speaker DSP State");
	mt6785_dai_i2s_setup_sense(spk->afe);
	if (aw88258_set_volume_limit(spk->amp, spk->limit) < 0)
		dev_info(spk->afe->dev, "speaker: amplifier without volume limit\n");
	return 0;
}
EXPORT_SYMBOL_GPL(mt6785_afe_spk_init_link);

void mt6785_afe_spk_exit_link(struct snd_soc_pcm_runtime *rtd)
{
	struct snd_soc_component *component = snd_soc_rtdcom_lookup(rtd, AFE_PCM_NAME);
	struct mt6785_afe_spk *spk = spk_of(snd_soc_component_get_drvdata(component));

	/* The controls of the next card start with "Off", too. */
	scoped_guard(spinlock_irqsave, &spk->lock) {
		spk->active = false;
		spk->mode = SPK_MODE_OFF;
	}
	queue_work(spk->wq, &spk->work);
	flush_work(&spk->work);
	spk->amp = NULL;
	spk->limit = AW88258_VOLUME_MAX;
	WRITE_ONCE(spk->state_kctl, NULL);
	flush_workqueue(spk->wq);
}
EXPORT_SYMBOL_GPL(mt6785_afe_spk_exit_link);

static void spk_exit(void *data)
{
	struct mt6785_afe_spk *spk = data;

	debugfs_remove_recursive(spk->debugfs);
	scoped_guard(spinlock_irqsave, &spk->lock)
		spk->active = false;
	queue_work(spk->wq, &spk->work);
	flush_work(&spk->work);
	cancel_delayed_work_sync(&spk->check_work);
	cancel_delayed_work_sync(&spk->ramp_work);
	mt6785_dsp_link_exit(&spk->link);
	mt6785_spk_guard_exit(&spk->guard);
	destroy_workqueue(spk->wq);
}

int mt6785_afe_spk_register(struct mtk_base_afe *afe)
{
	struct mt6785_afe_private *afe_priv = afe->platform_priv;
	struct mtk_base_afe_dai *dai;
	struct mt6785_afe_spk *spk;

	dai = devm_kzalloc(afe->dev, sizeof(*dai), GFP_KERNEL);
	spk = devm_kzalloc(afe->dev, sizeof(*spk), GFP_KERNEL);
	if (!dai || !spk)
		return -ENOMEM;

	spk->afe = afe;
	spk->limit = AW88258_VOLUME_MAX;
	mutex_init(&spk->route_lock);
	mutex_init(&spk->limit_lock);
	spin_lock_init(&spk->lock);
	spin_lock_init(&spk->event_lock);
	INIT_WORK(&spk->work, spk_work);
	INIT_DELAYED_WORK(&spk->check_work, spk_check_work);
	INIT_DELAYED_WORK(&spk->ramp_work, spk_ramp_work);
	mt6785_dsp_link_init(&spk->link, afe->dev, &spk_link_ops, spk);
	mt6785_spk_guard_init(&spk->guard, afe->dev, &spk->link);
	/* Not freezable: DAPM waits for the work while the system goes to sleep. */
	spk->wq = alloc_ordered_workqueue("mt6785-speaker", 0);
	if (!spk->wq)
		return -ENOMEM;
	afe_priv->spk = spk;

	spk->debugfs = debugfs_create_dir("mt6785-speaker", NULL);
	debugfs_create_file("status", 0400, spk->debugfs, spk, &spk_status_fops);
	debugfs_create_file("events", 0400, spk->debugfs, spk, &spk_events_fops);
	debugfs_create_bool("verbose", 0600, spk->debugfs, &spk->verbose);

	dai->controls = spk_controls;
	dai->num_controls = ARRAY_SIZE(spk_controls);
	dai->dapm_widgets = spk_widgets;
	dai->num_dapm_widgets = ARRAY_SIZE(spk_widgets);
	dai->dapm_routes = spk_routes;
	dai->num_dapm_routes = ARRAY_SIZE(spk_routes);
	list_add(&dai->list, &afe->sub_dais);

	return devm_add_action_or_reset(afe->dev, spk_exit, spk);
}
