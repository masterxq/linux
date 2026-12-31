// SPDX-License-Identifier: GPL-2.0-only
/*
 * Speaker protection in the HiFi3 firmware
 *
 * The firmware contains a library that limits the excursion and the
 * temperature of the voice coil. It measures the resistance of the coil with
 * a quiet tone of its own and the current and voltage the amplifier returns.
 * The library needs a table that assigns it to the audio tasks, a parameter
 * block per task from the tuning file of the vendor, and the resistance of
 * this very speaker that was measured in the factory.
 *
 * Most wrong input makes the firmware stop, and no answer tells whether a
 * message was accepted. So everything is checked before it is sent, and the
 * library is asked afterwards.
 *
 * The library plays on when it can no longer measure, and it has neither a
 * counter nor a time stamp. This file decides whether the measurement is
 * alive: there is a signal, the resistance is plausible for this speaker and
 * its last digits move. The factory value goes to the firmware, but into no
 * message, control or status.
 */
#include <linux/bits.h>
#include <linux/ctype.h>
#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/math64.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <sound/pcm.h>

#include "mt6785-spk-guard.h"

/* The firmware selects the library by this fixed word of its protocol. */
#define GUARD_LIBRARY		"smartpa_awinic"

#define GUARD_TUNING_FILE	"AW_DSP.bin"
#define GUARD_CALIBRATION_FILE	"aw_cali.bin"

#define GUARD_RATE		48000
#define GUARD_CHANNELS		2
#define GUARD_FORMAT_8_24	4

/* Tuning file: a head, a list of entries and the parameter blocks */
#define TUNING_MAGIC		0x0a15f908
#define TUNING_ENTRY_SIZE	0x34
#define TUNING_ENTRY_COUNT	0x38
#define TUNING_ENTRY_TABLE	0x3c
#define TUNING_HEAD_BYTES	0x50
#define TUNING_ENTRIES_MAX	16
#define TUNING_TYPE_PARAMETERS	5
#define TUNING_BLOCK_BYTES	0x2dcc
#define TUNING_PROTECT_OFFSET	0x2240	/* the protection module; its first word enables it */

struct tuning_entry {
	__le32 type;
	__le32 offset;
	__le32 size;
	__le32 id;
	__le32 reserved[2];
};

/* Calibration file: resistance in milliohm, right-aligned decimal field */
#define CALIBRATION_DIGITS	10
#define CALIBRATION_MIN		5000
#define CALIBRATION_MAX		15000

/* Processing scenarios of the firmware, other numbers than its tasks */
#define SCENARIO_CALL		9
#define SCENARIO_PLAYBACK	10
#define SCENARIOS		15

/* Table of the controller; its size is fixed, unused entries stay zero */
struct table_list {
	char name[4][32];
	u32 count;
};

struct table_scenario {
	struct table_list uplink;
	struct table_list downlink;
	char reserved[2][32];
};

enum {
	BUFFER_IN = 2,
	BUFFER_OUT = 3,
	BUFFER_SENSE = 5,
	BUFFER_KINDS = 7,
};

struct table_buffer {
	u8 reserved0[16];
	u8 kind;
	u8 reserved1[2];
	u8 channels;
	u8 reserved2[20];
};

struct table_component {
	u32 scenario;
	u32 rates;		/* one bit per rate, 8 kHz first */
	u32 formats;
	u32 frames;
	u32 channels[BUFFER_KINDS];	/* one bit per number of channels */
	u8 reserved0[0xf4];
	struct table_buffer in;
	struct table_buffer out;
	struct table_buffer sense;
	u8 reserved1[0x78];
	u32 rate_max;
	u32 format;
	u8 frame_ms;
	u8 interleaved;
	u8 uplink_references;
	u8 downlink_references;
	u8 reserved2[12];
};

struct table_library {
	char name[32];
	u8 reserved0[0x190];
	struct table_component component[SCENARIOS];
	u64 reserved1;
};

struct table {
	struct table_scenario scenario[SCENARIOS];
	struct table_library library[8];
};

static_assert(sizeof(struct table_scenario) == 0x148);
static_assert(offsetof(struct table_component, in) == 0x120);
static_assert(offsetof(struct table_component, rate_max) == 0x210);
static_assert(sizeof(struct table_component) == 0x228);
static_assert(offsetof(struct table_library, component) == 0x1b0);
static_assert(sizeof(struct table_library) == 0x2210);
static_assert(sizeof(struct table) == 0x123b8);

#define RATE_48000		BIT(8)

/* Settings of a task, followed by the list of parameter blocks */
struct setup_stream {
	u32 format;
	u32 reserved0[7];
	u32 channels;
	u32 rate;
	u32 reserved1[2];
};

#define SETUP_HEAD		0x55667788
#define SETUP_TAIL		0xaabbccdd
#define SETUP_DEVICE_SPEAKER	2
#define SETUP_DOWNLINK		1
#define SETUP_SENSE		BIT(2)

struct setup {
	u32 head;
	u32 reserved0[6];
	u32 out_device;
	u32 out_format;
	u32 out_rate;
	u32 reserved1;
	u32 out_channel_mask;
	u8 out_channels;
	u8 reserved2[3];
	u8 scene;
	u8 reserved3[3];
	u32 in_rate_max;
	u32 out_rate_max;
	u8 reserved4;
	u8 out_channels_max;
	u8 reserved5[0x1a];
	u32 scenario;
	u8 core;
	u8 direction;
	u8 frame_ms;
	u8 channels;		/* low nibble uplink, high nibble downlink */
	u8 reserved6[0x100];
	u32 format;
	u32 rate;
	u8 task;
	u8 reserved7[3];
	u32 line_format;
	struct setup_stream uplink[2];
	struct setup_stream in;
	struct setup_stream out;
	struct setup_stream uplink_reference;
	struct setup_stream sense;
	u8 reserved8[0x30];
	u32 gains[3];
	u32 buffers;
	u32 tail;
};

static_assert(offsetof(struct setup, out_channels) == 0x30);
static_assert(offsetof(struct setup, scene) == 0x34);
static_assert(offsetof(struct setup, scenario) == 0x5c);
static_assert(offsetof(struct setup, format) == 0x164);
static_assert(offsetof(struct setup, uplink) == 0x174);
static_assert(offsetof(struct setup, in) == 0x1d4);
static_assert(offsetof(struct setup, sense) == 0x264);
static_assert(offsetof(struct setup, buffers) == 0x2d0);
static_assert(sizeof(struct setup) == 0x2d8);

struct setup_message {
	struct setup setup;
	u32 head;
	u32 count;
	u32 name_size;
	char name[ALIGN(sizeof(GUARD_LIBRARY), 8)];
	u32 size;
	u8 block[ALIGN(TUNING_BLOCK_BYTES, 8)];
	u32 tail;
} __packed;

static_assert(sizeof(struct setup_message) == 0x30cc);

/* Requests to the library */
struct request_head {
	s32 type;
	u32 id;
	u32 version;
	u32 reserved[3];
};

struct request {
	struct request_head head;
	union {
		struct request_head inner;
		s32 value;
	};
};

enum {
	REQUEST_WRITE,
	REQUEST_READ,
};

#define REQUEST_PLAYS		0x10013d11
#define REQUEST_MEASURES	0x10013d13
/* Written as an offset to the voltage limit of the tuning, read as the sum; dB, Q20 */
#define REQUEST_HEADROOM	0x10013d17
#define REQUEST_NOMINAL		0x10013d1b
#define REQUEST_INNER		0x10013d2a

enum {
	INNER_SIGNAL = 4,
	INNER_COIL = 7,
	INNER_VERSION = 8,
};

/* State of the coil, one per channel; there is one speaker on the left channel */
struct coil {
	u32 resistance_fast;	/* 1/4096 ohm */
	u32 resistance;
	s32 temperature_fast;
	s32 temperature;
};

#define COIL_OFF		0x20000
/* Between -35 and 145 degrees for copper that was measured at 25 degrees */
#define COIL_PERMILLE_MIN	800
#define COIL_PERMILLE_MAX	1400

/*
 * With a signal the library measures every 85 ms, but a new measurement takes
 * up to 0.95 s after a silence or a failure. A short silence between two
 * checks goes unnoticed: only the time since the last new value counts.
 */
#define GUARD_STALE_MS		1500
/*
 * The same for a signal in pieces, such as a ring tone: all of them together
 * without a new value. Pieces too short to measure add up here, too.
 */
#define GUARD_BLIND_MS		3000
/* The firmware may have died of something else once. */
#define GUARD_REJECTED_MAX	2
#define GUARD_CHANGES_MIN	3
/* One fast value out of range may be a disturbance, this many in a row are none. */
#define GUARD_OUTSIDE_MAX	2
/* The slow value has reached the fast one, 1 % is about 3 degrees */
#define GUARD_SETTLED_PERMILLE	10

static bool guard_plausible(u32 permille)
{
	return permille >= COIL_PERMILLE_MIN && permille <= COIL_PERMILLE_MAX;
}

static u32 guard_scenario(u8 scene)
{
	return scene == MT6785_DSP_CALL_FINAL ? SCENARIO_CALL : SCENARIO_PLAYBACK;
}

static unsigned int guard_tuning(u8 scene)
{
	return scene == MT6785_DSP_CALL_FINAL ? MT6785_SPK_TUNING_VOICE : MT6785_SPK_TUNING_MUSIC;
}

/* Files */

static const struct tuning_entry *tuning_find(const struct firmware *fw, u32 id)
{
	u32 table = get_unaligned_le32(fw->data + TUNING_ENTRY_TABLE);
	u32 count = get_unaligned_le32(fw->data + TUNING_ENTRY_COUNT);
	const struct tuning_entry *entry = (const void *)(fw->data + table), *found = NULL;
	u32 i, offset;

	for (i = 0; i < count; i++) {
		if (le32_to_cpu(entry[i].id) != id)
			continue;
		if (found)
			return NULL;
		found = &entry[i];
	}
	if (!found || le32_to_cpu(found->type) != TUNING_TYPE_PARAMETERS ||
	    le32_to_cpu(found->size) != TUNING_BLOCK_BYTES)
		return NULL;

	offset = le32_to_cpu(found->offset);
	if (offset > fw->size || fw->size - offset < TUNING_BLOCK_BYTES)
		return NULL;
	/* A block that switches the protection off is of no use here. */
	if (get_unaligned_le32(fw->data + offset + TUNING_PROTECT_OFFSET) != 1)
		return NULL;
	return found;
}

static int guard_parse_tuning(struct mt6785_spk_guard *guard, const struct firmware *fw)
{
	u32 count, table, i;

	if (fw->size < TUNING_HEAD_BYTES || get_unaligned_le32(fw->data) != TUNING_MAGIC ||
	    get_unaligned_le32(fw->data + TUNING_ENTRY_SIZE) != sizeof(struct tuning_entry))
		return -EINVAL;

	count = get_unaligned_le32(fw->data + TUNING_ENTRY_COUNT);
	table = get_unaligned_le32(fw->data + TUNING_ENTRY_TABLE);
	if (count > TUNING_ENTRIES_MAX || !IS_ALIGNED(table, sizeof(u32)) || table > fw->size ||
	    fw->size - table < count * sizeof(struct tuning_entry))
		return -EINVAL;

	for (i = 0; i < MT6785_SPK_TUNINGS; i++) {
		const struct tuning_entry *entry = tuning_find(fw, i);

		if (!entry)
			return -EINVAL;
		kfree(guard->tuning[i]);
		guard->tuning[i] = kmemdup(fw->data + le32_to_cpu(entry->offset),
					   TUNING_BLOCK_BYTES, GFP_KERNEL);
		if (!guard->tuning[i])
			return -ENOMEM;
	}
	return 0;
}

static int guard_parse_calibration(struct mt6785_spk_guard *guard, const struct firmware *fw)
{
	u32 value = 0;
	unsigned int i = 0;

	if (fw->size < CALIBRATION_DIGITS)
		return -EINVAL;
	while (i < CALIBRATION_DIGITS && fw->data[i] == ' ')
		i++;
	for (; i < CALIBRATION_DIGITS; i++) {
		if (!isdigit(fw->data[i]) || value > CALIBRATION_MAX)
			return -EINVAL;
		value = value * 10 + fw->data[i] - '0';
	}
	if (value < CALIBRATION_MIN || value > CALIBRATION_MAX)
		return -EINVAL;

	guard->nominal = (value << 12) / 1000;
	return 0;
}

static enum mt6785_spk_file
guard_load_file(struct mt6785_spk_guard *guard, const char *name,
		int (*parse)(struct mt6785_spk_guard *guard, const struct firmware *fw))
{
	const struct firmware *fw;
	int ret;

	if (firmware_request_nowarn(&fw, name, guard->dev))
		return MT6785_SPK_FILE_MISSING;
	ret = parse(guard, fw);
	release_firmware(fw);
	return ret ? MT6785_SPK_FILE_INVALID : MT6785_SPK_FILE_VALID;
}

/*
 * The files may appear long after the driver: try again with each session.
 * Returns whether the library can be used; without the factory value it runs,
 * but proves nothing.
 */
bool mt6785_spk_guard_load(struct mt6785_spk_guard *guard)
{
	if (guard->tuning_state != MT6785_SPK_FILE_VALID && guard->rejected < GUARD_REJECTED_MAX)
		guard->tuning_state = guard_load_file(guard, GUARD_TUNING_FILE,
						      guard_parse_tuning);
	if (guard->calibration_state != MT6785_SPK_FILE_VALID)
		guard->calibration_state = guard_load_file(guard, GUARD_CALIBRATION_FILE,
							   guard_parse_calibration);

	if (!guard->reported && (guard->tuning_state != MT6785_SPK_FILE_VALID ||
				 guard->calibration_state != MT6785_SPK_FILE_VALID)) {
		static const char * const state[] = { "missing", "invalid", "valid" };

		dev_warn(guard->dev, "no speaker protection: %s %s, %s %s\n",
			 GUARD_TUNING_FILE, state[guard->tuning_state],
			 GUARD_CALIBRATION_FILE, state[guard->calibration_state]);
		guard->reported = true;
	}
	return guard->tuning_state == MT6785_SPK_FILE_VALID;
}

/* The firmware died on the tuning: try it once more, then go on without the library. */
void mt6785_spk_guard_reject(struct mt6785_spk_guard *guard)
{
	unsigned int i;

	dev_err(guard->dev, "the firmware does not take %s\n", GUARD_TUNING_FILE);
	guard->tuning_state = MT6785_SPK_FILE_INVALID;
	guard->rejected++;
	for (i = 0; i < MT6785_SPK_TUNINGS; i++) {
		kfree(guard->tuning[i]);
		guard->tuning[i] = NULL;
	}
}

/* Messages */

static void table_add_component(struct table_component *component, u32 scenario)
{
	component->scenario = scenario;
	component->rates = RATE_48000;
	component->formats = BIT(GUARD_FORMAT_8_24);
	component->frames = 1;
	component->channels[BUFFER_IN] = BIT(GUARD_CHANNELS);
	component->channels[BUFFER_OUT] = BIT(GUARD_CHANNELS);
	component->channels[BUFFER_SENSE] = BIT(GUARD_CHANNELS);
	component->in.kind = BUFFER_IN;
	component->in.channels = GUARD_CHANNELS;
	component->out.kind = BUFFER_OUT;
	component->out.channels = GUARD_CHANNELS;
	component->sense.kind = BUFFER_SENSE;
	component->sense.channels = GUARD_CHANNELS;
	component->rate_max = GUARD_RATE;
	component->format = GUARD_FORMAT_8_24;
	component->interleaved = 1;
	component->downlink_references = 1;
}

/* The core takes the table once after each start from its images. */
static int guard_send_table(struct mt6785_spk_guard *guard)
{
	static const u32 scenarios[] = { SCENARIO_CALL, SCENARIO_PLAYBACK };
	struct table *table;
	unsigned int i;
	int ret;

	if (guard->table_boots == guard->link->boots)
		return 0;

	table = kvzalloc(sizeof(*table), GFP_KERNEL);
	if (!table)
		return -ENOMEM;

	strscpy(table->library[0].name, GUARD_LIBRARY);
	for (i = 0; i < ARRAY_SIZE(scenarios); i++) {
		struct table_list *list = &table->scenario[scenarios[i]].downlink;

		strscpy(list->name[0], GUARD_LIBRARY);
		list->count = 1;
		/* The list of components ends at the first empty one. */
		table_add_component(&table->library[0].component[i], scenarios[i]);
	}

	ret = mt6785_dsp_send_data(guard->link, MT6785_DSP_CONTROLLER, MT6785_DSP_LIBRARY_TABLE,
				   table, sizeof(*table));
	kvfree(table);
	if (!ret)
		guard->table_boots = guard->link->boots;
	return ret;
}

static void setup_fill_stream(struct setup_stream *stream)
{
	stream->format = GUARD_FORMAT_8_24;
	stream->channels = GUARD_CHANNELS;
	stream->rate = GUARD_RATE;
}

/* Give the opened task the library with the parameters for it. */
int mt6785_spk_guard_setup(struct mt6785_spk_guard *guard, u8 scene)
{
	const void *block = guard->tuning[guard_tuning(scene)];
	struct setup_message *msg;
	struct setup *setup;
	int ret;

	if (!block)
		return -ENOENT;
	ret = guard_send_table(guard);
	if (ret)
		return ret;

	msg = kvzalloc(sizeof(*msg), GFP_KERNEL);
	if (!msg)
		return -ENOMEM;

	setup = &msg->setup;
	setup->head = SETUP_HEAD;
	setup->out_device = SETUP_DEVICE_SPEAKER;
	setup->out_format = GUARD_FORMAT_8_24;
	setup->out_rate = GUARD_RATE;
	setup->out_channel_mask = GENMASK(GUARD_CHANNELS - 1, 0);
	setup->out_channels = GUARD_CHANNELS;
	setup->scene = scene;
	setup->in_rate_max = GUARD_RATE;
	setup->out_rate_max = GUARD_RATE;
	setup->out_channels_max = GUARD_CHANNELS;
	setup->scenario = guard_scenario(scene);
	setup->core = 1;
	setup->direction = SETUP_DOWNLINK;
	setup->frame_ms = 20;
	setup->channels = GUARD_CHANNELS << 4 | GUARD_CHANNELS;
	setup->format = GUARD_FORMAT_8_24;
	setup->rate = GUARD_RATE;
	setup->task = scene;
	setup->line_format = GUARD_FORMAT_8_24;
	setup_fill_stream(&setup->in);
	setup_fill_stream(&setup->out);
	setup_fill_stream(&setup->sense);
	setup->buffers = SETUP_SENSE;
	setup->tail = SETUP_TAIL;

	msg->head = SETUP_HEAD;
	msg->count = 1;
	msg->name_size = sizeof(GUARD_LIBRARY);
	memcpy(msg->name, GUARD_LIBRARY, sizeof(GUARD_LIBRARY));
	msg->size = TUNING_BLOCK_BYTES;
	memcpy(msg->block, block, TUNING_BLOCK_BYTES);
	msg->tail = SETUP_TAIL;

	ret = mt6785_dsp_send_data(guard->link, scene, MT6785_DSP_PROCESS_INIT, msg, sizeof(*msg));
	kvfree(msg);
	return ret;
}

static int guard_read(struct mt6785_spk_guard *guard, u8 scene, u32 id, void *reply, size_t size)
{
	struct request req = {
		.head = { .type = REQUEST_READ, .id = id, .version = 1 },
	};

	return mt6785_dsp_query(guard->link, scene, &req, sizeof(req.head), reply, size);
}

static int guard_read_inner(struct mt6785_spk_guard *guard, u8 scene, u32 id, void *reply,
			    size_t size)
{
	struct request req = {
		.head = { .type = REQUEST_WRITE, .id = REQUEST_INNER, .version = 1 },
		.inner = { .type = REQUEST_READ, .id = id, .version = 1 },
	};

	return mt6785_dsp_query(guard->link, scene, &req, sizeof(req), reply, size);
}

/*
 * Prove that the library runs and give it the factory value, before the task
 * starts. Writing the value drops the measurement, so this happens once.
 */
int mt6785_spk_guard_begin(struct mt6785_spk_guard *guard, u8 scene)
{
	u32 version = 0, plays = 0, measures = 0, nominal = 0;
	int ret;

	guard->signal = false;
	guard->changes = 0;
	guard->permille = 0;
	guard->permille_fast = 0;
	guard->temperature = 0;
	guard->temperature_fast = 0;
	guard->heard = false;
	guard->measured = false;
	guard->settled = 0;
	guard->outside = 0;
	guard->headroom = 0;
	guard->resistance = guard->nominal;
	guard->changed = ktime_get();
	guard->checked = guard->changed;
	guard->blind_ms = 0;

	guard->reason = "library does not answer";
	ret = guard_read_inner(guard, scene, INNER_VERSION, &version, sizeof(version));
	if (!ret)
		ret = guard_read(guard, scene, REQUEST_PLAYS, &plays, sizeof(plays));
	if (!ret)
		ret = guard_read(guard, scene, REQUEST_MEASURES, &measures, sizeof(measures));
	if (!ret)
		ret = guard_read(guard, scene, REQUEST_HEADROOM, &guard->threshold,
				 sizeof(guard->threshold));
	if (ret)
		return ret;
	if (!version || plays != 1 || measures != 1) {
		guard->reason = "library is off";
		return -EPROTO;
	}
	guard->active = true;
	guard->rejected = 0;

	if (guard->calibration_state != MT6785_SPK_FILE_VALID) {
		guard->reason = "no calibration";
		return 0;
	}

	{
		struct request req = {
			.head = { .type = REQUEST_WRITE, .id = REQUEST_NOMINAL, .version = 1 },
			.value = guard->nominal,
		};

		guard->reason = "calibration not taken";
		ret = mt6785_dsp_send_data(guard->link, scene, MT6785_DSP_SET_BUFFER, &req,
					   sizeof(req.head) + sizeof(req.value));
	}
	if (!ret)
		ret = guard_read(guard, scene, REQUEST_NOMINAL, &nominal, sizeof(nominal));
	if (!ret && nominal != guard->nominal)
		ret = -EPROTO;
	if (!ret)
		guard->reason = "not measured yet";
	return ret;
}

/* Tighten the voltage limit of the library, for a low battery or in the cold. */
int mt6785_spk_guard_set_headroom(struct mt6785_spk_guard *guard, u8 scene, s32 headroom)
{
	struct request req = {
		.head = { .type = REQUEST_WRITE, .id = REQUEST_HEADROOM, .version = 1 },
		.value = headroom,
	};
	s32 taken = 0;
	int ret;

	if (headroom == guard->headroom)
		return 0;
	ret = mt6785_dsp_send_data(guard->link, scene, MT6785_DSP_SET_BUFFER, &req,
				   sizeof(req.head) + sizeof(req.value));
	if (!ret)
		ret = guard_read(guard, scene, REQUEST_HEADROOM, &taken, sizeof(taken));
	if (!ret && taken != guard->threshold + headroom)
		ret = -EPROTO;
	if (!ret)
		guard->headroom = headroom;
	return ret;
}

static enum mt6785_spk_verdict guard_bad(struct mt6785_spk_guard *guard, const char *reason)
{
	guard->reason = reason;
	guard->changes = 0;
	guard->settled = 0;
	return MT6785_SPK_BAD;
}

/* There has been a signal, but no new measurement, for too long. */
static bool guard_stale(struct mt6785_spk_guard *guard, ktime_t now)
{
	ktime_t since = max(guard->signal_since, guard->changed);

	return ktime_ms_delta(now, since) > GUARD_STALE_MS || guard->blind_ms > GUARD_BLIND_MS;
}

/* Whether the library measured at least once: it starts with the factory value. */
static bool guard_measured(struct mt6785_spk_guard *guard, const struct coil *coil)
{
	return guard->calibration_state == MT6785_SPK_FILE_VALID &&
	       coil->resistance_fast != guard->nominal && coil->resistance_fast != COIL_OFF &&
	       guard_plausible(div_u64((u64)coil->resistance_fast * 1000, guard->nominal));
}

/* Ask for the state of the coil. The caller stays the only one that asks. */
enum mt6785_spk_verdict mt6785_spk_guard_check(struct mt6785_spk_guard *guard, u8 scene)
{
	s32 signal[2] = { 0 };
	struct coil coil[2];
	ktime_t now;

	if (!guard->active)
		return MT6785_SPK_BAD;

	if (guard_read_inner(guard, scene, INNER_SIGNAL, signal, sizeof(signal)) ||
	    guard_read_inner(guard, scene, INNER_COIL, coil, sizeof(coil)))
		return guard_bad(guard, "library does not answer");

	now = ktime_get();
	if (signal[0] < 0)
		return guard_bad(guard, "protection is off");
	/* A short sound may be over when its measurement is seen. */
	if (guard_measured(guard, &coil[0]))
		guard->measured = true;
	/* The value of a short sound may come when it is over. */
	if (coil[0].resistance_fast && coil[0].resistance_fast != COIL_OFF &&
	    coil[0].resistance_fast != guard->resistance) {
		guard->resistance = coil[0].resistance_fast;
		guard->changed = now;
		guard->blind_ms = 0;
		if (guard->changes < GUARD_CHANGES_MIN)
			guard->changes++;
	} else if (signal[0]) {
		guard->blind_ms += ktime_ms_delta(now, guard->checked);
	}
	guard->checked = now;
	if (!signal[0]) {
		guard->signal = false;
		return MT6785_SPK_KEEP;
	}
	if (!guard->signal) {
		guard->signal = true;
		guard->heard = true;
		guard->signal_since = now;
	}
	if (coil[0].resistance_fast == COIL_OFF || coil[0].resistance == COIL_OFF)
		return guard_bad(guard, "measurement is off");
	if (!coil[0].resistance_fast || !coil[0].resistance) {
		guard->permille = 0;
		if (!guard_stale(guard, now))
			return MT6785_SPK_KEEP;
		return guard_bad(guard, "no current or voltage");
	}

	guard->temperature = coil[0].temperature;
	guard->temperature_fast = coil[0].temperature_fast;

	if (guard->calibration_state != MT6785_SPK_FILE_VALID)
		return guard_bad(guard, "no calibration");
	guard->permille = div_u64((u64)coil[0].resistance * 1000, guard->nominal);
	guard->permille_fast = div_u64((u64)coil[0].resistance_fast * 1000, guard->nominal);
	guard->outside = guard_plausible(guard->permille_fast) ? 0 : guard->outside + 1;
	if (!guard_plausible(guard->permille) || guard->outside >= GUARD_OUTSIDE_MAX)
		return guard_bad(guard, "resistance out of range");
	if (guard_stale(guard, now))
		return guard_bad(guard, "measurement stands still");

	/*
	 * Both values start at the factory value and need a few seconds to reach
	 * the real one, the fast value is a little ahead.
	 */
	if (guard->changes < GUARD_CHANGES_MIN || guard->outside)
		return MT6785_SPK_KEEP;
	guard->reason = "";
	if (abs((int)(guard->permille - guard->permille_fast)) <= GUARD_SETTLED_PERMILLE)
		guard->settled++;
	else
		guard->settled = 0;
	return MT6785_SPK_GOOD;
}

void mt6785_spk_guard_init(struct mt6785_spk_guard *guard, struct device *dev,
			   struct mt6785_dsp_link *link)
{
	guard->dev = dev;
	guard->link = link;
}

void mt6785_spk_guard_exit(struct mt6785_spk_guard *guard)
{
	unsigned int i;

	for (i = 0; i < MT6785_SPK_TUNINGS; i++)
		kfree(guard->tuning[i]);
}
