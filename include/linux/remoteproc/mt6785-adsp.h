/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_REMOTEPROC_MT6785_ADSP_H
#define __LINUX_REMOTEPROC_MT6785_ADSP_H

#include <linux/err.h>
#include <linux/types.h>

struct device_node;
struct mt6785_adsp;

/* The voice firmware processes 10 ms blocks of 16 kHz S16 audio. */
#define MT6785_ADSP_VOICE_RATE		16000
#define MT6785_ADSP_VOICE_BLOCK		160

/**
 * struct mt6785_adsp_voice_stream - rings shared with the voice firmware
 * @input_addr: bus address of the interleaved stereo S16 microphone ring,
 *              primary microphone first
 * @output_addr: bus address of the mono S16 result ring
 * @frames: length of both rings in frames, a multiple of the block size
 * @render_addr: bus address of the mono S16 echo reference ring, 0 for none
 * @render_frames: length of the echo reference ring in frames, a multiple of
 *                 the block size
 */
struct mt6785_adsp_voice_stream {
	u32 input_addr;
	u32 output_addr;
	u32 frames;
	u32 render_addr;
	u32 render_frames;
};

/**
 * struct mt6785_adsp_client_ops - callbacks of the user of the audio tasks
 * @message: the core sent a message; the buffer is only valid during the call
 * @crashed: the watchdog of the core fired
 *
 * Both run in interrupt context.
 */
struct mt6785_adsp_client_ops {
	void (*message)(void *priv, const void *msg, size_t len);
	void (*crashed)(void *priv);
};

#if IS_ENABLED(CONFIG_MT6785_ADSP)
struct mt6785_adsp *mt6785_adsp_get(struct device_node *np);
void mt6785_adsp_put(struct mt6785_adsp *dsp);
int mt6785_adsp_set_client(struct mt6785_adsp *dsp, const struct mt6785_adsp_client_ops *ops,
			   void *priv);
int mt6785_adsp_request(struct mt6785_adsp *dsp, u32 *boots);
void mt6785_adsp_release(struct mt6785_adsp *dsp, bool failed);
int mt6785_adsp_audio_message(struct mt6785_adsp *dsp, const void *msg, size_t len);
void *mt6785_adsp_shared_memory(struct mt6785_adsp *dsp, dma_addr_t *addr, size_t *size);
void mt6785_adsp_lock_registers(struct mt6785_adsp *dsp, unsigned long *flags);
void mt6785_adsp_unlock_registers(struct mt6785_adsp *dsp, unsigned long flags);
int mt6785_adsp_voice_open(struct mt6785_adsp *dsp);
void mt6785_adsp_voice_close(struct mt6785_adsp *dsp);
int mt6785_adsp_voice_start(struct mt6785_adsp *dsp,
			    const struct mt6785_adsp_voice_stream *stream);
void mt6785_adsp_voice_stop(struct mt6785_adsp *dsp);
int mt6785_adsp_voice_sync(struct mt6785_adsp *dsp);
void mt6785_adsp_voice_produced(struct mt6785_adsp *dsp, u32 frames, u32 render_frames);
u32 mt6785_adsp_voice_position(struct mt6785_adsp *dsp);
#else
static inline struct mt6785_adsp *mt6785_adsp_get(struct device_node *np)
{
	return ERR_PTR(-ENODEV);
}

static inline void mt6785_adsp_put(struct mt6785_adsp *dsp) { }

static inline int mt6785_adsp_set_client(struct mt6785_adsp *dsp,
					 const struct mt6785_adsp_client_ops *ops, void *priv)
{
	return -ENODEV;
}

static inline int mt6785_adsp_request(struct mt6785_adsp *dsp, u32 *boots)
{
	return -ENODEV;
}

static inline void mt6785_adsp_release(struct mt6785_adsp *dsp, bool failed) { }

static inline int mt6785_adsp_audio_message(struct mt6785_adsp *dsp, const void *msg, size_t len)
{
	return -ENODEV;
}

static inline void *mt6785_adsp_shared_memory(struct mt6785_adsp *dsp, dma_addr_t *addr,
					      size_t *size)
{
	return NULL;
}

static inline void mt6785_adsp_lock_registers(struct mt6785_adsp *dsp, unsigned long *flags) { }

static inline void mt6785_adsp_unlock_registers(struct mt6785_adsp *dsp, unsigned long flags) { }

static inline int mt6785_adsp_voice_open(struct mt6785_adsp *dsp)
{
	return -ENODEV;
}

static inline void mt6785_adsp_voice_close(struct mt6785_adsp *dsp) { }

static inline int mt6785_adsp_voice_start(struct mt6785_adsp *dsp,
					  const struct mt6785_adsp_voice_stream *stream)
{
	return -ENODEV;
}

static inline void mt6785_adsp_voice_stop(struct mt6785_adsp *dsp) { }

static inline int mt6785_adsp_voice_sync(struct mt6785_adsp *dsp)
{
	return 0;
}

static inline void mt6785_adsp_voice_produced(struct mt6785_adsp *dsp, u32 frames,
					      u32 render_frames) { }

static inline u32 mt6785_adsp_voice_position(struct mt6785_adsp *dsp)
{
	return 0;
}
#endif

#endif
