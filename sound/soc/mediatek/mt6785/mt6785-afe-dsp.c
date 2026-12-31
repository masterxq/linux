// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6785 capture front end processed by the HiFi3
 *
 * The VUL3 memory interface records both internal microphones into a stereo
 * ring. The voice firmware reads each 10 ms block from that ring and writes
 * one mono block into the PCM buffer. The host only forwards the AFE write
 * positions and reports the firmware position.
 *
 * The echo canceller of the firmware needs the signal that is being played.
 * The machine can route the DL1 and the DL3 playback interfaces to outputs at
 * the same time. The general ASRC 1 takes the sum of the channel means of DL1
 * and DL3 at 48 kHz and resamples it to 16 kHz; AWB2 records the result into a
 * mono ring next to the microphone ring. VUL3 and AWB2 start with the same register write and run
 * from the same 16 kHz timing, so sample n of the echo reference ring and
 * sample n of the microphone ring are recorded at the same time.
 */
#include <linux/clk.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/remoteproc/mt6785-adsp.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#include "mt6785-afe-common.h"
#include "mt6785-interconnection.h"
#include "mt6785-reg.h"
#include "../common/mtk-afe-fe-dai.h"

#define MT6785_DSP_UL_MEMIF	MT6785_MEMIF_VUL3
#define MT6785_DSP_UL_CHANNELS	2
#define MT6785_DSP_UL_FRAME	(MT6785_DSP_UL_CHANNELS * sizeof(s16))

/* AWB2 has no front end DAI link; the echo reference is its only user. */
#define MT6785_DSP_REF_MEMIF	MT6785_MEMIF_AWB2
#define MT6785_DSP_REF_FRAME	sizeof(s16)
/* The playback front ends are limited to 48 kHz by the machine driver. */
#define MT6785_DSP_REF_DL_RATE	48000

/*
 * AWB2 writes the mono reference in larger bursts than VUL3 writes the
 * stereo frames and trails VUL3 by up to four frames. The first period is
 * lengthened by MT6785_DSP_IRQ_LAG frames; a running interrupt counter takes
 * a new value at its next reload, so the period interrupt settles twice that
 * many frames after the block boundary, when both rings hold the same
 * complete blocks.
 */
#define MT6785_DSP_IRQ_LAG	8

/*
 * Decimation filter of the ASRC for 48 kHz to 16 kHz: eight IIR sections in
 * the coefficient SRAM format of the general ASRC. From DL1 to AWB2 a 1 kHz
 * tone loses 4.8 dB; a 12 kHz tone is more than 60 dB below it.
 */
static const u32 mt6785_dsp_ref_iir_48k_16k[] = {
	0x0296a4, 0xfd69dd, 0x0296a4, 0x209439, 0xe01ff9, 0x000002,
	0x0f4ff3, 0xf0d6d4, 0x0f4ff3, 0x209bc9, 0xe076c3, 0x000002,
	0x0e8490, 0xf1fe63, 0x0e8490, 0x20cfd6, 0xe12124, 0x000002,
	0x14852f, 0xed794a, 0x14852f, 0x21503d, 0xe28b32, 0x000002,
	0x136222, 0xf17677, 0x136222, 0x225be1, 0xe56964, 0x000002,
	0x0a8d85, 0xfc4a97, 0x0a8d85, 0x24310c, 0xea6952, 0x000002,
	0x05eff5, 0x043455, 0x05eff5, 0x4ced8f, 0xe134d6, 0x000001,
	0x000000, 0x3aebe6, 0x3aebe6, 0x04f3b0, 0x000000, 0x000004,
};

static_assert(ARRAY_SIZE(mt6785_dsp_ref_iir_48k_16k) % G_SRC_IIR_SECTION_WORDS == 0);

struct mt6785_afe_dsp {
	struct mt6785_adsp *adsp;
	struct snd_dma_buffer ring;
	u32 frames;
	u32 last_pos;
	u32 produced;
	/* echo reference, absent without the ASRC clock */
	struct clk *asrc_clk;
	struct snd_dma_buffer ref;
	bool ref_routed;
	bool ref_running;
	u32 ref_last_pos;
	u32 ref_produced;
	/* the first period interrupt is lengthened by MT6785_DSP_IRQ_LAG */
	bool irq_lag;
};

static struct mt6785_afe_dsp *mt6785_afe_dsp_of(struct mtk_base_afe *afe)
{
	struct mt6785_afe_private *afe_priv = afe->platform_priv;

	return afe_priv->dsp;
}

static int mt6785_afe_dsp_acquire(struct mtk_base_afe *afe, struct mt6785_afe_dsp *dsp)
{
	struct device_node *np;
	struct mt6785_adsp *adsp;

	if (dsp->adsp)
		return 0;

	np = of_parse_phandle(afe->dev->of_node, "mediatek,adsp", 0);
	if (!np)
		return -ENODEV;

	adsp = mt6785_adsp_get(np);
	of_node_put(np);
	if (IS_ERR(adsp))
		return PTR_ERR(adsp) == -EPROBE_DEFER ? -EAGAIN : PTR_ERR(adsp);

	dsp->adsp = adsp;
	return 0;
}

/* Ring position of a memory interface in frames, false while it is outside the ring. */
static bool mt6785_afe_dsp_memif_pos(struct mtk_base_afe *afe, int id, size_t frame_bytes,
				     u32 frames, u32 *pos)
{
	const struct mtk_base_memif_data *data = afe->memif[id].data;
	unsigned int cur, base;

	if (regmap_read(afe->regmap, data->reg_ofs_cur, &cur) ||
	    regmap_read(afe->regmap, data->reg_ofs_base, &base) || cur < base)
		return false;

	*pos = (cur - base) / frame_bytes;
	return *pos < frames;
}

/*
 * The interconnect adds all inputs of an out port; the right shift of the out
 * port halves the sum. With both channels of DL1 and DL3 on the ASRC input,
 * the reference is (DL1 left + right) / 2 + (DL3 left + right) / 2: the
 * channel mean of a single playback interface, the sum of both when both
 * play. A stopped memory interface feeds zero into the interconnect; when both
 * play loud, the sum saturates at full scale.
 */
static void mt6785_afe_dsp_ref_route(struct mtk_base_afe *afe, bool on)
{
	unsigned int dl = BIT(I_DL1_CH1) | BIT(I_DL1_CH2) |
			  BIT(I_DL3_CH1) | BIT(I_DL3_CH2);

	/* DL1 and DL3 into the ASRC; its first output into AWB2. */
	regmap_update_bits(afe->regmap, AFE_CONN40, dl, on ? dl : 0);
	regmap_update_bits(afe->regmap, AFE_CONN_RS_1, BIT(O_SRC_1_IN_CH1 - O_32_OFFSET),
			   on ? BIT(O_SRC_1_IN_CH1 - O_32_OFFSET) : 0);
	regmap_update_bits(afe->regmap, AFE_CONN38_1, BIT(I_SRC_1_OUT_CH1),
			   on ? BIT(I_SRC_1_OUT_CH1) : 0);
}

/* Program the ASRC for 48 kHz -> 16 kHz; it starts with the memory interfaces. */
static void mt6785_afe_dsp_ref_setup(struct mtk_base_afe *afe)
{
	unsigned int in = mt6785_general_rate_transform(afe->dev, MT6785_DSP_REF_DL_RATE);
	unsigned int out = mt6785_general_rate_transform(afe->dev, MT6785_ADSP_VOICE_RATE);
	unsigned int i;

	regmap_update_bits(afe->regmap, GENERAL_ASRC_MODE,
			   GENERAL1_ASRCIN_MODE_MASK_SFT | GENERAL1_ASRCOUT_MODE_MASK_SFT,
			   in << GENERAL1_ASRCIN_MODE_SFT | out << GENERAL1_ASRCOUT_MODE_SFT);
	regmap_write(afe->regmap, AFE_GENERAL1_ASRC_2CH_CON3,
		     G_SRC_ASM_FREQ(MT6785_ADSP_VOICE_RATE));
	regmap_write(afe->regmap, AFE_GENERAL1_ASRC_2CH_CON4,
		     G_SRC_ASM_FREQ(MT6785_DSP_REF_DL_RATE));
	regmap_write(afe->regmap, AFE_GENERAL1_ASRC_2CH_CON5, G_SRC_CALI_CON5_INIT);
	regmap_write(afe->regmap, AFE_GENERAL1_ASRC_2CH_CON5,
		     G_SRC_CALI_CON5_INIT | G_SRC_CALI_EN_MASK_SFT);
	regmap_write(afe->regmap, AFE_GENERAL1_ASRC_2CH_CON6, G_SRC_CALI_CON6_INIT);
	regmap_write(afe->regmap, AFE_GENERAL1_ASRC_2CH_CON2, 0);

	regmap_update_bits(afe->regmap, AFE_GENERAL1_ASRC_2CH_CON0,
			   G_SRC_COEFF_SRAM_CTRL_MASK_SFT, G_SRC_COEFF_SRAM_CTRL_MASK_SFT);
	regmap_update_bits(afe->regmap, AFE_GENERAL1_ASRC_2CH_CON13,
			   G_SRC_COEFF_SRAM_ADR_MASK_SFT, 0);
	for (i = 0; i < ARRAY_SIZE(mt6785_dsp_ref_iir_48k_16k); i++)
		regmap_write(afe->regmap, AFE_GENERAL1_ASRC_2CH_CON12,
			     mt6785_dsp_ref_iir_48k_16k[i]);
	regmap_update_bits(afe->regmap, AFE_GENERAL1_ASRC_2CH_CON0,
			   G_SRC_COEFF_SRAM_CTRL_MASK_SFT, 0);

	regmap_update_bits(afe->regmap, AFE_GENERAL1_ASRC_2CH_CON2,
			   G_SRC_CHSET_IIR_STAGE_MASK_SFT | G_SRC_CHSET_IIR_EN_MASK_SFT,
			   (ARRAY_SIZE(mt6785_dsp_ref_iir_48k_16k) / G_SRC_IIR_SECTION_WORDS - 1) <<
			   G_SRC_CHSET_IIR_STAGE_SFT | G_SRC_CHSET_IIR_EN_MASK_SFT);
}

static void mt6785_afe_dsp_ref_asrc(struct mtk_base_afe *afe, bool on)
{
	unsigned int run = G_SRC_ASM_ON_MASK_SFT | G_SRC_CHSET_ON_MASK_SFT |
			   G_SRC_CHSET_STR_CLR_MASK_SFT;

	if (on) {
		regmap_update_bits(afe->regmap, GENERAL_ASRC_EN_ON,
				   GENERAL1_ASRC_EN_ON_MASK_SFT, GENERAL1_ASRC_EN_ON_MASK_SFT);
		regmap_update_bits(afe->regmap, AFE_GENERAL1_ASRC_2CH_CON0, run, run);
	} else {
		regmap_update_bits(afe->regmap, AFE_GENERAL1_ASRC_2CH_CON0, run, 0);
		regmap_update_bits(afe->regmap, GENERAL_ASRC_EN_ON,
				   GENERAL1_ASRC_EN_ON_MASK_SFT, 0);
	}
}

static void mt6785_afe_dsp_ref_free(struct mtk_base_afe *afe, struct mt6785_afe_dsp *dsp)
{
	if (dsp->ref_routed) {
		mt6785_afe_dsp_ref_route(afe, false);
		dsp->ref_routed = false;
	}
	if (dsp->ref.area) {
		clk_unprepare(dsp->asrc_clk);
		snd_dma_free_pages(&dsp->ref);
	}
	dsp->ref.area = NULL;
}

/* The echo reference is optional: without it the firmware runs without echo canceller input. */
static int mt6785_afe_dsp_ref_alloc(struct snd_pcm_substream *substream,
				    struct mtk_base_afe *afe, struct mt6785_afe_dsp *dsp)
{
	size_t bytes = dsp->frames * MT6785_DSP_REF_FRAME;
	int id = MT6785_DSP_REF_MEMIF;
	int ret;

	if (!dsp->asrc_clk)
		return 0;

	ret = snd_dma_alloc_pages(SNDRV_DMA_TYPE_DEV, afe->dev, bytes, &dsp->ref);
	if (ret)
		return ret;

	if (upper_32_bits(dsp->ref.addr + bytes - 1)) {
		ret = -EINVAL;
		goto free;
	}

	ret = clk_prepare(dsp->asrc_clk);
	if (ret)
		goto free;

	memset(dsp->ref.area, 0, bytes);
	ret = mtk_memif_set_addr(afe, id, dsp->ref.area, dsp->ref.addr, bytes);
	if (!ret)
		ret = mtk_memif_set_channel(afe, id, 1);
	if (!ret)
		ret = mtk_memif_set_rate_substream(substream, id, MT6785_ADSP_VOICE_RATE);
	if (!ret)
		ret = mtk_memif_set_format(afe, id, SNDRV_PCM_FORMAT_S16_LE);
	if (!ret)
		return 0;

	clk_unprepare(dsp->asrc_clk);
free:
	snd_dma_free_pages(&dsp->ref);
	dsp->ref.area = NULL;
	return ret;
}

static int mt6785_afe_dsp_startup(struct snd_pcm_substream *substream,
				  struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	struct mt6785_afe_dsp *dsp = mt6785_afe_dsp_of(afe);
	struct snd_pcm_runtime *runtime = substream->runtime;
	int ret;

	ret = mt6785_afe_dsp_acquire(afe, dsp);
	if (ret)
		return ret;

	ret = mt6785_adsp_voice_open(dsp->adsp);
	if (ret)
		return ret;

	ret = mtk_afe_fe_startup(substream, dai);
	if (ret)
		goto close;

	/* The stereo ring is twice the size of the mono PCM buffer. */
	ret = snd_pcm_hw_constraint_single(runtime, SNDRV_PCM_HW_PARAM_RATE,
					   MT6785_ADSP_VOICE_RATE);
	if (ret >= 0)
		ret = snd_pcm_hw_constraint_single(runtime, SNDRV_PCM_HW_PARAM_CHANNELS, 1);
	if (ret >= 0)
		ret = snd_pcm_hw_constraint_mask64(runtime, SNDRV_PCM_HW_PARAM_FORMAT,
						   SNDRV_PCM_FMTBIT_S16_LE);
	if (ret >= 0)
		ret = snd_pcm_hw_constraint_step(runtime, 0, SNDRV_PCM_HW_PARAM_PERIOD_SIZE,
						 MT6785_ADSP_VOICE_BLOCK);
	if (ret >= 0)
		ret = snd_pcm_hw_constraint_step(runtime, 0, SNDRV_PCM_HW_PARAM_BUFFER_SIZE,
						 MT6785_ADSP_VOICE_BLOCK);
	if (ret >= 0)
		ret = snd_pcm_hw_constraint_minmax(runtime, SNDRV_PCM_HW_PARAM_BUFFER_BYTES, 0,
						   afe->mtk_afe_hardware->buffer_bytes_max /
						   MT6785_DSP_UL_CHANNELS);
	if (ret < 0)
		goto shutdown;

	return 0;

shutdown:
	mtk_afe_fe_shutdown(substream, dai);
close:
	mt6785_adsp_voice_close(dsp->adsp);
	return ret;
}

static void mt6785_afe_dsp_shutdown(struct snd_pcm_substream *substream,
				    struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	struct mt6785_afe_dsp *dsp = mt6785_afe_dsp_of(afe);

	mtk_afe_fe_shutdown(substream, dai);
	mt6785_adsp_voice_close(dsp->adsp);
}

static void mt6785_afe_dsp_free_ring(struct mtk_base_afe *afe, struct mt6785_afe_dsp *dsp)
{
	mt6785_afe_dsp_ref_free(afe, dsp);
	if (dsp->ring.area)
		snd_dma_free_pages(&dsp->ring);
	dsp->ring.area = NULL;
	dsp->frames = 0;
}

static int mt6785_afe_dsp_hw_params(struct snd_pcm_substream *substream,
				    struct snd_pcm_hw_params *params,
				    struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	struct mt6785_afe_dsp *dsp = mt6785_afe_dsp_of(afe);
	struct snd_pcm_runtime *runtime = substream->runtime;
	u32 frames = params_buffer_size(params);
	size_t bytes = frames * MT6785_DSP_UL_FRAME;
	int id = MT6785_DSP_UL_MEMIF;
	int ret;

	mt6785_afe_dsp_free_ring(afe, dsp);
	ret = snd_dma_alloc_pages(SNDRV_DMA_TYPE_DEV, afe->dev, bytes, &dsp->ring);
	if (ret)
		return ret;

	/* The HiFi3 addresses both rings with 32 bits. */
	if (upper_32_bits(dsp->ring.addr + bytes - 1) ||
	    upper_32_bits(runtime->dma_addr + runtime->dma_bytes - 1)) {
		dev_err(afe->dev, "DSP capture buffers above 4 GiB\n");
		ret = -EINVAL;
		goto free;
	}

	if (afe->request_dram_resource)
		afe->request_dram_resource(afe->dev);

	memset(dsp->ring.area, 0, bytes);
	memset(runtime->dma_area, 0, runtime->dma_bytes);
	dsp->frames = frames;

	ret = mtk_memif_set_addr(afe, id, dsp->ring.area, dsp->ring.addr, bytes);
	if (!ret)
		ret = mtk_memif_set_channel(afe, id, MT6785_DSP_UL_CHANNELS);
	if (!ret)
		ret = mtk_memif_set_rate_substream(substream, id, MT6785_ADSP_VOICE_RATE);
	if (!ret)
		ret = mtk_memif_set_format(afe, id, SNDRV_PCM_FORMAT_S16_LE);
	if (!ret)
		ret = mt6785_afe_dsp_ref_alloc(substream, afe, dsp);
	if (!ret)
		return 0;

	if (afe->release_dram_resource)
		afe->release_dram_resource(afe->dev);
free:
	mt6785_afe_dsp_free_ring(afe, dsp);
	return ret;
}

static int mt6785_afe_dsp_hw_free(struct snd_pcm_substream *substream,
				  struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	struct mt6785_afe_dsp *dsp = mt6785_afe_dsp_of(afe);

	if (!dsp->ring.area)
		return 0;

	/* The firmware may still finish a block in the rings. */
	mt6785_adsp_voice_sync(dsp->adsp);
	mt6785_afe_dsp_free_ring(afe, dsp);
	return mtk_afe_fe_hw_free(substream, dai);
}

static int mt6785_afe_dsp_prepare(struct snd_pcm_substream *substream,
				  struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	struct mt6785_afe_dsp *dsp = mt6785_afe_dsp_of(afe);
	int ret;

	ret = mt6785_adsp_voice_sync(dsp->adsp);
	if (ret)
		return ret;

	if (dsp->ref.area && !dsp->ref_routed) {
		mt6785_afe_dsp_ref_route(afe, true);
		dsp->ref_routed = true;
	}

	return mtk_afe_fe_prepare(substream, dai);
}

/*
 * The ASRC registers are not cached and its clock gate is lost with the
 * audio power domain: enable and program both at every start.
 */
static void mt6785_afe_dsp_ref_start(struct mtk_base_afe *afe, struct mt6785_afe_dsp *dsp)
{
	if (!dsp->ref_routed)
		return;

	if (clk_enable(dsp->asrc_clk)) {
		dev_warn(afe->dev, "ASRC clock failed, no echo reference\n");
		return;
	}

	mt6785_afe_dsp_ref_setup(afe);
	dsp->ref_running = true;
}

static void mt6785_afe_dsp_ref_stop(struct mtk_base_afe *afe, struct mt6785_afe_dsp *dsp)
{
	if (!dsp->ref_running)
		return;

	mt6785_afe_dsp_ref_asrc(afe, false);
	clk_disable(dsp->asrc_clk);
	dsp->ref_running = false;
}

/* Start or stop the microphone and echo reference rings with one register write. */
static void mt6785_afe_dsp_memifs(struct mtk_base_afe *afe, struct mt6785_afe_dsp *dsp, bool on)
{
	const struct mtk_base_memif_data *ul = afe->memif[MT6785_DSP_UL_MEMIF].data;
	const struct mtk_base_memif_data *ref = afe->memif[MT6785_DSP_REF_MEMIF].data;
	unsigned int mask = BIT(ul->enable_shift);

	if (dsp->ref_running) {
		mask |= BIT(ref->enable_shift);
		/* The ASRC output runs ahead of the ring that records it. */
		if (on)
			mt6785_afe_dsp_ref_asrc(afe, true);
	}

	regmap_update_bits(afe->regmap, ul->enable_reg, mask, on ? mask : 0);
}

static void mt6785_afe_dsp_irq_count(struct mtk_base_afe *afe, int id, unsigned int frames)
{
	struct mtk_base_afe_memif *memif = &afe->memif[id];
	const struct mtk_base_irq_data *irq = afe->irqs[memif->irq_usage].irq_data;

	regmap_update_bits(afe->regmap, irq->irq_cnt_reg,
			   irq->irq_cnt_maskbit << irq->irq_cnt_shift,
			   frames << irq->irq_cnt_shift);
}

/* Like mtk_afe_fe_trigger(), with the interrupt offset from the block boundary. */
static int mt6785_afe_dsp_irq_start(struct snd_pcm_substream *substream, struct mtk_base_afe *afe,
				    struct mt6785_afe_dsp *dsp)
{
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct mtk_base_afe_memif *memif = &afe->memif[MT6785_DSP_UL_MEMIF];
	const struct mtk_base_irq_data *irq = afe->irqs[memif->irq_usage].irq_data;
	int fs = afe->irq_fs(substream, runtime->rate);

	if (fs < 0)
		return -EINVAL;

	mt6785_afe_dsp_irq_count(afe, MT6785_DSP_UL_MEMIF,
				 runtime->period_size + MT6785_DSP_IRQ_LAG);
	dsp->irq_lag = true;
	regmap_update_bits(afe->regmap, irq->irq_fs_reg, irq->irq_fs_maskbit << irq->irq_fs_shift,
			   fs << irq->irq_fs_shift);
	regmap_update_bits(afe->regmap, irq->irq_en_reg, BIT(irq->irq_en_shift),
			   BIT(irq->irq_en_shift));
	return 0;
}

static int mt6785_afe_dsp_trigger(struct snd_pcm_substream *substream, int cmd,
				  struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	struct mt6785_afe_dsp *dsp = mt6785_afe_dsp_of(afe);
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct mt6785_adsp_voice_stream stream = {
		.input_addr = lower_32_bits(dsp->ring.addr),
		.output_addr = lower_32_bits(runtime->dma_addr),
		.frames = dsp->frames,
	};
	int ret;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
		dsp->last_pos = 0;
		dsp->produced = 0;
		dsp->ref_last_pos = 0;
		dsp->ref_produced = 0;
		mt6785_afe_dsp_ref_start(afe, dsp);
		if (dsp->ref_running) {
			stream.render_addr = lower_32_bits(dsp->ref.addr);
			stream.render_frames = dsp->frames;
		}

		ret = mt6785_adsp_voice_start(dsp->adsp, &stream);
		if (ret)
			goto ref_stop;

		mt6785_afe_dsp_memifs(afe, dsp, true);
		ret = mt6785_afe_dsp_irq_start(substream, afe, dsp);
		if (ret) {
			mt6785_afe_dsp_memifs(afe, dsp, false);
			mt6785_adsp_voice_stop(dsp->adsp);
			goto ref_stop;
		}
		return 0;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		mt6785_afe_dsp_memifs(afe, dsp, false);
		ret = mtk_afe_fe_trigger(substream, cmd, dai);
		mt6785_afe_clear_memif_irq(afe, MT6785_DSP_UL_MEMIF);
		mt6785_adsp_voice_stop(dsp->adsp);
		mt6785_afe_dsp_ref_stop(afe, dsp);
		return ret;
	default:
		return -EINVAL;
	}

ref_stop:
	mt6785_afe_dsp_ref_stop(afe, dsp);
	return ret;
}

const struct snd_soc_dai_ops mt6785_afe_dsp_ul_ops = {
	.startup	= mt6785_afe_dsp_startup,
	.shutdown	= mt6785_afe_dsp_shutdown,
	.hw_params	= mt6785_afe_dsp_hw_params,
	.hw_free	= mt6785_afe_dsp_hw_free,
	.prepare	= mt6785_afe_dsp_prepare,
	.trigger	= mt6785_afe_dsp_trigger,
};

bool mt6785_afe_dsp_memif(int id)
{
	return id == MT6785_DSP_UL_MEMIF;
}

void mt6785_afe_dsp_period(struct mtk_base_afe *afe, struct mtk_base_afe_memif *memif)
{
	struct mt6785_afe_dsp *dsp = mt6785_afe_dsp_of(afe);
	u32 pos;

	if (!dsp->frames)
		return;

	if (dsp->ref_running &&
	    mt6785_afe_dsp_memif_pos(afe, MT6785_DSP_REF_MEMIF, MT6785_DSP_REF_FRAME,
				     dsp->frames, &pos)) {
		dsp->ref_produced += (pos + dsp->frames - dsp->ref_last_pos) % dsp->frames;
		dsp->ref_last_pos = pos;
	}

	if (!mt6785_afe_dsp_memif_pos(afe, MT6785_DSP_UL_MEMIF, MT6785_DSP_UL_FRAME,
				      dsp->frames, &pos))
		return;

	if (dsp->irq_lag) {
		mt6785_afe_dsp_irq_count(afe, MT6785_DSP_UL_MEMIF,
					 memif->substream->runtime->period_size);
		dsp->irq_lag = false;
	}

	dsp->produced += (pos + dsp->frames - dsp->last_pos) % dsp->frames;
	dsp->last_pos = pos;
	mt6785_adsp_voice_produced(dsp->adsp, dsp->produced, dsp->ref_produced);
	snd_pcm_period_elapsed(memif->substream);
}

snd_pcm_uframes_t mt6785_afe_dsp_pointer(struct mtk_base_afe *afe)
{
	struct mt6785_afe_dsp *dsp = mt6785_afe_dsp_of(afe);
	u32 pos;

	if (!dsp->frames)
		return 0;

	pos = mt6785_adsp_voice_position(dsp->adsp);
	return pos < dsp->frames ? pos : 0;
}

static void mt6785_afe_dsp_release(void *data)
{
	struct mt6785_afe_dsp *dsp = data;

	if (dsp->adsp)
		mt6785_adsp_put(dsp->adsp);
}

int mt6785_afe_dsp_init(struct mtk_base_afe *afe)
{
	struct mt6785_afe_private *afe_priv = afe->platform_priv;
	struct mt6785_afe_dsp *dsp;

	dsp = devm_kzalloc(afe->dev, sizeof(*dsp), GFP_KERNEL);
	if (!dsp)
		return -ENOMEM;

	dsp->asrc_clk = devm_clk_get_optional(afe->dev, "aud_general1_asrc_clk");
	if (IS_ERR(dsp->asrc_clk))
		return dev_err_probe(afe->dev, PTR_ERR(dsp->asrc_clk),
				     "failed to get the ASRC clock\n");

	afe_priv->dsp = dsp;
	return devm_add_action_or_reset(afe->dev, mt6785_afe_dsp_release, dsp);
}
