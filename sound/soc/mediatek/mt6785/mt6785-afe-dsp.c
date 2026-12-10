// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6785 capture front end processed by the HiFi3
 *
 * The VUL3 memory interface records both internal microphones into a stereo
 * ring. The voice firmware reads each 10 ms block from that ring and writes
 * one mono block into the PCM buffer. The host only forwards the AFE write
 * position and reports the firmware position.
 */
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/remoteproc/mt6785-adsp.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#include "mt6785-afe-common.h"
#include "../common/mtk-afe-fe-dai.h"

#define MT6785_DSP_UL_MEMIF	MT6785_MEMIF_VUL3
#define MT6785_DSP_UL_CHANNELS	2
#define MT6785_DSP_UL_FRAME	(MT6785_DSP_UL_CHANNELS * sizeof(s16))

struct mt6785_afe_dsp {
	struct mt6785_adsp *adsp;
	struct snd_dma_buffer ring;
	u32 frames;
	u32 last_pos;
	u32 produced;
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

static void mt6785_afe_dsp_free_ring(struct mt6785_afe_dsp *dsp)
{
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

	mt6785_afe_dsp_free_ring(dsp);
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
		return 0;

	if (afe->release_dram_resource)
		afe->release_dram_resource(afe->dev);
free:
	mt6785_afe_dsp_free_ring(dsp);
	return ret;
}

static int mt6785_afe_dsp_hw_free(struct snd_pcm_substream *substream,
				  struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	struct mt6785_afe_dsp *dsp = mt6785_afe_dsp_of(afe);

	if (!dsp->ring.area)
		return 0;

	mt6785_afe_dsp_free_ring(dsp);
	return mtk_afe_fe_hw_free(substream, dai);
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
		ret = mt6785_adsp_voice_start(dsp->adsp, &stream);
		if (ret)
			return ret;

		ret = mtk_afe_fe_trigger(substream, cmd, dai);
		if (ret)
			mt6785_adsp_voice_stop(dsp->adsp);
		return ret;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		ret = mtk_afe_fe_trigger(substream, cmd, dai);
		mt6785_adsp_voice_stop(dsp->adsp);
		return ret;
	default:
		return -EINVAL;
	}
}

const struct snd_soc_dai_ops mt6785_afe_dsp_ul_ops = {
	.startup	= mt6785_afe_dsp_startup,
	.shutdown	= mt6785_afe_dsp_shutdown,
	.hw_params	= mt6785_afe_dsp_hw_params,
	.hw_free	= mt6785_afe_dsp_hw_free,
	.prepare	= mtk_afe_fe_prepare,
	.trigger	= mt6785_afe_dsp_trigger,
};

bool mt6785_afe_dsp_memif(int id)
{
	return id == MT6785_DSP_UL_MEMIF;
}

void mt6785_afe_dsp_period(struct mtk_base_afe *afe, struct mtk_base_afe_memif *memif)
{
	struct mt6785_afe_dsp *dsp = mt6785_afe_dsp_of(afe);
	unsigned int cur, base;
	u32 pos;

	if (!dsp->frames ||
	    regmap_read(afe->regmap, memif->data->reg_ofs_cur, &cur) ||
	    regmap_read(afe->regmap, memif->data->reg_ofs_base, &base) || cur < base)
		return;

	pos = (cur - base) / MT6785_DSP_UL_FRAME;
	if (pos >= dsp->frames)
		return;

	dsp->produced += (pos + dsp->frames - dsp->last_pos) % dsp->frames;
	dsp->last_pos = pos;
	mt6785_adsp_voice_produced(dsp->adsp, dsp->produced, 0);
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

	afe_priv->dsp = dsp;
	return devm_add_action_or_reset(afe->dev, mt6785_afe_dsp_release, dsp);
}
