// SPDX-License-Identifier: GPL-2.0-only
/*
 * Voice (SCO) interface of the WCN3990 Bluetooth chip on SLIMbus
 *
 * The chip does not carry SCO data over HCI but over two SLIMbus ports. They
 * are on the bus only while Bluetooth is powered, so the logical address is
 * queried when a stream starts.
 *
 * Register layout and port setup follow the btfm_slim driver of the
 * Qualcomm MSM 4.9 kernel, Copyright (c) 2016-2018, The Linux Foundation.
 */

#include <linux/bitops.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/slimbus.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

/* Registers of the interface device */
#define WCN3990_REG(n)			(0x800 + (n))
#define WCN3990_PORT_RX_CFG(n)		WCN3990_REG(0x040 + (n))
#define WCN3990_PORT_TX_CFG(n)		WCN3990_REG(0x050 + (n))
#define WCN3990_PORT_ENABLE		BIT(0)
#define WCN3990_PORT_WATERMARK(n)	((n) << 1)
#define WCN3990_TX_PORT_MULTI_CHNL(n)	WCN3990_REG(0x100 + 4 * (n))
#define WCN3990_RX_PORT_MULTI_CHNL(n)	WCN3990_REG(0x180 + 4 * (n))
#define WCN3990_PORT_TX_OR_UR_CFG(n)	WCN3990_REG(0x1f0 + (n))
#define WCN3990_UNDERRUN_AUTO_RECOVERY	BIT(0)
#define WCN3990_OVERRUN_AUTO_RECOVERY	BIT(1)
#define WCN3990_MAX_REGISTER		WCN3990_REG(0x1ff)

/* Ports of the generic device: 0 to 15 send, 16 to 31 receive */
#define WCN3990_PORT_TX_SCO		0
#define WCN3990_PORT_RX_SCO		16
#define WCN3990_RX_PORT_BASE		16

#define WCN3990_SLIM_MANF_ID		0x217
#define WCN3990_SLIM_PROD_CODE		0x220

enum {
	WCN3990_DAI_SCO_RX,
	WCN3990_DAI_SCO_TX,
	WCN3990_NUM_DAIS,
};

struct wcn3990_stream {
	struct slim_stream_runtime *runtime;
	unsigned int rate;
	unsigned int ch;
};

struct wcn3990 {
	struct slim_device *slim;
	struct slim_device *ifc;
	struct regmap *regmap;
	/* Protects the state of the streams */
	struct mutex lock;
	struct wcn3990_stream streams[WCN3990_NUM_DAIS];
};

static int wcn3990_enable_port(struct wcn3990 *wcn, int id)
{
	unsigned int n;
	int ret;

	if (id == WCN3990_DAI_SCO_RX) {
		n = WCN3990_PORT_RX_SCO - WCN3990_RX_PORT_BASE;
		ret = regmap_write(wcn->regmap, WCN3990_RX_PORT_MULTI_CHNL(n), BIT(n));
		if (ret)
			return ret;

		return regmap_write(wcn->regmap, WCN3990_PORT_RX_CFG(n),
				    WCN3990_PORT_ENABLE | WCN3990_PORT_WATERMARK(11));
	}

	n = WCN3990_PORT_TX_SCO;
	ret = regmap_write(wcn->regmap, WCN3990_TX_PORT_MULTI_CHNL(n), BIT(n));
	if (ret)
		return ret;

	ret = regmap_write(wcn->regmap, WCN3990_PORT_TX_OR_UR_CFG(n),
			   WCN3990_OVERRUN_AUTO_RECOVERY | WCN3990_UNDERRUN_AUTO_RECOVERY);
	if (ret)
		return ret;

	return regmap_write(wcn->regmap, WCN3990_PORT_TX_CFG(n),
			    WCN3990_PORT_ENABLE | WCN3990_PORT_WATERMARK(1));
}

static int wcn3990_disable_port(struct wcn3990 *wcn, int id)
{
	if (id == WCN3990_DAI_SCO_RX)
		return regmap_write(wcn->regmap,
				    WCN3990_PORT_RX_CFG(WCN3990_PORT_RX_SCO -
							WCN3990_RX_PORT_BASE), 0);

	return regmap_write(wcn->regmap, WCN3990_PORT_TX_CFG(WCN3990_PORT_TX_SCO), 0);
}

/* The chip gets new addresses each time Bluetooth is switched on */
static int wcn3990_update_addresses(struct wcn3990 *wcn)
{
	int ret, i;

	for (i = 0; i < WCN3990_NUM_DAIS; i++)
		if (wcn->streams[i].runtime)
			return 0;

	ret = slim_query_logical_addr(wcn->slim);
	if (!ret)
		ret = slim_query_logical_addr(wcn->ifc);
	if (ret) {
		dev_dbg(&wcn->slim->dev, "not on the bus, Bluetooth is off: %d\n", ret);
		return -ENODEV;
	}

	return 0;
}

static void wcn3990_stop(struct wcn3990 *wcn, int id)
{
	struct wcn3990_stream *stream = &wcn->streams[id];
	struct device *dev = &wcn->slim->dev;
	int ret;

	if (!stream->runtime)
		return;

	/* Nothing to keep if the chip is gone, so go on after errors */
	ret = slim_stream_disable(stream->runtime);
	if (ret)
		dev_warn(dev, "failed to disable stream %d: %d\n", id, ret);
	slim_stream_unprepare(stream->runtime);

	ret = wcn3990_disable_port(wcn, id);
	if (ret)
		dev_warn(dev, "failed to disable port of stream %d: %d\n", id, ret);

	slim_stream_free(stream->runtime);
	stream->runtime = NULL;
}

static int wcn3990_start(struct wcn3990 *wcn, int id, unsigned int rate)
{
	struct wcn3990_stream *stream = &wcn->streams[id];
	bool playback = id == WCN3990_DAI_SCO_RX;
	struct slim_stream_config cfg = {
		.rate = rate,
		.bps = 16,
		.ch_count = 1,
		.chs = &stream->ch,
		.port_mask = BIT(playback ? WCN3990_PORT_RX_SCO : WCN3990_PORT_TX_SCO),
		.direction = playback ? SNDRV_PCM_STREAM_PLAYBACK : SNDRV_PCM_STREAM_CAPTURE,
		.lpcm = true,
	};
	struct slim_stream_runtime *runtime;
	int ret;

	ret = wcn3990_update_addresses(wcn);
	if (ret)
		return ret;

	runtime = slim_stream_allocate(wcn->slim, playback ? "wcn3990-sco-rx" : "wcn3990-sco-tx");
	if (IS_ERR(runtime))
		return PTR_ERR(runtime);

	ret = wcn3990_enable_port(wcn, id);
	if (ret)
		goto err_port;

	ret = slim_stream_prepare(runtime, &cfg);
	if (ret)
		goto err_unprepare;

	ret = slim_stream_enable(runtime);
	if (ret)
		goto err_unprepare;

	stream->runtime = runtime;
	stream->rate = rate;

	return 0;

err_unprepare:
	slim_stream_unprepare(runtime);
err_port:
	wcn3990_disable_port(wcn, id);
	slim_stream_free(runtime);

	return ret;
}

/*
 * The DSP starts its port in prepare(), the SLIMbus channel has to be active
 * by then.
 */
static int wcn3990_hw_params(struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params,
			     struct snd_soc_dai *dai)
{
	struct wcn3990 *wcn = snd_soc_dai_get_drvdata(dai);
	struct wcn3990_stream *stream = &wcn->streams[dai->id];
	unsigned int rate = params_rate(params);

	guard(mutex)(&wcn->lock);

	if (stream->runtime && stream->rate == rate)
		return 0;

	wcn3990_stop(wcn, dai->id);

	return wcn3990_start(wcn, dai->id, rate);
}

static void wcn3990_shutdown(struct snd_pcm_substream *substream,
			     struct snd_soc_dai *dai)
{
	struct wcn3990 *wcn = snd_soc_dai_get_drvdata(dai);

	guard(mutex)(&wcn->lock);

	wcn3990_stop(wcn, dai->id);
}

static int wcn3990_set_channel_map(struct snd_soc_dai *dai,
				   unsigned int tx_num, const unsigned int *tx_slot,
				   unsigned int rx_num, const unsigned int *rx_slot)
{
	struct wcn3990 *wcn = snd_soc_dai_get_drvdata(dai);

	if (dai->id == WCN3990_DAI_SCO_RX) {
		if (rx_num != 1 || !rx_slot)
			return -EINVAL;
		wcn->streams[dai->id].ch = rx_slot[0];
	} else {
		if (tx_num != 1 || !tx_slot)
			return -EINVAL;
		wcn->streams[dai->id].ch = tx_slot[0];
	}

	return 0;
}

static int wcn3990_get_channel_map(const struct snd_soc_dai *dai,
				   unsigned int *tx_num, unsigned int *tx_slot,
				   unsigned int *rx_num, unsigned int *rx_slot)
{
	struct wcn3990 *wcn = snd_soc_component_get_drvdata(dai->component);

	*tx_num = 0;
	*rx_num = 0;

	if (dai->id == WCN3990_DAI_SCO_RX) {
		*rx_num = 1;
		rx_slot[0] = wcn->streams[dai->id].ch;
	} else {
		*tx_num = 1;
		tx_slot[0] = wcn->streams[dai->id].ch;
	}

	return 0;
}

static const struct snd_soc_dai_ops wcn3990_dai_ops = {
	.hw_params = wcn3990_hw_params,
	.shutdown = wcn3990_shutdown,
	.set_channel_map = wcn3990_set_channel_map,
	.get_channel_map = wcn3990_get_channel_map,
};

static struct snd_soc_dai_driver wcn3990_dais[] = {
	{
		.name = "wcn3990-sco-rx",
		.id = WCN3990_DAI_SCO_RX,
		.playback = {
			.stream_name = "SCO Playback",
			.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
			.channels_min = 1,
			.channels_max = 1,
		},
		.ops = &wcn3990_dai_ops,
	}, {
		.name = "wcn3990-sco-tx",
		.id = WCN3990_DAI_SCO_TX,
		.capture = {
			.stream_name = "SCO Capture",
			.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000,
			.formats = SNDRV_PCM_FMTBIT_S16_LE,
			.channels_min = 1,
			.channels_max = 1,
		},
		.ops = &wcn3990_dai_ops,
	},
};

static const struct snd_soc_dapm_widget wcn3990_widgets[] = {
	SND_SOC_DAPM_OUTPUT("SCO_OUT"),
	SND_SOC_DAPM_INPUT("SCO_IN"),
};

static const struct snd_soc_dapm_route wcn3990_routes[] = {
	{ "SCO_OUT", NULL, "SCO Playback" },
	{ "SCO Capture", NULL, "SCO_IN" },
};

static const struct snd_soc_component_driver wcn3990_component = {
	.dapm_widgets = wcn3990_widgets,
	.num_dapm_widgets = ARRAY_SIZE(wcn3990_widgets),
	.dapm_routes = wcn3990_routes,
	.num_dapm_routes = ARRAY_SIZE(wcn3990_routes),
};

static const struct regmap_config wcn3990_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.max_register = WCN3990_MAX_REGISTER,
};

static void wcn3990_put_ifc(void *data)
{
	struct slim_device *ifc = data;

	put_device(&ifc->dev);
}

static void wcn3990_regmap_exit(void *data)
{
	regmap_exit(data);
}

static int wcn3990_probe(struct slim_device *slim)
{
	struct device *dev = &slim->dev;
	struct device_node *np;
	struct wcn3990 *wcn;
	int ret;

	wcn = devm_kzalloc(dev, sizeof(*wcn), GFP_KERNEL);
	if (!wcn)
		return -ENOMEM;

	wcn->slim = slim;
	ret = devm_mutex_init(dev, &wcn->lock);
	if (ret)
		return ret;

	np = of_parse_phandle(dev->of_node, "slim-ifc-dev", 0);
	if (!np)
		return dev_err_probe(dev, -EINVAL, "no slim-ifc-dev\n");

	wcn->ifc = of_slim_get_device(slim->ctrl, np);
	of_node_put(np);
	if (!wcn->ifc)
		return dev_err_probe(dev, -EPROBE_DEFER, "no interface device yet\n");

	ret = devm_add_action_or_reset(dev, wcn3990_put_ifc, wcn->ifc);
	if (ret)
		return ret;

	slim->may_be_off = true;
	wcn->ifc->may_be_off = true;

	/* Not the devm variant, it would tie the regmap to the interface device */
	wcn->regmap = regmap_init_slimbus(wcn->ifc, &wcn3990_regmap_config);
	if (IS_ERR(wcn->regmap))
		return dev_err_probe(dev, PTR_ERR(wcn->regmap), "no regmap\n");

	ret = devm_add_action_or_reset(dev, wcn3990_regmap_exit, wcn->regmap);
	if (ret)
		return ret;

	dev_set_drvdata(dev, wcn);

	return devm_snd_soc_register_component(dev, &wcn3990_component, wcn3990_dais,
					       ARRAY_SIZE(wcn3990_dais));
}

/* The interface device has index 0, the ports belong to index 1 */
static const struct slim_device_id wcn3990_slim_id[] = {
	{ WCN3990_SLIM_MANF_ID, WCN3990_SLIM_PROD_CODE, 0x1, 0x0 },
	{}
};
MODULE_DEVICE_TABLE(slim, wcn3990_slim_id);

static struct slim_driver wcn3990_driver = {
	.driver = {
		.name = "wcn3990-slim",
	},
	.probe = wcn3990_probe,
	.id_table = wcn3990_slim_id,
};
module_slim_driver(wcn3990_driver);

MODULE_DESCRIPTION("WCN3990 Bluetooth voice over SLIMbus");
MODULE_LICENSE("GPL");
