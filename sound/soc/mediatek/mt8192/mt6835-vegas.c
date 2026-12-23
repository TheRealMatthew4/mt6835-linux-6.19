// SPDX-License-Identifier: GPL-2.0
/*
 * Motorola moto g power 2026 (vegas, MT6835) sound card.
 * MT6835's AFE is register-compatible with MT8192 and uses the mt8192 AFE driver.
 * Stage 1: speakers only (DL1 -> I2S3 -> 2x Awinic AW88394/AW88395 smart amps).
 */
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <sound/jack.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#include "../../codecs/mt6377.h"
#include "../common/mtk-base-afe.h"
#include "mt8192-afe-clk.h"
#include "mt8192-afe-common.h"
#include "mt8192-reg.h"

static int vegas_i2s_hw_params_fixup(struct snd_soc_pcm_runtime *rtd,
				     struct snd_pcm_hw_params *params)
{
	/* BE I2S runs 24-bit in a 32-bit slot, as on the MT8192 boards */
	snd_mask_reset_range(hw_param_mask(params, SNDRV_PCM_HW_PARAM_FORMAT),
			     0, (__force unsigned int)SNDRV_PCM_FORMAT_LAST);
	params_set_format(params, SNDRV_PCM_FORMAT_S24_LE);
	return 0;
}

/*
 * MTKAIF link timing calibration between the AFE and the MT6377 (two MISO
 * lines), following the vendor mt6835-mt6377 machine driver.
 */
static void vegas_mtkaif_calibration(struct snd_soc_pcm_runtime *rtd)
{
	struct snd_soc_component *cmpnt_afe = snd_soc_rtd_to_cpu(rtd, 0)->component;
	struct snd_soc_component *cmpnt_codec = snd_soc_rtd_to_codec(rtd, 0)->component;
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(cmpnt_afe);
	struct mt8192_afe_private *afe_priv = afe->platform_priv;
	int phase, counter, test_done[2], cycle[2], prev[2] = { -1, -1 }, i;
	unsigned int monitor = 0;
	bool ok = true;

	pm_runtime_get_sync(afe->dev);
	mt6377_mtkaif_calibration_enable(cmpnt_codec);

	/* clock protocol 2, then enable rx fifo */
	regmap_update_bits(afe->regmap, AFE_AUD_PAD_TOP, 0xff, 0xb8);
	regmap_update_bits(afe->regmap, AFE_AUD_PAD_TOP, 0xff, 0xb9);
	/* test type: synchronizer pulse */
	regmap_update_bits(afe_priv->topckgen, CKSYS_AUD_TOP_CFG, 0xffff, 0x4);

	afe_priv->mtkaif_calibration_num_phase = 42;
	for (i = 0; i < 3; i++)
		afe_priv->mtkaif_chosen_phase[i] = -1;

	for (phase = 0; phase <= afe_priv->mtkaif_calibration_num_phase && ok; phase++) {
		mt6377_set_mtkaif_calibration_phase(cmpnt_codec, phase, phase, phase);
		regmap_update_bits(afe_priv->topckgen, CKSYS_AUD_TOP_CFG, 0x1, 0x1);

		test_done[0] = test_done[1] = 0;
		cycle[0] = cycle[1] = -1;
		counter = 0;
		while (!test_done[0] || !test_done[1]) {
			regmap_read(afe_priv->topckgen, CKSYS_AUD_TOP_MON, &monitor);
			if (!test_done[0])
				test_done[0] = (monitor >> 28) & 0x1;
			if (!test_done[1])
				test_done[1] = (monitor >> 29) & 0x1;
			if (test_done[0])
				cycle[0] = monitor & 0xf;
			if (test_done[1])
				cycle[1] = (monitor >> 4) & 0xf;
			if (++counter > 10000) {
				dev_err(afe->dev, "mtkaif calibration: no result, monitor 0x%x\n",
					monitor);
				ok = false;
				break;
			}
		}

		if (phase == 0) {
			prev[0] = cycle[0];
			prev[1] = cycle[1];
		}
		for (i = 0; i < 2; i++) {
			if (cycle[i] != prev[i] && afe_priv->mtkaif_chosen_phase[i] < 0) {
				afe_priv->mtkaif_chosen_phase[i] = phase - 1;
				afe_priv->mtkaif_phase_cycle[i] = prev[i];
			}
		}
		regmap_update_bits(afe_priv->topckgen, CKSYS_AUD_TOP_CFG, 0x1, 0x0);
	}

	mt6377_set_mtkaif_calibration_phase(cmpnt_codec,
		max(afe_priv->mtkaif_chosen_phase[0], 0),
		max(afe_priv->mtkaif_chosen_phase[1], 0),
		max(afe_priv->mtkaif_chosen_phase[2], 0));

	/* disable rx fifo */
	regmap_update_bits(afe->regmap, AFE_AUD_PAD_TOP, 0xff, 0xb8);
	mt6377_mtkaif_calibration_disable(cmpnt_codec);
	pm_runtime_put(afe->dev);

	dev_info(afe->dev, "mtkaif calibration %s, phase %d/%d cycle %d/%d\n",
		 ok ? "done" : "FAILED",
		 afe_priv->mtkaif_chosen_phase[0], afe_priv->mtkaif_chosen_phase[1],
		 afe_priv->mtkaif_phase_cycle[0], afe_priv->mtkaif_phase_cycle[1]);
}

static struct snd_soc_jack vegas_headset_jack;

static int vegas_mt6377_init(struct snd_soc_pcm_runtime *rtd)
{
	struct snd_soc_component *cmpnt_afe = snd_soc_rtd_to_cpu(rtd, 0)->component;
	struct snd_soc_component *cmpnt_codec = snd_soc_rtd_to_codec(rtd, 0)->component;
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(cmpnt_afe);
	struct mt8192_afe_private *afe_priv = afe->platform_priv;
	int ret;

	mt6377_set_mtkaif_protocol(cmpnt_codec, MT6377_MTKAIF_PROTOCOL_2_CLK_P2);
	afe_priv->mtkaif_protocol = MTKAIF_PROTOCOL_2_CLK_P2;
	vegas_mtkaif_calibration(rtd);

	ret = snd_soc_card_jack_new(rtd->card, "Headset Jack",
				    SND_JACK_HEADSET | SND_JACK_BTN_0 |
				    SND_JACK_BTN_1 | SND_JACK_BTN_2,
				    &vegas_headset_jack);
	if (ret)
		return dev_err_probe(rtd->dev, ret, "cannot create headset jack\n");

	ret = snd_soc_component_set_jack(cmpnt_codec, &vegas_headset_jack, NULL);
	if (ret == -ENOTSUPP || ret == -EOPNOTSUPP)
		return 0;

	return ret;
}

SND_SOC_DAILINK_DEFS(playback1,
		     DAILINK_COMP_ARRAY(COMP_CPU("DL1")),
		     DAILINK_COMP_ARRAY(COMP_DUMMY()),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(capture1,
		     DAILINK_COMP_ARRAY(COMP_CPU("UL1")),
		     DAILINK_COMP_ARRAY(COMP_DUMMY()),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(primary_codec,
		     DAILINK_COMP_ARRAY(COMP_CPU("ADDA")),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(i2s3,
		     DAILINK_COMP_ARRAY(COMP_CPU("I2S3")),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));

static struct snd_soc_dai_link vegas_dai_links[] = {
	{
		.name = "Playback_1",
		.stream_name = "Playback_1",
		.trigger = { SND_SOC_DPCM_TRIGGER_PRE, SND_SOC_DPCM_TRIGGER_PRE },
		.dynamic = 1,
		.playback_only = 1,
		SND_SOC_DAILINK_REG(playback1),
	},
	{
		.name = "Capture_1",
		.stream_name = "Capture_1",
		.trigger = { SND_SOC_DPCM_TRIGGER_PRE, SND_SOC_DPCM_TRIGGER_PRE },
		.dynamic = 1,
		.capture_only = 1,
		SND_SOC_DAILINK_REG(capture1),
	},
	{
		.name = "I2S3",
		.no_pcm = 1,
		.playback_only = 1,
		.dai_fmt = SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_CBC_CFC,
		.be_hw_params_fixup = vegas_i2s_hw_params_fixup,
		SND_SOC_DAILINK_REG(i2s3),
	},
	{
		/* MT6377 analog codec over MTKAIF: mics now; earpiece/headset later */
		.name = "Primary Codec",
		.no_pcm = 1,
		.init = vegas_mt6377_init,
		SND_SOC_DAILINK_REG(primary_codec),
	},
};

static struct snd_soc_card vegas_card = {
	.name = "vegas",
	.owner = THIS_MODULE,
	.dai_link = vegas_dai_links,
	.num_links = ARRAY_SIZE(vegas_dai_links),
};

static int vegas_sound_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *platform, *spk, *codec;
	struct snd_soc_dai_link *link;
	int i, ret;

	platform = of_parse_phandle(dev->of_node, "mediatek,platform", 0);
	if (!platform)
		return dev_err_probe(dev, -EINVAL, "mediatek,platform missing\n");
	spk = of_get_child_by_name(dev->of_node, "speaker-codecs");
	if (!spk) {
		of_node_put(platform);
		return dev_err_probe(dev, -EINVAL, "speaker-codecs missing\n");
	}

	codec = of_get_child_by_name(dev->of_node, "audio-codec");

	for_each_card_prelinks(&vegas_card, i, link) {
		if (!strcmp(link->name, "Primary Codec")) {
			if (!codec) {
				/* no analog codec described: leave the link out */
				link->ignore = 1;
				continue;
			}
			ret = snd_soc_of_get_dai_link_codecs(dev, codec, link);
			if (ret) {
				dev_err_probe(dev, ret, "mt6377 codec\n");
				goto out;
			}
		}
		if (!link->platforms->name)
			link->platforms->of_node = platform;
		if (!strcmp(link->name, "I2S3")) {
			ret = snd_soc_of_get_dai_link_codecs(dev, spk, link);
			if (ret) {
				dev_err_probe(dev, ret, "speaker codecs\n");
				goto out;
			}
		}
	}

	vegas_card.dev = dev;
	ret = devm_snd_soc_register_card(dev, &vegas_card);
	if (ret)
		dev_err_probe(dev, ret, "register card\n");
out:
	of_node_put(codec);
	of_node_put(spk);
	of_node_put(platform);
	return ret;
}

static const struct of_device_id vegas_sound_dt_match[] = {
	{ .compatible = "motorola,vegas-sound" },
	{ }
};
MODULE_DEVICE_TABLE(of, vegas_sound_dt_match);

static struct platform_driver vegas_sound_driver = {
	.driver = {
		.name = "vegas-sound",
		.of_match_table = vegas_sound_dt_match,
		.pm = &snd_soc_pm_ops,
	},
	.probe = vegas_sound_probe,
};
module_platform_driver(vegas_sound_driver);

MODULE_DESCRIPTION("moto g power 2026 (vegas) MT6835 sound card");
MODULE_LICENSE("GPL");
