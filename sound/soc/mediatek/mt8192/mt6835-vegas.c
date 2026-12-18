// SPDX-License-Identifier: GPL-2.0
/*
 * Motorola moto g power 2026 (vegas, MT6835) sound card.
 * MT6835's AFE is register-compatible with MT8192 and uses the mt8192 AFE driver.
 * Stage 1: speakers only (DL1 -> I2S3 -> 2x Awinic AW88394/AW88395 smart amps).
 */
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

static int vegas_i2s_hw_params_fixup(struct snd_soc_pcm_runtime *rtd,
				     struct snd_pcm_hw_params *params)
{
	/* BE I2S runs 24-bit in a 32-bit slot, as on the MT8192 boards */
	snd_mask_reset_range(hw_param_mask(params, SNDRV_PCM_HW_PARAM_FORMAT),
			     0, (__force unsigned int)SNDRV_PCM_FORMAT_LAST);
	params_set_format(params, SNDRV_PCM_FORMAT_S24_LE);
	return 0;
}

SND_SOC_DAILINK_DEFS(playback1,
		     DAILINK_COMP_ARRAY(COMP_CPU("DL1")),
		     DAILINK_COMP_ARRAY(COMP_DUMMY()),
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
		.name = "I2S3",
		.no_pcm = 1,
		.playback_only = 1,
		.ignore_suspend = 1,
		.dai_fmt = SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_NF | SND_SOC_DAIFMT_CBC_CFC,
		.be_hw_params_fixup = vegas_i2s_hw_params_fixup,
		SND_SOC_DAILINK_REG(i2s3),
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
	struct device_node *platform, *spk;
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

	for_each_card_prelinks(&vegas_card, i, link) {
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
	},
	.probe = vegas_sound_probe,
};
module_platform_driver(vegas_sound_driver);

MODULE_DESCRIPTION("moto g power 2026 (vegas) MT6835 sound card");
MODULE_LICENSE("GPL");
