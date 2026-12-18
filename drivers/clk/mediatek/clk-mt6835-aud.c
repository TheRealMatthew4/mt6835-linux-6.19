// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6835 audio (AFE) clock gates, in AUDIO_TOP_CON0..2 of the AFE block.
 * Gate bits from the downstream GPL clk-mt6835-adsp.c; the provider also populates the
 * AFE child node, as on MT8192.
 */
#include <linux/clk-provider.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>

#include "clk-mtk.h"
#include "clk-gate.h"

#include <dt-bindings/clock/mediatek,mt6835-clk.h>

static const struct mtk_gate_regs aud0_cg_regs = { .set_ofs = 0x0, .clr_ofs = 0x0, .sta_ofs = 0x0 };
static const struct mtk_gate_regs aud1_cg_regs = { .set_ofs = 0x4, .clr_ofs = 0x4, .sta_ofs = 0x4 };
static const struct mtk_gate_regs aud2_cg_regs = { .set_ofs = 0x8, .clr_ofs = 0x8, .sta_ofs = 0x8 };

#define GATE_AUD0(_id, _name, _parent, _shift)	\
	GATE_MTK(_id, _name, _parent, &aud0_cg_regs, _shift, &mtk_clk_gate_ops_no_setclr)
#define GATE_AUD1(_id, _name, _parent, _shift)	\
	GATE_MTK(_id, _name, _parent, &aud1_cg_regs, _shift, &mtk_clk_gate_ops_no_setclr)
#define GATE_AUD2(_id, _name, _parent, _shift)	\
	GATE_MTK(_id, _name, _parent, &aud2_cg_regs, _shift, &mtk_clk_gate_ops_no_setclr)

static const struct mtk_gate aud_clks[] = {
	GATE_AUD0(CLK_AFE_AFE, "aud_afe", "audio_sel", 2),
	GATE_AUD0(CLK_AFE_22M, "aud_22m", "aud_engen1_sel", 8),
	GATE_AUD0(CLK_AFE_24M, "aud_24m", "aud_engen2_sel", 9),
	GATE_AUD0(CLK_AFE_APLL2_TUNER, "aud_apll2_tuner", "aud_engen2_sel", 18),
	GATE_AUD0(CLK_AFE_APLL_TUNER, "aud_apll_tuner", "aud_engen1_sel", 19),
	GATE_AUD0(CLK_AFE_ADC, "aud_adc", "audio_sel", 24),
	GATE_AUD0(CLK_AFE_DAC, "aud_dac", "audio_sel", 25),
	GATE_AUD0(CLK_AFE_DAC_PREDIS, "aud_dac_predis", "audio_sel", 26),
	GATE_AUD0(CLK_AFE_TML, "aud_tml", "audio_sel", 27),
	GATE_AUD0(CLK_AFE_NLE, "aud_nle", "audio_sel", 28),
	GATE_AUD1(CLK_AFE_GENERAL3_ASRC, "aud_general3_asrc", "audio_sel", 11),
	GATE_AUD1(CLK_AFE_CONNSYS_I2S_ASRC, "aud_connsys_i2s_asrc", "audio_sel", 12),
	GATE_AUD1(CLK_AFE_GENERAL1_ASRC, "aud_general1_asrc", "audio_sel", 13),
	GATE_AUD1(CLK_AFE_GENERAL2_ASRC, "aud_general2_asrc", "audio_sel", 14),
	GATE_AUD1(CLK_AFE_DAC_HIRES, "aud_dac_hires", "audio_h_sel", 15),
	GATE_AUD1(CLK_AFE_ADC_HIRES, "aud_adc_hires", "audio_h_sel", 16),
	GATE_AUD1(CLK_AFE_ADC_HIRES_TML, "aud_adc_hires_tml", "audio_h_sel", 17),
	GATE_AUD2(CLK_AFE_I2S5_BCLK, "aud_i2s5_b", "audio_sel", 0),
	GATE_AUD2(CLK_AFE_I2S1_BCLK, "aud_i2s1_b", "audio_sel", 7),
	GATE_AUD2(CLK_AFE_I2S2_BCLK, "aud_i2s2_b", "audio_sel", 8),
	GATE_AUD2(CLK_AFE_I2S3_BCLK, "aud_i2s3_b", "audio_sel", 9),
	GATE_AUD2(CLK_AFE_I2S4_BCLK, "aud_i2s4_b", "audio_sel", 10),
};

static const struct mtk_clk_desc aud_desc = {
	.clks = aud_clks,
	.num_clks = ARRAY_SIZE(aud_clks),
};

static int clk_mt6835_aud_probe(struct platform_device *pdev)
{
	int r = mtk_clk_simple_probe(pdev);

	if (r)
		return r;
	r = devm_of_platform_populate(&pdev->dev);
	if (r)
		mtk_clk_simple_remove(pdev);
	return r;
}

static void clk_mt6835_aud_remove(struct platform_device *pdev)
{
	of_platform_depopulate(&pdev->dev);
	mtk_clk_simple_remove(pdev);
}

static const struct of_device_id of_match_clk_mt6835_aud[] = {
	{ .compatible = "mediatek,mt6835-audsys", .data = &aud_desc },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6835_aud);

static struct platform_driver clk_mt6835_aud_drv = {
	.probe = clk_mt6835_aud_probe,
	.remove = clk_mt6835_aud_remove,
	.driver = {
		.name = "clk-mt6835-aud",
		.of_match_table = of_match_clk_mt6835_aud,
	},
};
module_platform_driver(clk_mt6835_aud_drv);

MODULE_DESCRIPTION("MediaTek MT6835 audio clocks driver");
MODULE_LICENSE("GPL");
