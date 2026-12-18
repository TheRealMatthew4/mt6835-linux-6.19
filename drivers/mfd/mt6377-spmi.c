// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6377 SPMI PMIC MFD Core Driver
 *
 * Ported from MediaTek GPL mtk-spmi-pmic.c for mainline Linux v6.19.
 */

#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/irqdomain.h>
#include <linux/mfd/core.h>
#include <linux/mfd/mt6377/core.h>
#include <linux/mfd/mt6377/registers.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/regmap.h>
#include <linux/spmi.h>

#define MTK_SPMI_PMIC_REG_WIDTH	8
#define PMIC_SWCID		0x0b
#define RCS_INT_DONE		0x41b

struct mt6377_irq_top {
	int hwirq_base;
	unsigned int num_int_regs;
	unsigned int en_reg;
	unsigned int en_reg_shift;
	unsigned int sta_reg;
	unsigned int sta_reg_shift;
	unsigned int top_offset;
};

struct mt6377_spmi_core {
	struct device *dev;
	struct spmi_device *sdev;
	struct regmap *regmap;
	struct irq_domain *irq_domain;
	struct mutex irqlock;
	bool *enable_hwirq;
	bool *cache_hwirq;
	u16 chip_id;
	int irq;
	int wake_count;		/* child IRQs that should wake the system */
	bool wake_armed;	/* parent IRQ wake-enabled */
};

#define MT6377_SPMI_TOP_GEN(_name)			\
{							\
	.hwirq_base = MT6377_IRQ_##_name##_BASE,	\
	.num_int_regs = DIV_ROUND_UP(MT6377_IRQ_##_name##_BITS,	\
				     MTK_SPMI_PMIC_REG_WIDTH),	\
	.en_reg = MT6377_##_name##_TOP_INT_CON0,	\
	.en_reg_shift = 0x3,				\
	.sta_reg = MT6377_##_name##_TOP_INT_STATUS0,	\
	.sta_reg_shift = 0x1,				\
	.top_offset = MT6377_##_name##_TOP,		\
}

static const struct mt6377_irq_top mt6377_ints[] = {
	MT6377_SPMI_TOP_GEN(BUCK),
	MT6377_SPMI_TOP_GEN(LDO),
	MT6377_SPMI_TOP_GEN(PSC),
	MT6377_SPMI_TOP_GEN(MISC),
	MT6377_SPMI_TOP_GEN(HK),
	MT6377_SPMI_TOP_GEN(SCK),
	MT6377_SPMI_TOP_GEN(BM),
	MT6377_SPMI_TOP_GEN(AUD),
};

static const struct resource mt6377_keys_resources[] = {
	DEFINE_RES_IRQ_NAMED(MT6377_IRQ_PWRKEY, "powerkey"),
	DEFINE_RES_IRQ_NAMED(MT6377_IRQ_HOMEKEY, "homekey"),
	DEFINE_RES_IRQ_NAMED(MT6377_IRQ_PWRKEY_R, "powerkey_r"),
	DEFINE_RES_IRQ_NAMED(MT6377_IRQ_HOMEKEY_R, "homekey_r"),
};

static const struct resource mt6377_rtc_resources[] = {
	DEFINE_RES_IRQ_NAMED(MT6377_IRQ_RTC, "rtc"),
};

static const struct resource mt6377_regulators_resources[] = {
	DEFINE_RES_IRQ_NAMED(MT6377_IRQ_VBUCK1_OC, "VBUCK1"),
	DEFINE_RES_IRQ_NAMED(MT6377_IRQ_VBUCK2_OC, "VBUCK2"),
	DEFINE_RES_IRQ_NAMED(MT6377_IRQ_VBUCK3_OC, "VBUCK3"),
	DEFINE_RES_IRQ_NAMED(MT6377_IRQ_VBUCK4_OC, "VBUCK4"),
	DEFINE_RES_IRQ_NAMED(MT6377_IRQ_VBUCK5_OC, "VBUCK5"),
	DEFINE_RES_IRQ_NAMED(MT6377_IRQ_VBUCK6_OC, "VBUCK6"),
	DEFINE_RES_IRQ_NAMED(MT6377_IRQ_VS1_OC, "VS1"),
	DEFINE_RES_IRQ_NAMED(MT6377_IRQ_VS2_OC, "VS2"),
	DEFINE_RES_IRQ_NAMED(MT6377_IRQ_VEMC_OC, "VEMC"),
	DEFINE_RES_IRQ_NAMED(MT6377_IRQ_VUFS_OC, "VUFS"),
	DEFINE_RES_IRQ_NAMED(MT6377_IRQ_VMCH_OC, "VMCH_EINT_HIGH"),
	DEFINE_RES_IRQ_NAMED(MT6377_IRQ_VMCH_OC, "VMCH_EINT_LOW"),
	DEFINE_RES_IRQ_NAMED(MT6377_IRQ_VMC_OC, "VMC"),
	DEFINE_RES_IRQ_NAMED(MT6377_IRQ_VUSB_OC, "VUSB"),
	DEFINE_RES_IRQ_NAMED(MT6377_IRQ_VIO18_OC, "VIO18"),
	DEFINE_RES_IRQ_NAMED(MT6377_IRQ_VIO28_OC, "VIO28"),
};

static const struct resource mt6377_gauge_resources[] = {
	/* Same hardware interrupts the vendor 5.15 gauge used. */
	DEFINE_RES_IRQ_NAMED(MT6377_IRQ_FG_BAT_H, "COULOMB_H"),
	DEFINE_RES_IRQ_NAMED(MT6377_IRQ_FG_BAT_L, "COULOMB_L"),
	DEFINE_RES_IRQ_NAMED(MT6377_IRQ_BAT2_H, "VBAT_H"),
	DEFINE_RES_IRQ_NAMED(MT6377_IRQ_BAT2_L, "VBAT_L"),
	DEFINE_RES_IRQ_NAMED(MT6377_IRQ_NAG_C_DLTV, "NAFG"),
	DEFINE_RES_IRQ_NAMED(MT6377_IRQ_BATON_BAT_OUT, "BAT_OUT"),
	DEFINE_RES_IRQ_NAMED(MT6377_IRQ_FG_ZCV, "ZCV"),
	DEFINE_RES_IRQ_NAMED(MT6377_IRQ_FG_N_CHARGE_L, "FG_N_CHARGE_L"),
	DEFINE_RES_IRQ_NAMED(MT6377_IRQ_FG_IAVG_H, "FG_IAVG_H"),
	DEFINE_RES_IRQ_NAMED(MT6377_IRQ_FG_IAVG_L, "FG_IAVG_L"),
	DEFINE_RES_IRQ_NAMED(MT6377_IRQ_BAT_TEMP_H, "BAT_TMP_H"),
	DEFINE_RES_IRQ_NAMED(MT6377_IRQ_BAT_TEMP_L, "BAT_TMP_L"),
};

static const struct mfd_cell mt6377_devs[] = {
	{
		.name = "mt6377-regulator",
		.num_resources = ARRAY_SIZE(mt6377_regulators_resources),
		.resources = mt6377_regulators_resources,
	}, {
		.name = "mtk-pmic-keys",
		.of_compatible = "mediatek,mt6377-keys",
		.num_resources = ARRAY_SIZE(mt6377_keys_resources),
		.resources = mt6377_keys_resources,
	}, {
		.name = "mt6377-rtc",
		.of_compatible = "mediatek,mt6377-rtc",
		.num_resources = ARRAY_SIZE(mt6377_rtc_resources),
		.resources = mt6377_rtc_resources,
	}, {
		.name = "mt6377-consys",
		.of_compatible = "mediatek,mt6377-consys",
	}, {
		.name = "mt6377-auxadc",
		.of_compatible = "mediatek,mt6377-auxadc",
	}, {
		.name = "mt6377-sound",
		.of_compatible = "mediatek,mt6377-sound",
	}, {
		.name = "mt6377-gauge",
		.of_compatible = "mediatek,mt6377-gauge",
		.num_resources = ARRAY_SIZE(mt6377_gauge_resources),
		.resources = mt6377_gauge_resources,
	},
};

static void mt6377_irq_lock(struct irq_data *data)
{
	struct mt6377_spmi_core *core = irq_data_get_irq_chip_data(data);

	mutex_lock(&core->irqlock);
}

static void mt6377_irq_sync_wake(struct mt6377_spmi_core *core)
{
	bool want = core->wake_count > 0;

	if (core->irq > 0 && want != core->wake_armed &&
	    !irq_set_irq_wake(core->irq, want))
		core->wake_armed = want;
}

static int mt6377_irq_set_wake(struct irq_data *data, unsigned int on)
{
	struct mt6377_spmi_core *core = irq_data_get_irq_chip_data(data);

	core->wake_count += on ? 1 : -1;
	return 0;
}

static void mt6377_irq_sync_unlock(struct irq_data *data)
{
	struct mt6377_spmi_core *core = irq_data_get_irq_chip_data(data);
	unsigned int i, j, en_reg, mask;
	int hwirq;

	mt6377_irq_sync_wake(core);

	for (i = 0; i < ARRAY_SIZE(mt6377_ints); i++) {
		const struct mt6377_irq_top *top = &mt6377_ints[i];

		for (j = 0; j < top->num_int_regs; j++) {
			unsigned int bit, val = 0;
			bool dirty = false;

			for (bit = 0; bit < MTK_SPMI_PMIC_REG_WIDTH; bit++) {
				hwirq = top->hwirq_base +
					j * MTK_SPMI_PMIC_REG_WIDTH + bit;
				if (hwirq >= MT6377_IRQ_NR)
					break;
				if (core->enable_hwirq[hwirq])
					val |= BIT(bit);
				if (core->enable_hwirq[hwirq] != core->cache_hwirq[hwirq]) {
					core->cache_hwirq[hwirq] = core->enable_hwirq[hwirq];
					dirty = true;
				}
			}
			if (dirty) {
				en_reg = top->en_reg + top->en_reg_shift * j;
				mask = GENMASK(MTK_SPMI_PMIC_REG_WIDTH - 1, 0);
				regmap_update_bits(core->regmap, en_reg, mask, val);
			}
		}
	}

	mutex_unlock(&core->irqlock);
}

static void mt6377_irq_enable(struct irq_data *data)
{
	struct mt6377_spmi_core *core = irq_data_get_irq_chip_data(data);

	core->enable_hwirq[irqd_to_hwirq(data)] = true;
}

static void mt6377_irq_disable(struct irq_data *data)
{
	struct mt6377_spmi_core *core = irq_data_get_irq_chip_data(data);

	core->enable_hwirq[irqd_to_hwirq(data)] = false;
}

static struct irq_chip mt6377_irq_chip = {
	.name			= "mt6377-irq",
	.irq_bus_lock		= mt6377_irq_lock,
	.irq_bus_sync_unlock	= mt6377_irq_sync_unlock,
	.irq_enable		= mt6377_irq_enable,
	.irq_disable		= mt6377_irq_disable,
	.irq_set_wake		= mt6377_irq_set_wake,
};

static void mt6377_irq_sp_handler(struct mt6377_spmi_core *core,
				  unsigned int group)
{
	const struct mt6377_irq_top *top = &mt6377_ints[group];
	unsigned int i, sta_reg, irq_status = 0, virq;
	unsigned long status;
	int ret, bit, hwirq;

	for (i = 0; i < top->num_int_regs; i++) {
		sta_reg = top->sta_reg + top->sta_reg_shift * i;
		ret = regmap_read(core->regmap, sta_reg, &irq_status);
		if (ret || !irq_status)
			continue;

		status = irq_status;
		for_each_set_bit(bit, &status, MTK_SPMI_PMIC_REG_WIDTH) {
			hwirq = top->hwirq_base +
				MTK_SPMI_PMIC_REG_WIDTH * i + bit;
			virq = irq_find_mapping(core->irq_domain, hwirq);
			if (virq)
				handle_nested_irq(virq);
		}
		regmap_write(core->regmap, sta_reg, irq_status);
	}
}

static irqreturn_t mt6377_irq_handler(int irq, void *data)
{
	struct mt6377_spmi_core *core = data;
	unsigned int i, top_irq_status = 0;
	int ret;

	ret = regmap_read(core->regmap, MT6377_TOP_INT_STATUS1, &top_irq_status);
	if (ret)
		return IRQ_NONE;

	for (i = 0; i < ARRAY_SIZE(mt6377_ints); i++) {
		if (top_irq_status & BIT(mt6377_ints[i].top_offset))
			mt6377_irq_sp_handler(core, i);
	}

	regmap_write(core->regmap, RCS_INT_DONE, 1);

	return IRQ_HANDLED;
}

static int mt6377_irq_domain_map(struct irq_domain *d, unsigned int irq,
				 irq_hw_number_t hw)
{
	struct mt6377_spmi_core *core = d->host_data;

	irq_set_chip_data(irq, core);
	irq_set_chip_and_handler(irq, &mt6377_irq_chip, handle_level_irq);
	irq_set_nested_thread(irq, 1);
	irq_set_noprobe(irq);

	return 0;
}

static const struct irq_domain_ops mt6377_irq_domain_ops = {
	.map	= mt6377_irq_domain_map,
	.xlate	= irq_domain_xlate_twocell,
};

static int mt6377_irq_init(struct mt6377_spmi_core *core)
{
	unsigned int i, j, en_reg, sta_reg;
	int ret;

	mutex_init(&core->irqlock);
	core->enable_hwirq = devm_kcalloc(core->dev, MT6377_IRQ_NR,
					  sizeof(bool), GFP_KERNEL);
	core->cache_hwirq = devm_kcalloc(core->dev, MT6377_IRQ_NR,
					 sizeof(bool), GFP_KERNEL);
	if (!core->enable_hwirq || !core->cache_hwirq)
		return -ENOMEM;

	for (i = 0; i < ARRAY_SIZE(mt6377_ints); i++) {
		for (j = 0; j < mt6377_ints[i].num_int_regs; j++) {
			en_reg = mt6377_ints[i].en_reg +
				 mt6377_ints[i].en_reg_shift * j;
			sta_reg = mt6377_ints[i].sta_reg +
				  mt6377_ints[i].sta_reg_shift * j;
			regmap_write(core->regmap, en_reg, 0);
			regmap_write(core->regmap, sta_reg, 0xff);
		}
	}
	regmap_write(core->regmap, RCS_INT_DONE, 1);

	core->irq_domain = irq_domain_create_linear(dev_fwnode(core->dev),
						    MT6377_IRQ_NR,
						    &mt6377_irq_domain_ops,
						    core);
	if (!core->irq_domain)
		return -ENODEV;

	if (core->irq > 0) {
		ret = devm_request_threaded_irq(core->dev, core->irq, NULL,
						mt6377_irq_handler,
						IRQF_ONESHOT,
						mt6377_irq_chip.name, core);
		if (ret)
			dev_warn(core->dev, "Failed to request PMIC IRQ %d: %d\n",
				 core->irq, ret);
	}

	return 0;
}

static const struct regmap_config mt6377_spmi_regmap_config = {
	.reg_bits = 16,
	.val_bits = 8,
	.max_register = 0x26ff,	/* audio codec, ZCD and accdet go up to 0x26d1 */
	.max_raw_read = 4,
	.max_raw_write = 4,
	.fast_io = true,
};

static int mt6377_spmi_probe(struct spmi_device *sdev)
{
	struct mt6377_spmi_core *core;
	unsigned int id = 0;
	int ret;

	core = devm_kzalloc(&sdev->dev, sizeof(*core), GFP_KERNEL);
	if (!core)
		return -ENOMEM;

	core->sdev = sdev;
	core->dev = &sdev->dev;
	core->regmap = devm_regmap_init_spmi_ext(sdev, &mt6377_spmi_regmap_config);
	if (IS_ERR(core->regmap))
		return PTR_ERR(core->regmap);

	ret = regmap_read(core->regmap, PMIC_SWCID, &id);
	if (ret) {
		dev_err(&sdev->dev, "Failed to read MT6377 chip ID: %d\n", ret);
		return ret;
	}
	core->chip_id = id;

	core->irq = of_irq_get(sdev->dev.of_node, 0);
	ret = mt6377_irq_init(core);
	if (ret) {
		dev_err(&sdev->dev, "MT6377 IRQ init failed: %d\n", ret);
		return ret;
	}

	ret = devm_mfd_add_devices(&sdev->dev, PLATFORM_DEVID_NONE,
				   mt6377_devs, ARRAY_SIZE(mt6377_devs),
				   NULL, 0, core->irq_domain);
	if (ret) {
		irq_domain_remove(core->irq_domain);
		return ret;
	}

	dev_set_drvdata(&sdev->dev, core);
	device_init_wakeup(&sdev->dev, true);
	dev_info(&sdev->dev, "MT6377 SPMI PMIC probed (SWCID=0x%02x)\n",
		 core->chip_id);

	return 0;
}

static void mt6377_spmi_remove(struct spmi_device *sdev)
{
	struct mt6377_spmi_core *core = dev_get_drvdata(&sdev->dev);

	if (core && core->irq_domain)
		irq_domain_remove(core->irq_domain);
}

static const struct of_device_id mt6377_spmi_of_match[] = {
	{ .compatible = "mediatek,mt6377" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mt6377_spmi_of_match);

static struct spmi_driver mt6377_spmi_driver = {
	.driver = {
		.name = "mt6377-spmi",
		.of_match_table = mt6377_spmi_of_match,
	},
	.probe = mt6377_spmi_probe,
	.remove = mt6377_spmi_remove,
};
module_spmi_driver(mt6377_spmi_driver);

MODULE_DESCRIPTION("MediaTek MT6377 SPMI PMIC MFD Core Driver");
MODULE_LICENSE("GPL");
