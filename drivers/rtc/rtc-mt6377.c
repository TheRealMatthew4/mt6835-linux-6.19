// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6377 SPMI PMIC RTC Driver
 *
 * Register offsets, bitmasks, and base address (0x580) sourced from
 * MediaTek GPL mt6685-rtc.h / rtc-mt6685.c and stock dtbo_00 mt6377_rtc.
 */

#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeirq.h>
#include <linux/regmap.h>
#include <linux/rtc.h>

#define MT6377_RTC_DEFAULT_BASE		0x580

#define MT6377_RTC_BBPU			0x08
#define MT6377_RTC_BBPU_CBUSY		BIT(6)
#define MT6377_RTC_BBPU_RELOAD		BIT(5)
#define MT6377_RTC_BBPU_KEY		0x4300

#define MT6377_RTC_IRQ_STA		0x0a
#define MT6377_RTC_IRQ_STA_AL		BIT(0)

#define MT6377_RTC_IRQ_EN		0x0c
#define MT6377_RTC_IRQ_EN_AL		BIT(0)
#define MT6377_RTC_IRQ_EN_ONESHOT	BIT(2)
#define MT6377_RTC_IRQ_EN_ONESHOT_AL	(MT6377_RTC_IRQ_EN_ONESHOT | MT6377_RTC_IRQ_EN_AL)

#define MT6377_RTC_AL_MASK		0x10
#define MT6377_RTC_AL_MASK_DOW		BIT(4)

#define MT6377_RTC_TC_SEC		0x12
#define MT6377_RTC_AL_SEC		0x20
#define MT6377_RTC_WRTGR		0x42

#define MT6377_RTC_TC_SEC_MASK		0x3f
#define MT6377_RTC_TC_MIN_MASK		0x3f
#define MT6377_RTC_TC_HOU_MASK		0x1f
#define MT6377_RTC_TC_DOM_MASK		0x1f
#define MT6377_RTC_TC_MTH_MASK		0x0f
#define MT6377_RTC_TC_YEA_MASK		0x7f

#define MT6377_RTC_MIN_YEAR		1968
#define MT6377_RTC_BASE_YEAR		1900
#define MT6377_RTC_MIN_YEAR_OFFSET	(MT6377_RTC_MIN_YEAR - MT6377_RTC_BASE_YEAR)
#define MT6377_RTC_COUNT		7

/* SCK_TOP_CKPDN_CON0_L and its set/clear registers (from Haipeng Lin / xt2575-mainline) */
#define MT6377_SCK_TOP_CKPDN_CON0_L	0x514
#define MT6377_SCK_TOP_CKPDN_CON0_L_SET	0x515
#define MT6377_SCK_TOP_CKPDN_CON0_L_CLR	0x516
#define MT6377_SCK_TOP_CKPDN_32K	BIT(5)
#define MT6377_SCK_TOP_CKPDN_MCLK	BIT(4)

struct mt6377_rtc {
	struct rtc_device *rtc_dev;
	struct regmap *regmap;
	struct mutex lock;
	u32 addr_base;
	unsigned int ckpdn_gated;
	int irq;
};

/*
 * Ungate the RTC 32 kHz and main clocks around writes, and re-gate only
 * whichever were gated before (from Haipeng Lin / xt2575-mainline).
 */
static void mt6377_rtc_clk_ungate(struct mt6377_rtc *rtc)
{
	unsigned int val = 0;

	if (regmap_read(rtc->regmap, MT6377_SCK_TOP_CKPDN_CON0_L, &val))
		val = MT6377_SCK_TOP_CKPDN_32K | MT6377_SCK_TOP_CKPDN_MCLK;
	rtc->ckpdn_gated = val & (MT6377_SCK_TOP_CKPDN_32K | MT6377_SCK_TOP_CKPDN_MCLK);
	if (!rtc->ckpdn_gated)
		return;

	regmap_write(rtc->regmap, MT6377_SCK_TOP_CKPDN_CON0_L_CLR, rtc->ckpdn_gated);
	mdelay(1);
}

static void mt6377_rtc_clk_restore(struct mt6377_rtc *rtc)
{
	if (!rtc->ckpdn_gated)
		return;

	regmap_write(rtc->regmap, MT6377_SCK_TOP_CKPDN_CON0_L_SET, rtc->ckpdn_gated);
	mdelay(1);
}

static int mt6377_rtc_read16(struct mt6377_rtc *rtc, u32 offset, u16 *val)
{
	u8 buf[2];
	int ret;

	ret = regmap_bulk_read(rtc->regmap, rtc->addr_base + offset, buf, 2);
	if (ret)
		return ret;

	*val = buf[0] | ((u16)buf[1] << 8);
	return 0;
}

static int mt6377_rtc_write16(struct mt6377_rtc *rtc, u32 offset, u16 val)
{
	u8 buf[2] = { val & 0xff, (val >> 8) & 0xff };

	return regmap_bulk_write(rtc->regmap, rtc->addr_base + offset, buf, 2);
}

static int mt6377_rtc_write_trigger(struct mt6377_rtc *rtc)
{
	u16 bbpu = 0;
	int ret;

	ret = mt6377_rtc_write16(rtc, MT6377_RTC_WRTGR, 1);
	if (ret)
		return ret;

	return read_poll_timeout(mt6377_rtc_read16, ret,
				 ret || !(bbpu & MT6377_RTC_BBPU_CBUSY),
				 100, 1000000, false,
				 rtc, MT6377_RTC_BBPU, &bbpu);
}

static int mt6377_rtc_bulk_read(struct mt6377_rtc *rtc, u32 offset, u8 *buf, size_t len)
{
	size_t i;
	int ret;

	for (i = 0; i < len; i += 2) {
		ret = regmap_bulk_read(rtc->regmap, rtc->addr_base + offset + i,
				       buf + i, min_t(size_t, 2, len - i));
		if (ret)
			return ret;
	}
	return 0;
}

static int mt6377_rtc_bulk_write(struct mt6377_rtc *rtc, u32 offset, const u8 *buf, size_t len)
{
	size_t i;
	int ret;

	for (i = 0; i < len; i += 2) {
		ret = regmap_bulk_write(rtc->regmap, rtc->addr_base + offset + i,
					buf + i, min_t(size_t, 2, len - i));
		if (ret)
			return ret;
	}
	return 0;
}

static int mt6377_rtc_read_time(struct device *dev, struct rtc_time *tm)
{
	struct mt6377_rtc *rtc = dev_get_drvdata(dev);
	u8 buf[MT6377_RTC_COUNT * 2];
	u16 sec2;
	int ret;

	mutex_lock(&rtc->lock);
	do {
		ret = mt6377_rtc_bulk_read(rtc, MT6377_RTC_TC_SEC, buf, sizeof(buf));
		if (ret)
			goto out;

		tm->tm_sec  = buf[0] & MT6377_RTC_TC_SEC_MASK;
		tm->tm_min  = buf[2] & MT6377_RTC_TC_MIN_MASK;
		tm->tm_hour = buf[4] & MT6377_RTC_TC_HOU_MASK;
		tm->tm_mday = buf[6] & MT6377_RTC_TC_DOM_MASK;
		tm->tm_mon  = buf[10] & MT6377_RTC_TC_MTH_MASK;
		tm->tm_year = buf[12] & MT6377_RTC_TC_YEA_MASK;

		ret = mt6377_rtc_read16(rtc, MT6377_RTC_TC_SEC, &sec2);
		if (ret)
			goto out;
		sec2 &= MT6377_RTC_TC_SEC_MASK;
	} while (sec2 < tm->tm_sec);

	tm->tm_year += MT6377_RTC_MIN_YEAR_OFFSET;
	tm->tm_mon--;
out:
	mt6377_rtc_clk_restore(rtc);
	mutex_unlock(&rtc->lock);
	return ret;
}

static int mt6377_rtc_set_time(struct device *dev, struct rtc_time *tm)
{
	struct mt6377_rtc *rtc = dev_get_drvdata(dev);
	u8 buf[MT6377_RTC_COUNT * 2] = { };
	int ret;

	buf[0]  = tm->tm_sec & MT6377_RTC_TC_SEC_MASK;
	buf[2]  = tm->tm_min & MT6377_RTC_TC_MIN_MASK;
	buf[4]  = tm->tm_hour & MT6377_RTC_TC_HOU_MASK;
	buf[6]  = tm->tm_mday & MT6377_RTC_TC_DOM_MASK;
	buf[10] = (tm->tm_mon + 1) & MT6377_RTC_TC_MTH_MASK;
	buf[12] = (tm->tm_year - MT6377_RTC_MIN_YEAR_OFFSET) & MT6377_RTC_TC_YEA_MASK;

	mutex_lock(&rtc->lock);
	mt6377_rtc_clk_ungate(rtc);
	ret = mt6377_rtc_bulk_write(rtc, MT6377_RTC_TC_SEC, buf, sizeof(buf));
	if (!ret)
		ret = mt6377_rtc_write_trigger(rtc);
	mt6377_rtc_clk_restore(rtc);
	mutex_unlock(&rtc->lock);

	return ret;
}

static int mt6377_rtc_read_alarm(struct device *dev, struct rtc_wkalrm *alm)
{
	struct mt6377_rtc *rtc = dev_get_drvdata(dev);
	struct rtc_time *tm = &alm->time;
	u8 buf[MT6377_RTC_COUNT * 2];
	u16 irqen = 0;
	int ret;

	mutex_lock(&rtc->lock);
	ret = mt6377_rtc_read16(rtc, MT6377_RTC_IRQ_EN, &irqen);
	if (ret)
		goto out;
	ret = mt6377_rtc_bulk_read(rtc, MT6377_RTC_AL_SEC, buf, sizeof(buf));
	if (ret)
		goto out;

	alm->enabled = !!(irqen & MT6377_RTC_IRQ_EN_AL);
	alm->pending = 0;
	tm->tm_sec  = buf[0] & MT6377_RTC_TC_SEC_MASK;
	tm->tm_min  = buf[2] & MT6377_RTC_TC_MIN_MASK;
	tm->tm_hour = buf[4] & MT6377_RTC_TC_HOU_MASK;
	tm->tm_mday = buf[6] & MT6377_RTC_TC_DOM_MASK;
	tm->tm_mon  = (buf[10] & MT6377_RTC_TC_MTH_MASK) - 1;
	tm->tm_year = (buf[12] & MT6377_RTC_TC_YEA_MASK) + MT6377_RTC_MIN_YEAR_OFFSET;
out:
	mt6377_rtc_clk_restore(rtc);
	mutex_unlock(&rtc->lock);
	return ret;
}

static int mt6377_rtc_set_alarm(struct device *dev, struct rtc_wkalrm *alm)
{
	struct mt6377_rtc *rtc = dev_get_drvdata(dev);
	struct rtc_time *tm = &alm->time;
	u8 buf[MT6377_RTC_COUNT * 2];
	u16 irqen;
	int ret;

	mutex_lock(&rtc->lock);
	mt6377_rtc_clk_ungate(rtc);
	ret = mt6377_rtc_bulk_read(rtc, MT6377_RTC_AL_SEC, buf, sizeof(buf));
	if (ret)
		goto out;

	buf[0]  = (buf[0] & ~MT6377_RTC_TC_SEC_MASK) | (tm->tm_sec & MT6377_RTC_TC_SEC_MASK);
	buf[2]  = (buf[2] & ~MT6377_RTC_TC_MIN_MASK) | (tm->tm_min & MT6377_RTC_TC_MIN_MASK);
	buf[4]  = (buf[4] & ~MT6377_RTC_TC_HOU_MASK) | (tm->tm_hour & MT6377_RTC_TC_HOU_MASK);
	buf[6]  = (buf[6] & ~MT6377_RTC_TC_DOM_MASK) | (tm->tm_mday & MT6377_RTC_TC_DOM_MASK);
	buf[10] = (buf[10] & ~MT6377_RTC_TC_MTH_MASK) | ((tm->tm_mon + 1) & MT6377_RTC_TC_MTH_MASK);
	buf[12] = (buf[12] & ~MT6377_RTC_TC_YEA_MASK) |
		  ((tm->tm_year - MT6377_RTC_MIN_YEAR_OFFSET) & MT6377_RTC_TC_YEA_MASK);

	ret = mt6377_rtc_bulk_write(rtc, MT6377_RTC_AL_SEC, buf, sizeof(buf));
	if (ret)
		goto out;

	if (alm->enabled) {
		ret = mt6377_rtc_write16(rtc, MT6377_RTC_AL_MASK, MT6377_RTC_AL_MASK_DOW);
		if (ret)
			goto out;
		irqen = MT6377_RTC_IRQ_EN_ONESHOT_AL;
	} else {
		irqen = 0;
	}
	ret = mt6377_rtc_write16(rtc, MT6377_RTC_IRQ_EN, irqen);
	if (!ret)
		ret = mt6377_rtc_write_trigger(rtc);
out:
	mt6377_rtc_clk_restore(rtc);
	mutex_unlock(&rtc->lock);
	return ret;
}

static irqreturn_t mt6377_rtc_irq_handler(int irq, void *data)
{
	struct mt6377_rtc *rtc = data;
	u16 irqsta = 0, irqen = 0;

	if (mt6377_rtc_read16(rtc, MT6377_RTC_IRQ_STA, &irqsta))
		return IRQ_NONE;

	if (irqsta & MT6377_RTC_IRQ_STA_AL) {
		rtc_update_irq(rtc->rtc_dev, 1, RTC_IRQF | RTC_AF);
		mutex_lock(&rtc->lock);
		mt6377_rtc_clk_ungate(rtc);
		if (!mt6377_rtc_read16(rtc, MT6377_RTC_IRQ_EN, &irqen) &&
		    !mt6377_rtc_write16(rtc, MT6377_RTC_IRQ_EN,
					irqen & ~MT6377_RTC_IRQ_EN_AL))
			mt6377_rtc_write_trigger(rtc);
		mt6377_rtc_clk_restore(rtc);
		mutex_unlock(&rtc->lock);
		return IRQ_HANDLED;
	}

	return IRQ_NONE;
}

static const struct rtc_class_ops mt6377_rtc_ops = {
	.read_time  = mt6377_rtc_read_time,
	.set_time   = mt6377_rtc_set_time,
	.read_alarm = mt6377_rtc_read_alarm,
	.set_alarm  = mt6377_rtc_set_alarm,
};

static int mt6377_rtc_probe(struct platform_device *pdev)
{
	struct mt6377_rtc *rtc;
	int ret;

	rtc = devm_kzalloc(&pdev->dev, sizeof(*rtc), GFP_KERNEL);
	if (!rtc)
		return -ENOMEM;

	rtc->regmap = dev_get_regmap(pdev->dev.parent, NULL);
	if (!rtc->regmap)
		return -ENODEV;

	if (of_property_read_u32(pdev->dev.of_node, "base", &rtc->addr_base))
		rtc->addr_base = MT6377_RTC_DEFAULT_BASE;

	mutex_init(&rtc->lock);
	platform_set_drvdata(pdev, rtc);

	rtc->rtc_dev = devm_rtc_allocate_device(&pdev->dev);
	if (IS_ERR(rtc->rtc_dev))
		return PTR_ERR(rtc->rtc_dev);

	rtc->rtc_dev->ops = &mt6377_rtc_ops;
	rtc->rtc_dev->range_min = mktime64(1968, 1, 1, 0, 0, 0);
	rtc->rtc_dev->range_max = mktime64(2095, 12, 31, 23, 59, 59);

	rtc->irq = platform_get_irq_optional(pdev, 0);
	if (rtc->irq > 0) {
		ret = devm_request_threaded_irq(&pdev->dev, rtc->irq, NULL,
						mt6377_rtc_irq_handler,
						IRQF_ONESHOT, "mt6377-rtc", rtc);
		if (ret) {
			dev_warn(&pdev->dev, "Failed to request RTC IRQ: %d\n", ret);
		} else {
			devm_device_init_wakeup(&pdev->dev);
			ret = devm_pm_set_wake_irq(&pdev->dev, rtc->irq);
			if (ret)
				dev_warn(&pdev->dev, "RTC wake IRQ: %d\n", ret);
		}
	} else {
		clear_bit(RTC_FEATURE_ALARM, rtc->rtc_dev->features);
	}

	return devm_rtc_register_device(rtc->rtc_dev);
}

static const struct of_device_id mt6377_rtc_of_match[] = {
	{ .compatible = "mediatek,mt6377-rtc" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mt6377_rtc_of_match);

static struct platform_driver mt6377_rtc_driver = {
	.driver = {
		.name = "mt6377-rtc",
		.of_match_table = mt6377_rtc_of_match,
	},
	.probe = mt6377_rtc_probe,
};
module_platform_driver(mt6377_rtc_driver);

MODULE_DESCRIPTION("MediaTek MT6377 SPMI PMIC RTC Driver");
MODULE_LICENSE("GPL");
