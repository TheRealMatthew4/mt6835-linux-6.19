// SPDX-License-Identifier: GPL-2.0
//
// MediaTek MT6377 PMIC headset jack detection
//
// Based on MediaTek's MT6377 and MT6359 accessory detection drivers,
// Copyright (c) 2021-2022 MediaTek Inc.
// Ported from Haipeng Lin (jimmielin / xt2575-mainline).

#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/iio/consumer.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <sound/jack.h>
#include <sound/soc.h>

#include "mt6377.h"
#include "mt6377-accdet.h"

#define ACCDET_PWM_WIDTH		0x500
#define ACCDET_PWM_THRESH		0x500
#define ACCDET_RISE_DELAY		0x1f0

#define ACCDET_DEBOUNCE0		0x800
#define ACCDET_DEBOUNCE1		0x800
#define ACCDET_DEBOUNCE3		0x20
#define ACCDET_DEBOUNCE0_HEADSET	0x400

#define ACCDET_AUXADC_TIME		0x44

#define ACCDET_EINT_PWM_WIDTH		4
#define ACCDET_EINT_PWM_THRESH		1
#define ACCDET_EINT_DEBOUNCE0		5
#define ACCDET_EINT_DEBOUNCE1		3
#define ACCDET_EINT_DEBOUNCE3		5
#define ACCDET_EINT_DEBOUNCE3_HEADSET	1
#define ACCDET_EINT_INVERTER_DEBOUNCE	0xe

#define ACCDET_EINT_COMP_VTH		2
#define ACCDET_MICBIAS1_VREF		7
#define ACCDET_EINT0_PLUG_OUT		3

#define ACCDET_AB_00			0
#define ACCDET_AB_01			1
#define ACCDET_AB_11			3

#define ACCDET_KEY_MID_MAX_MV		80
#define ACCDET_KEY_UP_MAX_MV		220
#define ACCDET_KEY_DOWN_MAX_MV		400

#define ACCDET_AUXADC_BITS		12
#define ACCDET_AUXADC_FULL_MV		1840

#define ACCDET_KEY_SETTLE_US		10000
#define ACCDET_IRQ_CLR_TIMEOUT_US	1000

#define MT6377_ACCDET_JACK_MASK		(SND_JACK_HEADSET | SND_JACK_BTN_0 | \
					 SND_JACK_BTN_1 | SND_JACK_BTN_2)

enum mt6377_accdet_state {
	ACCDET_STATE_OPEN,
	ACCDET_STATE_MIC,
	ACCDET_STATE_HOOK,
};

struct mt6377_accdet {
	struct device *dev;
	struct regmap *regmap;
	struct iio_channel *adc;
	struct mutex lock;
	struct snd_soc_jack *jack;
	bool plugged;
	enum mt6377_accdet_state state;
	int jack_type;
	int btn_type;
};

static void mt6377_accdet_write16(struct mt6377_accdet *accdet,
				  unsigned int reg, unsigned int val)
{
	regmap_write(accdet->regmap, reg, val & 0xff);
	regmap_write(accdet->regmap, reg + 1, val >> 8);
}

static void mt6377_accdet_set_eint_debounce3(struct mt6377_accdet *accdet,
					     unsigned int val)
{
	regmap_update_bits(accdet->regmap, MT6377_ACCDET_CON28,
			   ACCDET_EINT_DEBOUNCE3_MASK_SFT,
			   FIELD_PREP(ACCDET_EINT_DEBOUNCE3_MASK_SFT, val));
}

static void mt6377_accdet_report(struct mt6377_accdet *accdet)
{
	if (accdet->jack)
		snd_soc_jack_report(accdet->jack,
				    accdet->jack_type | accdet->btn_type,
				    MT6377_ACCDET_JACK_MASK);
}

static void mt6377_accdet_clear_irq(struct mt6377_accdet *accdet,
				    unsigned int irq_bit, unsigned int clr_bit,
				    unsigned int status_bit)
{
	unsigned int val;
	int ret;

	regmap_set_bits(accdet->regmap, MT6377_ACCDET_CON34, clr_bit);
	ret = regmap_read_poll_timeout(accdet->regmap, MT6377_ACCDET_CON33,
				       val, !(val & irq_bit), 0,
				       ACCDET_IRQ_CLR_TIMEOUT_US);
	if (ret)
		dev_warn(accdet->dev, "interrupt 0x%x did not clear\n", irq_bit);
	regmap_clear_bits(accdet->regmap, MT6377_ACCDET_CON34, clr_bit);
	regmap_write(accdet->regmap, MT6377_AUD_TOP_INT_STATUS0, status_bit);
}

static void mt6377_accdet_restart(struct mt6377_accdet *accdet)
{
	struct regmap *map = accdet->regmap;

	regmap_set_bits(map, MT6377_ACCDET_CON2, ACCDET_SEQ_INIT);
	usleep_range(2000, 3000);
	regmap_clear_bits(map, MT6377_ACCDET_CON2, ACCDET_SEQ_INIT);
	usleep_range(1000, 1500);

	mt6377_accdet_write16(accdet, MT6377_ACCDET_DEBOUNCE0, ACCDET_DEBOUNCE0);
	mt6377_accdet_write16(accdet, MT6377_ACCDET_DEBOUNCE1, ACCDET_DEBOUNCE1);
	mt6377_accdet_write16(accdet, MT6377_ACCDET_DEBOUNCE3, ACCDET_DEBOUNCE3);
	mt6377_accdet_write16(accdet, MT6377_ACCDET_AUXADC_TIME_DIG,
			      ACCDET_AUXADC_TIME);
	regmap_update_bits(map, MT6377_ACCDET_CON27,
			   ACCDET_EINT_DEBOUNCE1_MASK_SFT,
			   FIELD_PREP(ACCDET_EINT_DEBOUNCE1_MASK_SFT,
				      ACCDET_EINT_DEBOUNCE1));
	regmap_write(map, MT6377_ACCDET_CON29,
		     FIELD_PREP(ACCDET_EINT_INVERTER_DEBOUNCE_MASK_SFT,
				ACCDET_EINT_INVERTER_DEBOUNCE));
}

static void mt6377_accdet_hw_init(struct mt6377_accdet *accdet)
{
	struct regmap *map = accdet->regmap;

	regmap_clear_bits(map, MT6377_AUD_TOP_CKPDN_CON0, RG_ACCDET_CK_PDN);

	mt6377_accdet_restart(accdet);
	regmap_update_bits(map, MT6377_ACCDET_CON27,
			   ACCDET_EINT_DEBOUNCE0_MASK_SFT,
			   FIELD_PREP(ACCDET_EINT_DEBOUNCE0_MASK_SFT,
				      ACCDET_EINT_DEBOUNCE0));
	mt6377_accdet_set_eint_debounce3(accdet, ACCDET_EINT_DEBOUNCE3);

	regmap_set_bits(map, MT6377_AUD_TOP_RST_CON0, RG_ACCDET_RST);
	regmap_clear_bits(map, MT6377_AUD_TOP_RST_CON0, RG_ACCDET_RST);

	regmap_set_bits(map, MT6377_AUDENC_ANA_CON22, RG_EINT0HIRENB);

	mt6377_accdet_write16(accdet, MT6377_ACCDET_PWM_WIDTH,
			      ACCDET_PWM_WIDTH - 1);
	mt6377_accdet_write16(accdet, MT6377_ACCDET_PWM_THRESH,
			      ACCDET_PWM_THRESH - 1);
	regmap_write(map, MT6377_ACCDET_CON10, ACCDET_RISE_DELAY & 0xff);
	regmap_write(map, MT6377_ACCDET_CON11,
		     ACCDET_FALL_DELAY |
		     FIELD_PREP(ACCDET_RISE_DELAY_H_MASK_SFT,
				ACCDET_RISE_DELAY >> 8));

	regmap_update_bits(map, MT6377_AUDENC_ANA_CON19,
			   RG_AUDMICBIAS1VREF_MASK_SFT | RG_AUDMICBIAS1LOWPEN,
			   FIELD_PREP(RG_AUDMICBIAS1VREF_MASK_SFT,
				      ACCDET_MICBIAS1_VREF) |
			   RG_AUDMICBIAS1LOWPEN);

	regmap_set_bits(map, MT6377_AUDENC_ANA_CON21,
			RG_AUDACCDETVIN1PULLLOW | RG_AUDACCDETMICBIAS1PULLLOW |
			RG_AUDACCDETMICBIAS0PULLLOW);
	regmap_set_bits(map, MT6377_AUDENC_ANA_CON24, RG_ANALOGFDEN);
	regmap_set_bits(map, MT6377_AUDENC_ANA_CON32,
			RG_ACCDETSPARE_ACC_MODE_MASK_SFT);

	regmap_set_bits(map, MT6377_AUDENC_ANA_CON25, RG_EINT0EN);
	regmap_set_bits(map, MT6377_AUDENC_ANA_CON31,
			RG_ACCDETSPARE_EINT_CUR_MASK_SFT);
	regmap_update_bits(map, MT6377_AUDENC_ANA_CON23,
			   RG_EINTCOMPVTH_MASK_SFT,
			   FIELD_PREP(RG_EINTCOMPVTH_MASK_SFT,
				      ACCDET_EINT_COMP_VTH));

	regmap_write(map, MT6377_ACCDET_CON12,
		     ACCDET_EINT_PWM_WIDTH << ACCDET_EINT_CMPMEN_PWM_WIDTH_SFT |
		     ACCDET_EINT_PWM_THRESH << ACCDET_EINT_CMPMEN_PWM_THRESH_SFT);
	regmap_write(map, MT6377_ACCDET_CON35,
		     ACCDET_EINT0_CEN_STABLE | ACCDET_EINT0_CMPMEN_STABLE |
		     ACCDET_EINT0_CMPEN_STABLE | ACCDET_EINT0_EN_STABLE |
		     ACCDET_DA_STABLE);
	regmap_clear_bits(map, MT6377_ACCDET_CON3, ACCDET_EINT_M_DETECT_EN);
	regmap_write(map, MT6377_ACCDET_CON38, ACCDET_EINT_HWMODE_EN);
	regmap_write(map, MT6377_ACCDET_CON4,
		     ACCDET_EINT_CTURBO_PWM_EN | ACCDET_EINT_CMPMEN_PWM_EN |
		     ACCDET_MBIAS_PWM_EN | ACCDET_VTH_PWM_EN |
		     ACCDET_CMP_PWM_EN);
	regmap_set_bits(map, MT6377_ACCDET_CON2, ACCDET_EINT0_INVERTER_SW_EN);
}

static void mt6377_accdet_plug_in(struct mt6377_accdet *accdet)
{
	struct regmap *map = accdet->regmap;

	regmap_clear_bits(map, MT6377_ACCDET_CON2, ACCDET_EINT0_INVERTER_SW_EN);
	regmap_clear_bits(map, MT6377_ACCDET_CON35, ACCDET_EINT0_CEN_STABLE);
	regmap_clear_bits(map, MT6377_AUDENC_ANA_CON32, RG_ACCDETSPARE_ESD_SW);
	regmap_set_bits(map, MT6377_AUDENC_ANA_CON22, RG_EINT0CONFIGACCDET);

	mt6377_accdet_clear_irq(accdet, ACCDET_EINT0_IRQ, ACCDET_EINT0_IRQ_CLR,
				RG_INT_STATUS_ACCDET_EINT0);

	accdet->plugged = true;
	accdet->state = ACCDET_STATE_OPEN;

	mt6377_accdet_restart(accdet);
	regmap_set_bits(map, MT6377_ACCDET_CON2, ACCDET_SW_EN);
}

static void mt6377_accdet_plug_out(struct mt6377_accdet *accdet)
{
	struct regmap *map = accdet->regmap;

	regmap_update_bits(map, MT6377_ACCDET_CON27,
			   ACCDET_EINT_DEBOUNCE0_MASK_SFT,
			   FIELD_PREP(ACCDET_EINT_DEBOUNCE0_MASK_SFT,
				      ACCDET_EINT_DEBOUNCE0));
	mt6377_accdet_clear_irq(accdet, ACCDET_EINT0_IRQ, ACCDET_EINT0_IRQ_CLR,
				RG_INT_STATUS_ACCDET_EINT0);

	accdet->plugged = false;

	mt6377_accdet_write16(accdet, MT6377_ACCDET_DEBOUNCE3, ACCDET_DEBOUNCE3);
	regmap_clear_bits(map, MT6377_ACCDET_CON2, ACCDET_SW_EN);
	regmap_set_bits(map, MT6377_ACCDET_CON34, ACCDET_IRQ_CLR);
	usleep_range(200, 300);
	mt6377_accdet_clear_irq(accdet, ACCDET_IRQ, ACCDET_IRQ_CLR,
				RG_INT_STATUS_ACCDET);
	mt6377_accdet_write16(accdet, MT6377_ACCDET_DEBOUNCE0, ACCDET_DEBOUNCE0);
	mt6377_accdet_write16(accdet, MT6377_ACCDET_DEBOUNCE1, ACCDET_DEBOUNCE1);
	mt6377_accdet_write16(accdet, MT6377_ACCDET_DEBOUNCE3, ACCDET_DEBOUNCE3);

	accdet->state = ACCDET_STATE_OPEN;
	accdet->jack_type = 0;
	accdet->btn_type = 0;
	mt6377_accdet_report(accdet);

	regmap_set_bits(map, MT6377_AUDENC_ANA_CON32, RG_ACCDETSPARE_ESD_SW);
	regmap_clear_bits(map, MT6377_AUDENC_ANA_CON22, RG_EINT0CONFIGACCDET);
	regmap_set_bits(map, MT6377_AUDENC_ANA_CON22, RG_EINT0HIRENB);
	regmap_clear_bits(map, MT6377_ACCDET_CON3, ACCDET_EINT0_M_SW_EN);
	regmap_set_bits(map, MT6377_ACCDET_CON35, ACCDET_EINT0_CEN_STABLE);
	regmap_set_bits(map, MT6377_ACCDET_CON2, ACCDET_EINT0_INVERTER_SW_EN);
}

static irqreturn_t mt6377_accdet_eint_irq(int irq, void *data)
{
	struct mt6377_accdet *accdet = data;
	unsigned int val;

	guard(mutex)(&accdet->lock);

	regmap_read(accdet->regmap, MT6377_ACCDET_CON33, &val);
	if (!(val & ACCDET_EINT0_IRQ))
		return IRQ_NONE;

	regmap_read(accdet->regmap, MT6377_ACCDET_CON48, &val);
	if (FIELD_GET(ACCDET_EINT0_MEM_IN_MASK_SFT, val) == ACCDET_EINT0_PLUG_OUT)
		mt6377_accdet_plug_out(accdet);
	else
		mt6377_accdet_plug_in(accdet);

	return IRQ_HANDLED;
}

/* Ring voltage in mV, or a negative error code */
static int mt6377_accdet_read_mv(struct mt6377_accdet *accdet)
{
	int raw, ret;

	/* Lazy lookup for out-of-tree mtk-spmi-pmic-adc.ko loaded after boot */
	if (!accdet->adc) {
		struct iio_channel *adc = devm_iio_channel_get(accdet->dev, "accdet");

		if (!IS_ERR(adc))
			accdet->adc = adc;
	}

	if (!accdet->adc)
		return -ENODEV;

	ret = iio_read_channel_raw(accdet->adc, &raw);
	if (ret < 0) {
		dev_warn_ratelimited(accdet->dev,
				     "cannot read the ring voltage: %d\n", ret);
		return ret;
	}

	return (raw * ACCDET_AUXADC_FULL_MV) >> ACCDET_AUXADC_BITS;
}

static int mt6377_accdet_button(struct mt6377_accdet *accdet, int mv)
{
	unsigned int val;
	int btn;

	if (mv < 0 || mv >= ACCDET_KEY_DOWN_MAX_MV)
		return 0;

	if (mv < ACCDET_KEY_MID_MAX_MV)
		btn = SND_JACK_BTN_0;
	else if (mv < ACCDET_KEY_UP_MAX_MV)
		btn = SND_JACK_BTN_1;
	else
		btn = SND_JACK_BTN_2;

	fsleep(ACCDET_KEY_SETTLE_US);
	regmap_read(accdet->regmap, MT6377_ACCDET_CON33, &val);
	if (val & (ACCDET_EINT0_IRQ | ACCDET_EINT1_IRQ))
		return 0;

	return btn;
}

static void mt6377_accdet_headset_debounce(struct mt6377_accdet *accdet)
{
	mt6377_accdet_write16(accdet, MT6377_ACCDET_DEBOUNCE0,
			      ACCDET_DEBOUNCE0_HEADSET);
	mt6377_accdet_write16(accdet, MT6377_ACCDET_DEBOUNCE1,
			      ACCDET_DEBOUNCE1);
	mt6377_accdet_set_eint_debounce3(accdet, ACCDET_EINT_DEBOUNCE3_HEADSET);
}

static void mt6377_accdet_update(struct mt6377_accdet *accdet,
				 unsigned int ab, int mv)
{
	int jack_type = accdet->jack_type;
	int btn_type = accdet->btn_type;

	switch (accdet->state) {
	case ACCDET_STATE_OPEN:
		if (ab == ACCDET_AB_00) {
			accdet->state = ACCDET_STATE_HOOK;
			accdet->jack_type = SND_JACK_HEADPHONE;
			mt6377_accdet_set_eint_debounce3(accdet,
							 ACCDET_EINT_DEBOUNCE3);
		} else if (ab == ACCDET_AB_01) {
			accdet->state = ACCDET_STATE_MIC;
			accdet->jack_type = SND_JACK_HEADSET;
			mt6377_accdet_headset_debounce(accdet);
		}
		break;
	case ACCDET_STATE_MIC:
		if (ab == ACCDET_AB_00) {
			accdet->state = ACCDET_STATE_HOOK;
			accdet->btn_type = mt6377_accdet_button(accdet, mv);
		} else if (ab == ACCDET_AB_01) {
			mt6377_accdet_set_eint_debounce3(accdet,
							 ACCDET_EINT_DEBOUNCE3_HEADSET);
		} else if (ab == ACCDET_AB_11) {
			accdet->state = ACCDET_STATE_OPEN;
		}
		break;
	case ACCDET_STATE_HOOK:
		if (ab == ACCDET_AB_01) {
			accdet->state = ACCDET_STATE_MIC;
			accdet->jack_type = SND_JACK_HEADSET;
			accdet->btn_type = 0;
			mt6377_accdet_headset_debounce(accdet);
		} else if (ab == ACCDET_AB_11) {
			accdet->state = ACCDET_STATE_OPEN;
		}
		break;
	}

	if (accdet->jack_type != jack_type || accdet->btn_type != btn_type)
		mt6377_accdet_report(accdet);
}

static irqreturn_t mt6377_accdet_irq(int irq, void *data)
{
	struct mt6377_accdet *accdet = data;
	unsigned int val, ab;
	int mv = -ENODATA;

	guard(mutex)(&accdet->lock);

	regmap_read(accdet->regmap, MT6377_ACCDET_CON33, &val);
	if (!(val & ACCDET_IRQ))
		return IRQ_NONE;

	regmap_read(accdet->regmap, MT6377_ACCDET_CON46, &val);
	ab = FIELD_GET(ACCDET_MEM_IN_MASK_SFT, val);

	if (accdet->plugged && accdet->state == ACCDET_STATE_MIC &&
	    ab == ACCDET_AB_00)
		mv = mt6377_accdet_read_mv(accdet);

	mt6377_accdet_clear_irq(accdet, ACCDET_IRQ, ACCDET_IRQ_CLR,
				RG_INT_STATUS_ACCDET);

	if (accdet->plugged)
		mt6377_accdet_update(accdet, ab, mv);

	return IRQ_HANDLED;
}

int mt6377_accdet_set_jack(struct mt6377_accdet *accdet,
			   struct snd_soc_jack *jack)
{
	guard(mutex)(&accdet->lock);

	if (jack) {
		snd_jack_set_key(jack->jack, SND_JACK_BTN_0, KEY_PLAYPAUSE);
		snd_jack_set_key(jack->jack, SND_JACK_BTN_1, KEY_VOLUMEUP);
		snd_jack_set_key(jack->jack, SND_JACK_BTN_2, KEY_VOLUMEDOWN);
	}

	accdet->jack = jack;
	mt6377_accdet_report(accdet);

	return 0;
}

static void mt6377_accdet_put_supply(void *data)
{
	regulator_disable(data);
}

struct mt6377_accdet *mt6377_accdet_probe(struct platform_device *pdev,
					  struct regmap *regmap,
					  struct regulator *vaud28)
{
	struct device *dev = &pdev->dev;
	struct mt6377_accdet *accdet;
	int irq, eint_irq, ret;

	irq = platform_get_irq_byname_optional(pdev, "accdet");
	if (irq < 0 && irq != -ENXIO)
		return ERR_PTR(dev_err_probe(dev, irq,
					     "cannot get the accdet interrupt\n"));
	eint_irq = platform_get_irq_byname_optional(pdev, "accdet-eint0");
	if (eint_irq < 0 && eint_irq != -ENXIO)
		return ERR_PTR(dev_err_probe(dev, eint_irq,
					     "cannot get the accdet-eint0 interrupt\n"));
	if (irq < 0 || eint_irq < 0) {
		if (irq != eint_irq)
			dev_warn(dev, "jack detection needs both interrupts\n");
		return NULL;
	}

	accdet = devm_kzalloc(dev, sizeof(*accdet), GFP_KERNEL);
	if (!accdet)
		return ERR_PTR(-ENOMEM);

	accdet->dev = dev;
	accdet->regmap = regmap;

	ret = devm_mutex_init(dev, &accdet->lock);
	if (ret)
		return ERR_PTR(ret);

	/*
	 * Do not defer codec probe if mtk-spmi-pmic-adc.ko is loaded later:
	 * plug/unplug and 3/4-pole detection work without the ADC channel.
	 */
	accdet->adc = devm_iio_channel_get(dev, "accdet");
	if (IS_ERR(accdet->adc)) {
		ret = PTR_ERR(accdet->adc);
		if (ret != -ENODEV && ret != -EPROBE_DEFER)
			return ERR_PTR(dev_err_probe(dev, ret,
						     "cannot get the accdet ADC channel\n"));
		dev_info(dev, "accdet ADC channel unavailable at probe (%d); will retry on button press\n",
			 ret);
		accdet->adc = NULL;
	}

	if (vaud28) {
		ret = regulator_enable(vaud28);
		if (ret)
			return ERR_PTR(dev_err_probe(dev, ret, "cannot enable vaud28\n"));
		ret = devm_add_action_or_reset(dev, mt6377_accdet_put_supply, vaud28);
		if (ret)
			return ERR_PTR(ret);
	}

	mt6377_accdet_hw_init(accdet);

	ret = devm_request_threaded_irq(dev, irq, NULL, mt6377_accdet_irq,
					IRQF_ONESHOT, "mt6377-accdet", accdet);
	if (ret)
		return ERR_PTR(dev_err_probe(dev, ret,
					     "cannot request the accdet interrupt\n"));

	ret = devm_request_threaded_irq(dev, eint_irq, NULL,
					mt6377_accdet_eint_irq, IRQF_ONESHOT,
					"mt6377-accdet-eint0", accdet);
	if (ret)
		return ERR_PTR(dev_err_probe(dev, ret,
					     "cannot request the accdet-eint0 interrupt\n"));

	return accdet;
}
