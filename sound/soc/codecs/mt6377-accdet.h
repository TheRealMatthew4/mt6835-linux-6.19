/* SPDX-License-Identifier: GPL-2.0 */
/*
 * MediaTek MT6377 PMIC headset jack detection
 * Ported from Haipeng Lin (jimmielin / xt2575-mainline).
 */

#ifndef _MT6377_ACCDET_H_
#define _MT6377_ACCDET_H_

#include <linux/bits.h>

struct platform_device;
struct regmap;
struct regulator;
struct snd_soc_jack;
struct mt6377_accdet;

#ifndef RG_ACCDET_CK_PDN
#define RG_ACCDET_CK_PDN			BIT(0)
#endif
#ifndef RG_ACCDET_RST
#define RG_ACCDET_RST				BIT(1)
#endif
#ifndef RG_INT_STATUS_ACCDET_EINT0
#define RG_INT_STATUS_ACCDET_EINT0		BIT(2)
#endif
#ifndef RG_INT_STATUS_ACCDET
#define RG_INT_STATUS_ACCDET			BIT(1)
#endif
#ifndef RG_AUDMICBIAS1LOWPEN
#define RG_AUDMICBIAS1LOWPEN			BIT(2)
#endif
#ifndef RG_AUDACCDETVIN1PULLLOW
#define RG_AUDACCDETVIN1PULLLOW			BIT(2)
#endif
#ifndef RG_AUDACCDETMICBIAS1PULLLOW
#define RG_AUDACCDETMICBIAS1PULLLOW		BIT(1)
#endif
#ifndef RG_AUDACCDETMICBIAS0PULLLOW
#define RG_AUDACCDETMICBIAS0PULLLOW		BIT(0)
#endif
#ifndef RG_EINT0HIRENB
#define RG_EINT0HIRENB				BIT(4)
#endif
#ifndef RG_EINT0CONFIGACCDET
#define RG_EINT0CONFIGACCDET			BIT(3)
#endif
#ifndef RG_ANALOGFDEN
#define RG_ANALOGFDEN				BIT(4)
#endif
#ifndef RG_EINT0EN
#define RG_EINT0EN				BIT(2)
#endif
#ifndef RG_ACCDETSPARE_EINT_CUR_MASK_SFT
#define RG_ACCDETSPARE_EINT_CUR_MASK_SFT	GENMASK(1, 0)
#endif
#ifndef RG_ACCDETSPARE_ACC_MODE_MASK_SFT
#define RG_ACCDETSPARE_ACC_MODE_MASK_SFT	GENMASK(4, 3)
#endif
#ifndef RG_ACCDETSPARE_ESD_SW
#define RG_ACCDETSPARE_ESD_SW			BIT(0)
#endif

#ifndef ACCDET_EINT0_INVERTER_SW_EN
#define ACCDET_EINT0_INVERTER_SW_EN		BIT(6)
#endif
#ifndef ACCDET_SEQ_INIT
#define ACCDET_SEQ_INIT				BIT(1)
#endif
#ifndef ACCDET_SW_EN
#define ACCDET_SW_EN				BIT(0)
#endif
#ifndef ACCDET_EINT_M_DETECT_EN
#define ACCDET_EINT_M_DETECT_EN			BIT(4)
#endif
#ifndef ACCDET_EINT0_M_SW_EN
#define ACCDET_EINT0_M_SW_EN			BIT(2)
#endif
#ifndef ACCDET_EINT_CTURBO_PWM_EN
#define ACCDET_EINT_CTURBO_PWM_EN		BIT(6)
#endif
#ifndef ACCDET_EINT_CMPMEN_PWM_EN
#define ACCDET_EINT_CMPMEN_PWM_EN		BIT(5)
#endif
#ifndef ACCDET_MBIAS_PWM_EN
#define ACCDET_MBIAS_PWM_EN			BIT(2)
#endif
#ifndef ACCDET_VTH_PWM_EN
#define ACCDET_VTH_PWM_EN			BIT(1)
#endif
#ifndef ACCDET_CMP_PWM_EN
#define ACCDET_CMP_PWM_EN			BIT(0)
#endif

#ifndef MT6377_ACCDET_PWM_WIDTH
#define MT6377_ACCDET_PWM_WIDTH			0x268e
#endif
#ifndef MT6377_ACCDET_PWM_THRESH
#define MT6377_ACCDET_PWM_THRESH		0x2690
#endif
#ifndef ACCDET_FALL_DELAY
#define ACCDET_FALL_DELAY			BIT(7)
#endif
#ifndef ACCDET_RISE_DELAY_H_MASK_SFT
#define ACCDET_RISE_DELAY_H_MASK_SFT		GENMASK(6, 0)
#endif
#ifndef ACCDET_EINT_CMPMEN_PWM_WIDTH_SFT
#define ACCDET_EINT_CMPMEN_PWM_WIDTH_SFT	4
#endif
#ifndef ACCDET_EINT_CMPMEN_PWM_THRESH_SFT
#define ACCDET_EINT_CMPMEN_PWM_THRESH_SFT	0
#endif

#ifndef MT6377_ACCDET_DEBOUNCE0
#define MT6377_ACCDET_DEBOUNCE0			0x2697
#endif
#ifndef MT6377_ACCDET_DEBOUNCE1
#define MT6377_ACCDET_DEBOUNCE1			0x2699
#endif
#ifndef MT6377_ACCDET_DEBOUNCE3
#define MT6377_ACCDET_DEBOUNCE3			0x269d
#endif
#ifndef MT6377_ACCDET_AUXADC_TIME_DIG
#define MT6377_ACCDET_AUXADC_TIME_DIG		0x269f
#endif

#ifndef ACCDET_EINT_DEBOUNCE1_MASK_SFT
#define ACCDET_EINT_DEBOUNCE1_MASK_SFT		GENMASK(7, 4)
#endif
#ifndef ACCDET_EINT_DEBOUNCE0_MASK_SFT
#define ACCDET_EINT_DEBOUNCE0_MASK_SFT		GENMASK(3, 0)
#endif
#ifndef ACCDET_EINT_DEBOUNCE3_MASK_SFT
#define ACCDET_EINT_DEBOUNCE3_MASK_SFT		GENMASK(7, 4)
#endif
#ifndef ACCDET_EINT_INVERTER_DEBOUNCE_MASK_SFT
#define ACCDET_EINT_INVERTER_DEBOUNCE_MASK_SFT	GENMASK(3, 0)
#endif

#ifndef ACCDET_EINT1_IRQ
#define ACCDET_EINT1_IRQ			BIT(3)
#endif
#ifndef ACCDET_EINT0_IRQ
#define ACCDET_EINT0_IRQ			BIT(2)
#endif
#ifndef ACCDET_IRQ
#define ACCDET_IRQ				BIT(0)
#endif
#ifndef ACCDET_EINT0_IRQ_CLR
#define ACCDET_EINT0_IRQ_CLR			BIT(2)
#endif
#ifndef ACCDET_IRQ_CLR
#define ACCDET_IRQ_CLR				BIT(0)
#endif

#ifndef ACCDET_EINT0_CEN_STABLE
#define ACCDET_EINT0_CEN_STABLE			BIT(5)
#endif
#ifndef ACCDET_EINT0_CMPMEN_STABLE
#define ACCDET_EINT0_CMPMEN_STABLE		BIT(3)
#endif
#ifndef ACCDET_EINT0_CMPEN_STABLE
#define ACCDET_EINT0_CMPEN_STABLE		BIT(2)
#endif
#ifndef ACCDET_EINT0_EN_STABLE
#define ACCDET_EINT0_EN_STABLE			BIT(1)
#endif
#ifndef ACCDET_DA_STABLE
#define ACCDET_DA_STABLE			BIT(0)
#endif
#ifndef ACCDET_EINT_HWMODE_EN
#define ACCDET_EINT_HWMODE_EN			BIT(0)
#endif
#ifndef ACCDET_MEM_IN_MASK_SFT
#define ACCDET_MEM_IN_MASK_SFT			GENMASK(7, 6)
#endif
#ifndef ACCDET_EINT0_MEM_IN_MASK_SFT
#define ACCDET_EINT0_MEM_IN_MASK_SFT		GENMASK(7, 6)
#endif

struct mt6377_accdet *mt6377_accdet_probe(struct platform_device *pdev,
					  struct regmap *regmap,
					  struct regulator *vaud28);
int mt6377_accdet_set_jack(struct mt6377_accdet *accdet,
			   struct snd_soc_jack *jack);

#endif /* _MT6377_ACCDET_H_ */
