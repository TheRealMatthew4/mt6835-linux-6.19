/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2022 MediaTek Inc.
 * Author: Chuan-Wen Chen <chuan-wen.chen@mediatek.com>
 *
 * Ported to mainline mtk-pm-domains from downstream GPL mtk-scpsys-mt6835.c
 * and verified against Motorola XT2617V (vegas) stock DTB.
 */

#ifndef __SOC_MEDIATEK_MT6835_PM_DOMAINS_H
#define __SOC_MEDIATEK_MT6835_PM_DOMAINS_H

#include "mtk-pm-domains.h"
#include <dt-bindings/power/mediatek,mt6835-power.h>

/* PWR_CON status ACK bits (MTK_SCPD_IS_PWR_CON_ON in downstream mtk-scpsys.c) */
#define MT6835_PWR_ACK					BIT(30)
#define MT6835_PWR_ACK_2ND				BIT(31)

/* Bus protection bit masks (from downstream mtk-scpsys-mt6835.c) */
#define MT6835_TOP_AXI_PROT_EN_INFRASYS_STA_1_MD	BIT(9)
#define MT6835_TOP_AXI_PROT_EN_EMISYS_STA_0_MD		(BIT(23) | BIT(24))
#define MT6835_TOP_AXI_PROT_EN_INFRASYS_STA_1_MD_2ND	BIT(21)
#define MT6835_TOP_AXI_PROT_EN_EMISYS_STA_0_MD_2ND	(BIT(16) | BIT(17))
#define MT6835_TOP_AXI_PROT_EN_MCU_STA_0_CONN		BIT(1)
#define MT6835_TOP_AXI_PROT_EN_INFRASYS_STA_1_CONN	BIT(12)
#define MT6835_TOP_AXI_PROT_EN_MCU_STA_0_CONN_2ND	BIT(0)
#define MT6835_TOP_AXI_PROT_EN_INFRASYS_STA_0_CONN	BIT(8)
#define MT6835_VLP_AXI_PROT_EN_UFS0			BIT(5)
#define MT6835_TOP_AXI_PROT_EN_PERISYS_STA_0_UFS0	BIT(4)
#define MT6835_VLP_AXI_PROT_EN_UFS0_2ND			BIT(6)
#define MT6835_TOP_AXI_PROT_EN_MMSYS_STA_0_ISP_DIP1	BIT(14)
#define MT6835_TOP_AXI_PROT_EN_MMSYS_STA_1_ISP_DIP1	BIT(7)
#define MT6835_TOP_AXI_PROT_EN_MMSYS_STA_2_ISP_IPE	BIT(2)
#define MT6835_TOP_AXI_PROT_EN_MMSYS_STA_1_ISP_IPE	BIT(8)
#define MT6835_TOP_AXI_PROT_EN_MMSYS_STA_0_VDE0		BIT(20)
#define MT6835_TOP_AXI_PROT_EN_MMSYS_STA_1_VDE0		BIT(13)
#define MT6835_TOP_AXI_PROT_EN_MMSYS_STA_0_VEN0		BIT(12)
#define MT6835_TOP_AXI_PROT_EN_MMSYS_STA_1_VEN0		BIT(12)
#define MT6835_TOP_AXI_PROT_EN_MMSYS_STA_0_CAM_MAIN	(BIT(16) | BIT(26))
#define MT6835_TOP_AXI_PROT_EN_MMSYS_STA_1_CAM_MAIN	(BIT(9) | BIT(10))
#define MT6835_CAM_SUB1_PROT_EN_SMI_CAM_SUBA		BIT(1)
#define MT6835_CAM_SUB0_PROT_EN_SMI_CAM_SUBB		BIT(1)
#define MT6835_TOP_AXI_PROT_EN_MMSYS_STA_0_DISP		(BIT(0) | BIT(1) | BIT(18))
#define MT6835_TOP_AXI_PROT_EN_MMSYS_STA_1_DISP		(BIT(11) | BIT(14) | BIT(15))
#define MT6835_TOP_AXI_PROT_EN_MMSYS_STA_1_MM_INFRA	(BIT(1) | BIT(2) | BIT(3))
#define MT6835_TOP_AXI_PROT_EN_INFRASYS_STA_1_MM_INFRA	BIT(11)
#define MT6835_TOP_AXI_PROT_EN_MMSYS_STA_1_MM_INFRA_2ND	BIT(0)
#define MT6835_TOP_AXI_PROT_EN_INFRASYS_STA_0_MM_INFRA	(BIT(14) | BIT(15) | BIT(16))
#define MT6835_TOP_AXI_PROT_EN_EMISYS_STA_0_MM_INFRA	(BIT(20) | BIT(21))
#define MT6835_AXI_PROT_EN_MM_INFRA			(BIT(4) | BIT(5))
#define MT6835_VLP_AXI_PROT_EN_MM_PROC			(BIT(7) | BIT(8))
#define MT6835_TOP_AXI_PROT_EN_MMSYS_STA_1_MM_PROC	BIT(6)
#define MT6835_VLP_AXI_PROT_EN_MM_PROC_2ND		(BIT(9) | BIT(10))
#define MT6835_TOP_AXI_PROT_EN_MMSYS_STA_1_MM_PROC_2ND	(BIT(4) | BIT(5))
#define MT6835_TOP_AXI_PROT_EN_MD_STA_0_MFG0		BIT(4)
#define MT6835_TOP_AXI_PROT_EN_INFRASYS_STA_0_MFG0	BIT(9)
#define MT6835_TOP_AXI_PROT_EN_MD_STA_0_MFG1		BIT(0)
#define MT6835_TOP_AXI_PROT_EN_INFRASYS_STA_1_MFG1	BIT(20)
#define MT6835_TOP_AXI_PROT_EN_MD_STA_0_MFG1_2ND	BIT(1)
#define MT6835_TOP_AXI_PROT_EN_EMISYS_STA_0_MFG1	(BIT(18) | BIT(19))
#define MT6835_TOP_AXI_PROT_EN_MD_STA_0_MFG1_3RD	BIT(2)
#define MT6835_TOP_AXI_PROT_EN_MD_STA_0_MFG1_4RD	BIT(3)

static enum scpsys_bus_prot_block scpsys_bus_prot_blocks_mt6835[] = {
	BUS_PROT_BLOCK_INFRA,
	BUS_PROT_BLOCK_VLP,
	BUS_PROT_BLOCK_EMI,
	BUS_PROT_BLOCK_CAM_SUB1,
	BUS_PROT_BLOCK_CAM_SUB0,
};

/*
 * MT6835 power domain support (SPM @ 0x1c001000)
 *
 * TODO: MT6835_POWER_DOMAIN_APU (id 18) uses downstream MTK_SCPD_APU_OPS
 * (custom SMC/APU power sequence with no SPM ctl_offs) which is not present
 * in mainline mtk-pm-domains.c; omitted until upstream APU pmdomain support.
 */
static const struct scpsys_domain_data scpsys_domain_data_mt6835[] = {
	[MT6835_POWER_DOMAIN_MD] = {
		.name = "md",
		.sta_mask = MT6835_PWR_ACK,
		.sta2nd_mask = MT6835_PWR_ACK, /* MD1_PWR_CON has only the one ACK bit */
		.ctl_offs = 0xe00,
		.pwr_sta_offs = 0xe00,
		.pwr_sta2nd_offs = 0xe00,
		.ext_buck_iso_offs = 0xf2c,
		.ext_buck_iso_mask = 0x3,
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA,
					MT6835_TOP_AXI_PROT_EN_INFRASYS_STA_1_MD,
					0x0c54, 0x0c58, 0x0c5c),
			BUS_PROT_WR_IGN(INFRA,
					MT6835_TOP_AXI_PROT_EN_EMISYS_STA_0_MD,
					0x0c64, 0x0c68, 0x0c6c),
			BUS_PROT_WR_IGN(INFRA,
					MT6835_TOP_AXI_PROT_EN_INFRASYS_STA_1_MD_2ND,
					0x0c54, 0x0c58, 0x0c5c),
			BUS_PROT_WR_IGN(INFRA,
					MT6835_TOP_AXI_PROT_EN_EMISYS_STA_0_MD_2ND,
					0x0c64, 0x0c68, 0x0c6c),
		},
		.caps = MTK_SCPD_MODEM_PWRSEQ | MTK_SCPD_EXT_BUCK_ISO,
	},
	[MT6835_POWER_DOMAIN_CONN] = {
		.name = "conn",
		.sta_mask = MT6835_PWR_ACK,
		.sta2nd_mask = MT6835_PWR_ACK_2ND,
		.ctl_offs = 0xe04,
		.pwr_sta_offs = 0xe04,
		.pwr_sta2nd_offs = 0xe04,
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA,
					MT6835_TOP_AXI_PROT_EN_MCU_STA_0_CONN,
					0x0c94, 0x0c98, 0x0c9c),
			BUS_PROT_WR_IGN(INFRA,
					MT6835_TOP_AXI_PROT_EN_INFRASYS_STA_1_CONN,
					0x0c54, 0x0c58, 0x0c5c),
			BUS_PROT_WR_IGN(INFRA,
					MT6835_TOP_AXI_PROT_EN_MCU_STA_0_CONN_2ND,
					0x0c94, 0x0c98, 0x0c9c),
			BUS_PROT_WR_IGN(INFRA,
					MT6835_TOP_AXI_PROT_EN_INFRASYS_STA_0_CONN,
					0x0c44, 0x0c48, 0x0c4c),
		},
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6835_POWER_DOMAIN_UFS0_DORMANT] = {
		.name = "ufs0_dormant",
		.sta_mask = MT6835_PWR_ACK,
		.sta2nd_mask = MT6835_PWR_ACK_2ND,
		.ctl_offs = 0xe10,
		.pwr_sta_offs = 0xe10,
		.pwr_sta2nd_offs = 0xe10,
		.sram_pdn_bits = BIT(9),
		.sram_pdn_ack_bits = BIT(13),
		.bp_cfg = {
			BUS_PROT_WR_IGN(VLP,
					MT6835_VLP_AXI_PROT_EN_UFS0,
					0x0214, 0x0218, 0x0220),
			BUS_PROT_WR_IGN(INFRA,
					MT6835_TOP_AXI_PROT_EN_PERISYS_STA_0_UFS0,
					0x0c84, 0x0c88, 0x0c8c),
			BUS_PROT_WR_IGN(VLP,
					MT6835_VLP_AXI_PROT_EN_UFS0_2ND,
					0x0214, 0x0218, 0x0220),
		},
		.caps = MTK_SCPD_SRAM_ISO | MTK_SCPD_SRAM_PDN_INVERTED,
	},
	[MT6835_POWER_DOMAIN_AUDIO] = {
		.name = "audio",
		.sta_mask = MT6835_PWR_ACK,
		.sta2nd_mask = MT6835_PWR_ACK_2ND,
		.ctl_offs = 0xe14,
		.pwr_sta_offs = 0xe14,
		.pwr_sta2nd_offs = 0xe14,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
	},
	[MT6835_POWER_DOMAIN_ISP_DIP1] = {
		.name = "isp_dip1",
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
		.sta_mask = MT6835_PWR_ACK,
		.sta2nd_mask = MT6835_PWR_ACK_2ND,
		.ctl_offs = 0xe28,
		.pwr_sta_offs = 0xe28,
		.pwr_sta2nd_offs = 0xe28,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA,
					MT6835_TOP_AXI_PROT_EN_MMSYS_STA_0_ISP_DIP1,
					0x0c14, 0x0c18, 0x0c1c),
			BUS_PROT_WR_IGN(INFRA,
					MT6835_TOP_AXI_PROT_EN_MMSYS_STA_1_ISP_DIP1,
					0x0c24, 0x0c28, 0x0c2c),
		},
	},
	[MT6835_POWER_DOMAIN_ISP_IPE] = {
		.name = "isp_ipe",
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
		.sta_mask = MT6835_PWR_ACK,
		.sta2nd_mask = MT6835_PWR_ACK_2ND,
		.ctl_offs = 0xe2c,
		.pwr_sta_offs = 0xe2c,
		.pwr_sta2nd_offs = 0xe2c,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA,
					MT6835_TOP_AXI_PROT_EN_MMSYS_STA_2_ISP_IPE,
					0x0c34, 0x0c38, 0x0c3c),
			BUS_PROT_WR_IGN(INFRA,
					MT6835_TOP_AXI_PROT_EN_MMSYS_STA_1_ISP_IPE,
					0x0c24, 0x0c28, 0x0c2c),
		},
	},
	[MT6835_POWER_DOMAIN_VDE0] = {
		.name = "vde0",
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
		.sta_mask = MT6835_PWR_ACK,
		.sta2nd_mask = MT6835_PWR_ACK_2ND,
		.ctl_offs = 0xe34,
		.pwr_sta_offs = 0xe34,
		.pwr_sta2nd_offs = 0xe34,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA,
					MT6835_TOP_AXI_PROT_EN_MMSYS_STA_0_VDE0,
					0x0c14, 0x0c18, 0x0c1c),
			BUS_PROT_WR_IGN(INFRA,
					MT6835_TOP_AXI_PROT_EN_MMSYS_STA_1_VDE0,
					0x0c24, 0x0c28, 0x0c2c),
		},
	},
	[MT6835_POWER_DOMAIN_VEN0] = {
		.name = "ven0",
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
		.sta_mask = MT6835_PWR_ACK,
		.sta2nd_mask = MT6835_PWR_ACK_2ND,
		.ctl_offs = 0xe3c,
		.pwr_sta_offs = 0xe3c,
		.pwr_sta2nd_offs = 0xe3c,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA,
					MT6835_TOP_AXI_PROT_EN_MMSYS_STA_0_VEN0,
					0x0c14, 0x0c18, 0x0c1c),
			BUS_PROT_WR_IGN(INFRA,
					MT6835_TOP_AXI_PROT_EN_MMSYS_STA_1_VEN0,
					0x0c24, 0x0c28, 0x0c2c),
		},
	},
	[MT6835_POWER_DOMAIN_CAM_MAIN] = {
		.name = "cam_main",
		.caps = MTK_SCPD_ALWAYS_ON,
		.sta_mask = MT6835_PWR_ACK,
		.sta2nd_mask = MT6835_PWR_ACK_2ND,
		.ctl_offs = 0xe44,
		.pwr_sta_offs = 0xe44,
		.pwr_sta2nd_offs = 0xe44,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA,
					MT6835_TOP_AXI_PROT_EN_MMSYS_STA_0_CAM_MAIN,
					0x0c14, 0x0c18, 0x0c1c),
			BUS_PROT_WR_IGN(INFRA,
					MT6835_TOP_AXI_PROT_EN_MMSYS_STA_1_CAM_MAIN,
					0x0c24, 0x0c28, 0x0c2c),
		},
	},
	[MT6835_POWER_DOMAIN_CAM_SUBA] = {
		.name = "cam_suba",
		.caps = MTK_SCPD_ALWAYS_ON,
		.sta_mask = MT6835_PWR_ACK,
		.sta2nd_mask = MT6835_PWR_ACK_2ND,
		.ctl_offs = 0xe4c,
		.pwr_sta_offs = 0xe4c,
		.pwr_sta2nd_offs = 0xe4c,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(CAM_SUB1,
					MT6835_CAM_SUB1_PROT_EN_SMI_CAM_SUBA,
					0x3c4, 0x3c8, 0x3c0),
		},
	},
	[MT6835_POWER_DOMAIN_CAM_SUBB] = {
		.name = "cam_subb",
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
		.sta_mask = MT6835_PWR_ACK,
		.sta2nd_mask = MT6835_PWR_ACK_2ND,
		.ctl_offs = 0xe50,
		.pwr_sta_offs = 0xe50,
		.pwr_sta2nd_offs = 0xe50,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(CAM_SUB0,
					MT6835_CAM_SUB0_PROT_EN_SMI_CAM_SUBB,
					0x3c4, 0x3c8, 0x3c0),
		},
	},
	[MT6835_POWER_DOMAIN_DISP] = {
		.name = "disp",
		.caps = MTK_SCPD_ALWAYS_ON, /* no DRM driver yet: keep lk display alive (sync_state would power it off at ~17 s) */
		.sta_mask = MT6835_PWR_ACK,
		.sta2nd_mask = MT6835_PWR_ACK_2ND,
		.ctl_offs = 0xe64,
		.pwr_sta_offs = 0xe64,
		.pwr_sta2nd_offs = 0xe64,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA,
					MT6835_TOP_AXI_PROT_EN_MMSYS_STA_0_DISP,
					0x0c14, 0x0c18, 0x0c1c),
			BUS_PROT_WR_IGN(INFRA,
					MT6835_TOP_AXI_PROT_EN_MMSYS_STA_1_DISP,
					0x0c24, 0x0c28, 0x0c2c),
		},
	},
	[MT6835_POWER_DOMAIN_MM_INFRA] = {
		.name = "mm_infra",
		.caps = MTK_SCPD_ALWAYS_ON, /* no DRM driver yet: keep lk display alive (sync_state would power it off at ~17 s) */
		.sta_mask = MT6835_PWR_ACK,
		.sta2nd_mask = MT6835_PWR_ACK_2ND,
		.ctl_offs = 0xe6c,
		.pwr_sta_offs = 0xe6c,
		.pwr_sta2nd_offs = 0xe6c,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA,
					MT6835_TOP_AXI_PROT_EN_MMSYS_STA_1_MM_INFRA,
					0x0c24, 0x0c28, 0x0c2c),
			BUS_PROT_WR_IGN(INFRA,
					MT6835_TOP_AXI_PROT_EN_INFRASYS_STA_1_MM_INFRA,
					0x0c54, 0x0c58, 0x0c5c),
			BUS_PROT_WR_IGN(INFRA,
					MT6835_TOP_AXI_PROT_EN_MMSYS_STA_1_MM_INFRA_2ND,
					0x0c24, 0x0c28, 0x0c2c),
			BUS_PROT_WR_IGN(INFRA,
					MT6835_TOP_AXI_PROT_EN_INFRASYS_STA_0_MM_INFRA,
					0x0c44, 0x0c48, 0x0c4c),
			BUS_PROT_WR_IGN(INFRA,
					MT6835_TOP_AXI_PROT_EN_EMISYS_STA_0_MM_INFRA,
					0x0c64, 0x0c68, 0x0c6c),
			BUS_PROT_WR_IGN(EMI,
					MT6835_AXI_PROT_EN_MM_INFRA,
					0x84, 0x88, 0x8c),
		},
	},
	[MT6835_POWER_DOMAIN_MM_PROC_DORMANT] = {
		.name = "mm_proc_dormant",
		.sta_mask = MT6835_PWR_ACK,
		.sta2nd_mask = MT6835_PWR_ACK_2ND,
		.ctl_offs = 0xe70,
		.pwr_sta_offs = 0xe70,
		.pwr_sta2nd_offs = 0xe70,
		.sram_pdn_bits = BIT(9),
		.sram_pdn_ack_bits = BIT(13),
		.bp_cfg = {
			BUS_PROT_WR_IGN(VLP,
					MT6835_VLP_AXI_PROT_EN_MM_PROC,
					0x0214, 0x0218, 0x0220),
			BUS_PROT_WR_IGN(INFRA,
					MT6835_TOP_AXI_PROT_EN_MMSYS_STA_1_MM_PROC,
					0x0c24, 0x0c28, 0x0c2c),
			BUS_PROT_WR_IGN(VLP,
					MT6835_VLP_AXI_PROT_EN_MM_PROC_2ND,
					0x0214, 0x0218, 0x0220),
			BUS_PROT_WR_IGN(INFRA,
					MT6835_TOP_AXI_PROT_EN_MMSYS_STA_1_MM_PROC_2ND,
					0x0c24, 0x0c28, 0x0c2c),
		},
		.caps = MTK_SCPD_SRAM_ISO | MTK_SCPD_SRAM_PDN_INVERTED |
			MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6835_POWER_DOMAIN_MFG0_DORMANT] = {
		.name = "mfg0_dormant",
		.sta_mask = MT6835_PWR_ACK,
		.sta2nd_mask = MT6835_PWR_ACK_2ND,
		.ctl_offs = 0xeb8,
		.pwr_sta_offs = 0xeb8,
		.pwr_sta2nd_offs = 0xeb8,
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA,
					MT6835_TOP_AXI_PROT_EN_MD_STA_0_MFG0,
					0x0ca4, 0x0ca8, 0x0cac),
			BUS_PROT_WR_IGN(INFRA,
					MT6835_TOP_AXI_PROT_EN_INFRASYS_STA_0_MFG0,
					0x0c44, 0x0c48, 0x0c4c),
		},
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6835_POWER_DOMAIN_MFG1] = {
		.name = "mfg1",
		.sta_mask = MT6835_PWR_ACK,
		.sta2nd_mask = MT6835_PWR_ACK_2ND,
		.ctl_offs = 0xebc,
		.pwr_sta_offs = 0xebc,
		.pwr_sta2nd_offs = 0xebc,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA,
					MT6835_TOP_AXI_PROT_EN_MD_STA_0_MFG1,
					0x0ca4, 0x0ca8, 0x0cac),
			BUS_PROT_WR_IGN(INFRA,
					MT6835_TOP_AXI_PROT_EN_INFRASYS_STA_1_MFG1,
					0x0c54, 0x0c58, 0x0c5c),
			BUS_PROT_WR_IGN(INFRA,
					MT6835_TOP_AXI_PROT_EN_MD_STA_0_MFG1_2ND,
					0x0ca4, 0x0ca8, 0x0cac),
			BUS_PROT_WR_IGN(INFRA,
					MT6835_TOP_AXI_PROT_EN_EMISYS_STA_0_MFG1,
					0x0c64, 0x0c68, 0x0c6c),
			BUS_PROT_WR_IGN(INFRA,
					MT6835_TOP_AXI_PROT_EN_MD_STA_0_MFG1_3RD,
					0x0ca4, 0x0ca8, 0x0cac),
			BUS_PROT_WR_IGN(INFRA,
					MT6835_TOP_AXI_PROT_EN_MD_STA_0_MFG1_4RD,
					0x0ca4, 0x0ca8, 0x0cac),
		},
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6835_POWER_DOMAIN_MFG2] = {
		.name = "mfg2",
		.sta_mask = MT6835_PWR_ACK,
		.sta2nd_mask = MT6835_PWR_ACK_2ND,
		.ctl_offs = 0xec0,
		.pwr_sta_offs = 0xec0,
		.pwr_sta2nd_offs = 0xec0,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6835_POWER_DOMAIN_MFG3] = {
		.name = "mfg3",
		.sta_mask = MT6835_PWR_ACK,
		.sta2nd_mask = MT6835_PWR_ACK_2ND,
		.ctl_offs = 0xec4,
		.pwr_sta_offs = 0xec4,
		.pwr_sta2nd_offs = 0xec4,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
};

static const struct scpsys_soc_data mt6835_scpsys_data = {
	.domains_data = scpsys_domain_data_mt6835,
	.num_domains = ARRAY_SIZE(scpsys_domain_data_mt6835),
	.bus_prot_blocks = scpsys_bus_prot_blocks_mt6835,
	.num_bus_prot_blocks = ARRAY_SIZE(scpsys_bus_prot_blocks_mt6835),
};

#endif /* __SOC_MEDIATEK_MT6835_PM_DOMAINS_H */
