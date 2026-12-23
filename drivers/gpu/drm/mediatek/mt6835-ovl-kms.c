// SPDX-License-Identifier: GPL-2.0
/*
 * MT6835 display scanout takeover ("stage 1" KMS driver).
 *
 * The bootloader leaves the whole MT6835 display pipeline running for the boot
 * logo: OVL1_2L (layer 0) -> OVL0 -> RDMA0 -> PQ blocks -> DSC -> DSI0 -> panel
 * (TXD FT8725, 1080x2388, 120 Hz, DSC 8 bpp, 4-lane D-PHY).  Instead of
 * re-programming that pipeline blind, this driver adopts it as it is and only
 * owns the scanout: it removes the firmware framebuffer, exposes a real atomic
 * KMS device (plane + CRTC + DSI connector, one fixed mode) backed by CMA
 * buffers, flips buffers by writing the live OVL1_2L layer-0 address/pitch and
 * uses the OVL frame-complete interrupt as vblank.  That gives page flipping,
 * vsync and zero-copy GPU buffers.  Power sequencing / mode changes / DSC setup
 * (a full MediaTek DRM port) are future stages.
 */

#include <linux/aperture.h>
#include <linux/arm-smccc.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/workqueue.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_connector.h>
#include <drm/drm_drv.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_prime.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_simple_kms_helper.h>
#include <drm/drm_vblank.h>

#define DRIVER_NAME	"mt6835-ovl-kms"

/* OVL (mediatek_v2 layout, mt6835) */
#define OVL_INTEN		0x004
#define OVL_INTSTA		0x008
#define  OVL_INT_FME_CPL	BIT(1)
#define OVL_EN			0x00c
#define OVL_SRC_CON		0x02c
#define  OVL_SRC_CON_L0_EN	BIT(0)
#define OVL_L0_CON		0x030
#define  L_CON_AEN		BIT(8)
#define OVL_L0_SRC_SIZE		0x038
#define OVL_L0_PITCH		0x044
#define OVL_L0_ADDR		0xf40

#define RDMA_GLOBAL_CON		0x010

#define MMSYS_CG_CON0		0x100
#define MMSYS_CG_SET0		0x104
#define MMSYS_CG_CLR0		0x108
#define MMSYS_CG_CON1		0x110
#define MMSYS_CG_SET1		0x114
#define MMSYS_CG_CLR1		0x118

#define PANEL_W			1080
#define PANEL_H			2388

/* DSI0 registers */
#define DSI_START		0x000
#define  DSI_SLEEPOUT_START	BIT(2)
#define DSI_INTSTA		0x00c
#define  DSI_INT_LPRX_RD_RDY	BIT(0)
#define  DSI_INT_CMD_DONE	BIT(1)
#define  DSI_INT_SLEEPOUT_DONE	BIT(6)
#define  DSI_INT_BUSY		BIT(31)
#define DSI_CON_CTRL		0x010
#define  DSI_RESET		BIT(0)
#define  DSI_EN			BIT(1)
#define  DSI_PHY_RESET		BIT(2)
#define DSI_MODE_CTRL		0x014
#define  DSI_SLEEP_MODE		BIT(20)
#define DSI_CMDQ_SIZE		0x060
#define  DSI_CMDQ_SIZE_SEL	BIT(15)
#define DSI_RX_DATA0		0x074
#define DSI_RACK		0x084
#define  DSI_RACK_SET		BIT(0)
#define DSI_TIME_CON0		0x0a0
#define DSI_PHY_LCCON		0x104
#define  LC_HS_TX_EN		BIT(0)
#define DSI_PHY_LD0CON		0x108
#define  LDX_ULPM_AS_L0		BIT(3)
#define DSI_SHADOW_DEBUG	0x190
#define  DSI_BYPASS_SHADOW	BIT(1)
#define DSI_ROLLBACK_REG	0x1dc
#define DSI_CMDQ_BASE		0xd00

/* MUTEX0 registers */
#define MUTEX0_EN		0x020

/* MIPI_TX0 registers */
#define MIPITX_LANE_CON		0x00c
#define MIPITX_PLL_PWR		0x028
#define  AD_DSI_PLL_SDM_PWR_ON	BIT(0)
#define  AD_DSI_PLL_SDM_ISO_EN	BIT(1)
#define MIPITX_PLL_CON0		0x02c
#define MIPITX_PLL_CON1		0x030
#define  RG_DSI_PLL_SDM_PCW_CHG	BIT(0)
#define  RG_DSI_PLL_EN		BIT(4)
#define MIPITX_PLL_CON4		0x03c
#define MIPITX_SW_CTRL_CON4	0x060

struct mt6835_reg_pair {
	u16 off;
	u32 val;
};

struct mt6835_disp_blk {
	const char *name;
	u16 start;
	u16 end;
	void __iomem *base;
	struct mt6835_reg_pair *saved;
	int nsaved;
};

enum {
	BLK_MMSYS = 0,
	BLK_OVL1_2L,
	BLK_OVL0,
	BLK_RDMA0,
	BLK_C3D0,
	BLK_COLOR0,
	BLK_CCORR0,
	BLK_AAL0,
	BLK_GAMMA0,
	BLK_POSTMASK0,
	BLK_DITHER0,
	BLK_DSC0,
	BLK_DSI0,
	BLK_MUTEX0,
	BLK_MIPI_TX0,
	BLK_SMI_COMM,
	BLK_LARB0,
	BLK_LARB1,
	NUM_DISP_BLKS
};

#define MT6835_HYPMMU_MAX_RANGES	8

struct mt6835_kms {
	struct drm_device drm;
	struct device *dev;
	void __iomem *regs;
	void __iomem *mminfra_cfg;
	void __iomem *larb0;
	void __iomem *larb1;
	int irq;
	u32 saved_inten;
	u32 saved_l0_con;
	u32 saved_l0_pitch;
	u32 saved_l0_addr;
	u32 saved_dsi_mode;
	u32 saved_mutex_en;
	u32 saved_rdma_con;
	u32 saved_dsc_con;
	u32 saved_mminfra_cg0;
	u32 saved_mminfra_cg1;
	struct mt6835_disp_blk blks[NUM_DISP_BLKS];
	struct clk_bulk_data clks[4];
	struct gpio_desc *reset_gpio;
	struct gpio_desc *biasp_gpio;
	struct gpio_desc *biasn_gpio;
	struct i2c_client *bias_i2c;
	bool stage2_ready;
	bool hyp_inited;
	int nr_hyp_ranges;
	int next_hyp_range;
	struct {
		u64 start;
		u64 end;
	} hyp_ranges[MT6835_HYPMMU_MAX_RANGES];
	bool hw_active;
	struct delayed_work init_work;
	struct drm_plane plane;
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct drm_connector connector;
};

static inline struct mt6835_kms *to_kms(struct drm_device *drm)
{
	return container_of(drm, struct mt6835_kms, drm);
}

/* 120 Hz mode, as programmed by the bootloader (DSI VSA 10/VBP 14/VFP 51) */
static const struct drm_display_mode mt6835_mode = {
	DRM_MODE("1080x2388", DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
		 358809, 1080, 1150, 1158, 1214, 0,
		 2388, 2439, 2449, 2463, 0, 0),
	.width_mm = 71,
	.height_mm = 157,
};

/* ---------------- plane ---------------- */

static const u32 mt6835_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
};

static int mt6835_plane_atomic_check(struct drm_plane *plane,
				     struct drm_atomic_state *state)
{
	struct drm_plane_state *new = drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *crtc_state;

	if (!new->crtc)
		return 0;

	crtc_state = drm_atomic_get_new_crtc_state(state, new->crtc);
	if (WARN_ON(!crtc_state))
		return -EINVAL;

	return drm_atomic_helper_check_plane_state(new, crtc_state,
						   DRM_PLANE_NO_SCALING,
						   DRM_PLANE_NO_SCALING,
						   false, false);
}

/*
 * The GenieZone hypervisor owns the multimedia IOMMU page table; it maps
 * physical ranges 1:1 on request. SMC sequence found by the camera port
 * (0xbb00ffa4 init, 0xbb00ffa5 range, 0xbb00ffa7 sync_map); the display
 * uses it the same way, on an identity domain, so every scanout buffer
 * must be mapped before OVL1_2L fetches it.
 */
static void mt6835_hypmmu_sync(struct mt6835_kms *kms, u64 start, u64 end)
{
	struct arm_smccc_res res;

	arm_smccc_smc(0xbb00ffa5, start >> 12, end >> 12, 0, 0, 0, 0, 0, &res);
	arm_smccc_smc(0xbb00ffa7, start, end, 0, 0, 0, 0, 0, &res);
}

static void mt6835_hypmmu_map(struct mt6835_kms *kms, dma_addr_t addr,
			      size_t size)
{
	u64 start = addr & PAGE_MASK;
	u64 end = PAGE_ALIGN(addr + size);
	struct arm_smccc_res res;
	int i;

	for (i = 0; i < kms->nr_hyp_ranges; i++)
		if (start >= kms->hyp_ranges[i].start &&
		    end <= kms->hyp_ranges[i].end)
			return;

	if (!kms->hyp_inited) {
		arm_smccc_smc(0xbb00ffa4, 0, 0, 0, 0, 0, 0, 0, &res);
		kms->hyp_inited = true;
	}
	mt6835_hypmmu_sync(kms, start, end);

	i = kms->next_hyp_range;
	kms->hyp_ranges[i].start = start;
	kms->hyp_ranges[i].end = end;
	kms->next_hyp_range = (i + 1) % MT6835_HYPMMU_MAX_RANGES;
	if (kms->nr_hyp_ranges < MT6835_HYPMMU_MAX_RANGES)
		kms->nr_hyp_ranges++;
	dev_info(kms->dev, "hyp-mmu mapped 1:1 0x%llx..0x%llx\n", start, end);
}

static void mt6835_plane_atomic_update(struct drm_plane *plane,
				       struct drm_atomic_state *state)
{
	struct mt6835_kms *kms = to_kms(plane->dev);
	struct drm_plane_state *ps = drm_atomic_get_new_plane_state(state, plane);
	struct drm_framebuffer *fb = ps->fb;
	dma_addr_t addr;
	u32 v;

	if (!fb)
		return;

	addr = drm_fb_dma_get_gem_addr(fb, ps, 0);

	/* layer 0 is always opaque XRGB: ignore the per-pixel alpha byte */
	v = readl(kms->regs + OVL_L0_CON);
	if (v & L_CON_AEN)
		writel(v & ~L_CON_AEN, kms->regs + OVL_L0_CON);

	v = readl(kms->regs + OVL_L0_PITCH);
	if ((v & 0xffff) != fb->pitches[0])
		writel((v & ~0xffffU) | (fb->pitches[0] & 0xffff),
		       kms->regs + OVL_L0_PITCH);

	if (device_iommu_mapped(kms->dev))
		mt6835_hypmmu_map(kms, addr, (size_t)fb->pitches[0] * fb->height);

	writel(lower_32_bits(addr), kms->regs + OVL_L0_ADDR);

	v = readl(kms->regs + OVL_SRC_CON);
	if (!(v & OVL_SRC_CON_L0_EN))
		writel(v | OVL_SRC_CON_L0_EN, kms->regs + OVL_SRC_CON);
}

static const struct drm_plane_helper_funcs mt6835_plane_helper_funcs = {
	.prepare_fb = drm_gem_plane_helper_prepare_fb,
	.atomic_check = mt6835_plane_atomic_check,
	.atomic_update = mt6835_plane_atomic_update,
};

static const struct drm_plane_funcs mt6835_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.reset = drm_atomic_helper_plane_reset,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_plane_destroy_state,
};

/* ---------------- crtc ---------------- */

static enum drm_mode_status
mt6835_crtc_mode_valid(struct drm_crtc *crtc, const struct drm_display_mode *mode)
{
	if (mode->hdisplay != PANEL_W || mode->vdisplay != PANEL_H)
		return MODE_BAD;
	if (drm_mode_vrefresh(mode) != drm_mode_vrefresh(&mt6835_mode))
		return MODE_BAD;
	return MODE_OK;
}

static void mt6835_crtc_atomic_enable(struct drm_crtc *crtc,
				      struct drm_atomic_state *state)
{
	drm_crtc_vblank_on(crtc);
}

static void mt6835_crtc_atomic_disable(struct drm_crtc *crtc,
				       struct drm_atomic_state *state)
{
	struct drm_device *drm = crtc->dev;

	drm_crtc_vblank_off(crtc);

	spin_lock_irq(&drm->event_lock);
	if (crtc->state->event) {
		drm_crtc_send_vblank_event(crtc, crtc->state->event);
		crtc->state->event = NULL;
	}
	spin_unlock_irq(&drm->event_lock);
}

static void mt6835_crtc_atomic_flush(struct drm_crtc *crtc,
				     struct drm_atomic_state *state)
{
	struct drm_device *drm = crtc->dev;
	struct drm_pending_vblank_event *event = crtc->state->event;

	if (!event)
		return;
	crtc->state->event = NULL;

	spin_lock_irq(&drm->event_lock);
	if (drm_crtc_vblank_get(crtc) == 0)
		drm_crtc_arm_vblank_event(crtc, event);
	else
		drm_crtc_send_vblank_event(crtc, event);
	spin_unlock_irq(&drm->event_lock);
}

static const struct drm_crtc_helper_funcs mt6835_crtc_helper_funcs = {
	.mode_valid = mt6835_crtc_mode_valid,
	.atomic_flush = mt6835_crtc_atomic_flush,
	.atomic_enable = mt6835_crtc_atomic_enable,
	.atomic_disable = mt6835_crtc_atomic_disable,
};

static int mt6835_enable_vblank(struct drm_crtc *crtc)
{
	struct mt6835_kms *kms = to_kms(crtc->dev);

	writel(0, kms->regs + OVL_INTSTA);
	writel(OVL_INT_FME_CPL, kms->regs + OVL_INTEN);
	return 0;
}

static void mt6835_disable_vblank(struct drm_crtc *crtc)
{
	struct mt6835_kms *kms = to_kms(crtc->dev);

	writel(0, kms->regs + OVL_INTEN);
	writel(0, kms->regs + OVL_INTSTA);
}

static const struct drm_crtc_funcs mt6835_crtc_funcs = {
	.reset = drm_atomic_helper_crtc_reset,
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
	.enable_vblank = mt6835_enable_vblank,
	.disable_vblank = mt6835_disable_vblank,
};

static irqreturn_t mt6835_irq(int irq, void *data)
{
	struct mt6835_kms *kms = data;
	u32 sta = readl(kms->regs + OVL_INTSTA);

	if (!sta)
		return IRQ_NONE;

	writel(0, kms->regs + OVL_INTSTA);	/* write-0-to-clear */
	if (sta & OVL_INT_FME_CPL)
		drm_crtc_handle_vblank(&kms->crtc);
	return IRQ_HANDLED;
}

/* ---------------- connector ---------------- */

static int mt6835_connector_get_modes(struct drm_connector *connector)
{
	struct drm_display_mode *mode = drm_mode_duplicate(connector->dev, &mt6835_mode);

	if (!mode)
		return 0;
	drm_mode_probed_add(connector, mode);
	connector->display_info.width_mm = mt6835_mode.width_mm;
	connector->display_info.height_mm = mt6835_mode.height_mm;
	return 1;
}

static const struct drm_connector_helper_funcs mt6835_connector_helper_funcs = {
	.get_modes = mt6835_connector_get_modes,
};

static const struct drm_connector_funcs mt6835_connector_funcs = {
	.reset = drm_atomic_helper_connector_reset,
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

/* ---------------- driver ---------------- */

static const struct drm_mode_config_funcs mt6835_mode_config_funcs = {
	.fb_create = drm_gem_fb_create_with_dirty,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

DEFINE_DRM_GEM_DMA_FOPS(mt6835_fops);

/*
 * Scanout needs physically contiguous memory below 4 GiB.  Foreign dma-bufs
 * (e.g. scattered GPU pages) would be bounced through swiotlb by the 32-bit
 * DMA mask, which is slow, exhausts the bounce pool and scans out stale data.
 * Only accept our own buffers; compositors then fall back to copying.
 */
static struct drm_gem_object *mt6835_prime_import(struct drm_device *dev,
						  struct dma_buf *buf)
{
	if (!drm_gem_is_prime_exported_dma_buf(dev, buf))
		return ERR_PTR(-EINVAL);
	return drm_gem_prime_import(dev, buf);
}

static const struct drm_driver mt6835_drm_driver = {
	.driver_features = DRIVER_ATOMIC | DRIVER_GEM | DRIVER_MODESET,
	.name = DRIVER_NAME,
	.desc = "MT6835 display scanout (adopts bootloader pipeline)",
	.major = 1,
	.minor = 0,
	.fops = &mt6835_fops,
	.gem_prime_import = mt6835_prime_import,
	DRM_GEM_DMA_DRIVER_OPS,
	DRM_FBDEV_DMA_DRIVER_OPS,
};

static const struct {
	const char *name;
	u16 start;
	u16 end;
} mt6835_blk_desc[NUM_DISP_BLKS] = {
	[BLK_MMSYS]	= { "mmsys",	 0x000, 0x1000 },
	[BLK_OVL1_2L]	= { "ovl1_2l",	 0x000, 0x1000 },
	[BLK_OVL0]	= { "ovl0",	 0x000, 0x1000 },
	[BLK_RDMA0]	= { "rdma0",	 0x000, 0x0200 },
	[BLK_C3D0]	= { "c3d0",	 0x000, 0x0200 },
	[BLK_COLOR0]	= { "color0",	 0x400, 0x1000 },
	[BLK_CCORR0]	= { "ccorr0",	 0x000, 0x0200 },
	[BLK_AAL0]	= { "aal0",	 0x000, 0x0500 },
	[BLK_GAMMA0]	= { "gamma0",	 0x000, 0x0200 },
	[BLK_POSTMASK0]	= { "postmask0", 0x000, 0x0200 },
	[BLK_DITHER0]	= { "dither0",	 0x000, 0x0200 },
	[BLK_DSC0]	= { "dsc0",	 0x000, 0x0300 },
	[BLK_DSI0]	= { "dsi0",	 0x000, 0x0300 },
	[BLK_MUTEX0]	= { "mutex0",	 0x000, 0x0200 },
	[BLK_MIPI_TX0]	= { "mipi_tx0",	 0x000, 0x0600 },
	[BLK_SMI_COMM]	= { "smi_comm",	 0x100, 0x0400 },
	[BLK_LARB0]	= { "larb0",	 0x010, 0x0400 },
	[BLK_LARB1]	= { "larb1",	 0x010, 0x0400 },
};

static bool mt6835_skip_reg(int blk_id, u16 off)
{
	switch (blk_id) {
	case BLK_MMSYS:
		/* W1S / W1C CG aliases */
		return off == 0x104 || off == 0x108 || off == 0x114 || off == 0x118;
	case BLK_OVL1_2L:
		return off == OVL_INTEN || off == OVL_INTSTA || off == OVL_EN;
	case BLK_OVL0:
		return off == OVL_EN;
	case BLK_RDMA0:
		return off == RDMA_GLOBAL_CON;
	case BLK_DSC0:
		return off == 0x000;
	case BLK_DSI0:
		return off == DSI_START || off == DSI_INTSTA ||
		       off == DSI_MODE_CTRL || off == DSI_CMDQ_SIZE;
	case BLK_MUTEX0:
		return off == MUTEX0_EN;
	default:
		return false;
	}
}

static int mt6835_snapshot_blocks(struct mt6835_kms *kms,
				  struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	int i;

	for (i = 0; i < NUM_DISP_BLKS; i++) {
		struct mt6835_disp_blk *blk = &kms->blks[i];
		int count = 0, idx = 0;
		u16 off;

		blk->name = mt6835_blk_desc[i].name;
		blk->start = mt6835_blk_desc[i].start;
		blk->end = mt6835_blk_desc[i].end;

		if (device_iommu_mapped(dev) &&
		    (i == BLK_SMI_COMM || i == BLK_LARB0 || i == BLK_LARB1))
			continue;

		if (i == BLK_OVL1_2L) {
			blk->base = kms->regs;
		} else if (i == BLK_SMI_COMM) {
			blk->base = devm_ioremap(dev, 0x1e801000, 0x1000);
			if (!blk->base)
				return -ENOMEM;
		} else {
			blk->base = devm_platform_ioremap_resource_byname(pdev, blk->name);
			if (IS_ERR(blk->base))
				return PTR_ERR(blk->base);
		}

		for (off = blk->start; off < blk->end; off += 4) {
			if (mt6835_skip_reg(i, off))
				continue;
			count++;
		}

		blk->saved = devm_kcalloc(dev, count, sizeof(*blk->saved), GFP_KERNEL);
		if (!blk->saved)
			return -ENOMEM;

		for (off = blk->start; off < blk->end; off += 4) {
			if (mt6835_skip_reg(i, off))
				continue;
			blk->saved[idx].off = off;
			blk->saved[idx].val = readl(blk->base + off);
			idx++;
		}
		blk->nsaved = idx;
	}

	kms->saved_dsi_mode = readl(kms->blks[BLK_DSI0].base + DSI_MODE_CTRL);
	kms->saved_mutex_en = readl(kms->blks[BLK_MUTEX0].base + MUTEX0_EN);
	kms->saved_rdma_con = readl(kms->blks[BLK_RDMA0].base + RDMA_GLOBAL_CON);
	kms->saved_dsc_con = readl(kms->blks[BLK_DSC0].base + 0x000);
	return 0;
}

static void mt6835_restore_block(const struct mt6835_disp_blk *blk, bool is_mmsys)
{
	int i;

	for (i = 0; i < blk->nsaved; i++) {
		u16 off = blk->saved[i].off;
		u32 val = blk->saved[i].val;

		if (is_mmsys && off == MMSYS_CG_CON0) {
			writel(~val, blk->base + MMSYS_CG_CLR0);
			writel(val, blk->base + MMSYS_CG_SET0);
		} else if (is_mmsys && off == MMSYS_CG_CON1) {
			writel(~val, blk->base + MMSYS_CG_CLR1);
			writel(val, blk->base + MMSYS_CG_SET1);
		} else if (val != 0 || readl(blk->base + off) != 0) {
			writel(val, blk->base + off);
		}
	}
}

static u32 mt6835_saved_val(const struct mt6835_disp_blk *blk, u16 off, u32 def)
{
	int i;

	for (i = 0; i < blk->nsaved; i++) {
		if (blk->saved[i].off == off)
			return blk->saved[i].val;
	}
	return def;
}

static void mt6835_dsi_wait_idle(void __iomem *dsi)
{
	int i;

	for (i = 0; i < 300; i++) {
		if (!(readl(dsi + DSI_INTSTA) & DSI_INT_BUSY))
			return;
		usleep_range(50, 100);
	}
}

static bool mt6835_dsi_dcs_write(void __iomem *dsi, const u8 *data, size_t len,
				 bool generic)
{
	u32 word0, payload;
	bool done = false;
	int i, nwords, timeout;

	mt6835_dsi_wait_idle(dsi);

	if (len == 1) {
		word0 = ((u32)data[0] << 16) |
			((generic ? 0x03 : 0x05) << 8) | 0x00;
		writel(word0, dsi + DSI_CMDQ_BASE);
		nwords = 1;
	} else if (len == 2) {
		word0 = ((u32)data[1] << 24) | ((u32)data[0] << 16) |
			((generic ? 0x23 : 0x15) << 8) | 0x00;
		writel(word0, dsi + DSI_CMDQ_BASE);
		nwords = 1;
	} else {
		int pwords = DIV_ROUND_UP(len, 4);
		u8 long_id = generic ? 0x29 : 0x39;

		word0 = (((u32)(len >> 8) & 0xff) << 24) |
			(((u32)len & 0xff) << 16) | (long_id << 8) | 0x02;
		writel(word0, dsi + DSI_CMDQ_BASE);
		for (i = 0; i < pwords; i++) {
			size_t off = i * 4;
			payload = 0;
			if (off < len)
				payload |= (u32)data[off];
			if (off + 1 < len)
				payload |= (u32)data[off + 1] << 8;
			if (off + 2 < len)
				payload |= (u32)data[off + 2] << 16;
			if (off + 3 < len)
				payload |= (u32)data[off + 3] << 24;
			writel(payload, dsi + DSI_CMDQ_BASE + (i + 1) * 4);
		}
		nwords = 1 + pwords;
	}

	writel(nwords | DSI_CMDQ_SIZE_SEL, dsi + DSI_CMDQ_SIZE);
	writel(0, dsi + DSI_INTSTA);
	writel(0, dsi + DSI_START);
	writel(1, dsi + DSI_START);

	for (timeout = 0; timeout < 500; timeout++) {
		if (readl(dsi + DSI_INTSTA) & DSI_INT_CMD_DONE) {
			done = true;
			break;
		}
		usleep_range(50, 100);
	}
	writel(0, dsi + DSI_INTSTA);
	writel(0, dsi + DSI_START);
	return done;
}

static u32 mt6835_dsi_dcs_read_reg(void __iomem *dsi, u8 reg)
{
	int timeout;
	u32 val = 0;

	mt6835_dsi_wait_idle(dsi);
	writel(0x00000604 | ((u32)reg << 16), dsi + DSI_CMDQ_BASE);
	writel(1 | DSI_CMDQ_SIZE_SEL, dsi + DSI_CMDQ_SIZE);
	writel(0, dsi + DSI_INTSTA);
	writel(0, dsi + DSI_START);
	writel(1, dsi + DSI_START);

	for (timeout = 0; timeout < 500; timeout++) {
		if (readl(dsi + DSI_INTSTA) & DSI_INT_LPRX_RD_RDY) {
			val = readl(dsi + DSI_RX_DATA0);
			break;
		}
		usleep_range(50, 100);
	}

	for (timeout = 0; timeout < 1000; timeout++) {
		writel(readl(dsi + DSI_RACK) | DSI_RACK_SET, dsi + DSI_RACK);
		if (!(readl(dsi + DSI_INTSTA) & DSI_INT_BUSY))
			break;
		usleep_range(10, 20);
	}

	writel(0, dsi + DSI_INTSTA);
	writel(0, dsi + DSI_START);
	return val;
}

static void mt6835_mipitx_unprepare(void __iomem *mipitx)
{
	u32 v;

	v = readl(mipitx + MIPITX_PLL_CON1) & ~RG_DSI_PLL_EN;
	writel(v, mipitx + MIPITX_PLL_CON1);

	v = readl(mipitx + MIPITX_SW_CTRL_CON4) & ~BIT(0);
	writel(v, mipitx + MIPITX_SW_CTRL_CON4);

	v = readl(mipitx + MIPITX_PLL_PWR);
	v |= AD_DSI_PLL_SDM_ISO_EN;
	writel(v, mipitx + MIPITX_PLL_PWR);
	v &= ~AD_DSI_PLL_SDM_PWR_ON;
	writel(v, mipitx + MIPITX_PLL_PWR);

	writel(0x3FFF0180, mipitx + MIPITX_LANE_CON);
	writel(0x3FFF0100, mipitx + MIPITX_LANE_CON);
}

static void mt6835_mipitx_prepare(struct mt6835_kms *kms)
{
	const struct mt6835_disp_blk *blk = &kms->blks[BLK_MIPI_TX0];
	void __iomem *mipitx = blk->base;
	u32 pll_con0 = mt6835_saved_val(blk, MIPITX_PLL_CON0, 0x4f89d89d);
	u32 pll_con1 = mt6835_saved_val(blk, MIPITX_PLL_CON1, 0x33076111);
	u32 v;
	int i;

	for (i = 0; i < blk->nsaved; i++) {
		u16 off = blk->saved[i].off;

		if (off == MIPITX_LANE_CON || off == 0x014 ||
		    off == MIPITX_PLL_PWR || off == MIPITX_PLL_CON0 ||
		    off == MIPITX_PLL_CON1 || off == MIPITX_PLL_CON4 ||
		    off == MIPITX_SW_CTRL_CON4)
			continue;
		writel(blk->saved[i].val, mipitx + off);
	}

	writel(0x0, mipitx + 0x014);
	writel(0x00FF12E0, mipitx + MIPITX_PLL_CON4);
	writel(0x3FFF0180, mipitx + MIPITX_LANE_CON);
	usleep_range(500, 600);
	writel(0x3FFF0080, mipitx + MIPITX_LANE_CON);

	v = readl(mipitx + MIPITX_PLL_PWR) | AD_DSI_PLL_SDM_PWR_ON;
	writel(v, mipitx + MIPITX_PLL_PWR);
	usleep_range(30, 100);
	v &= ~AD_DSI_PLL_SDM_ISO_EN;
	writel(v, mipitx + MIPITX_PLL_PWR);

	writel(pll_con0, mipitx + MIPITX_PLL_CON0);
	writel(pll_con1 & ~RG_DSI_PLL_EN, mipitx + MIPITX_PLL_CON1);
	writel(pll_con1 | RG_DSI_PLL_EN, mipitx + MIPITX_PLL_CON1);
	usleep_range(50, 100);

	writel(readl(mipitx + MIPITX_SW_CTRL_CON4) | BIT(0),
	       mipitx + MIPITX_SW_CTRL_CON4);
}

static void mt6835_mipitx_pre_oe(void __iomem *mipitx, bool en)
{
	static const u16 pre_oe_offs[] = {
		0x148, 0x168, 0x248, 0x268, 0x348,
		0x368, 0x448, 0x468, 0x548, 0x568,
	};
	int i;

	for (i = 0; i < ARRAY_SIZE(pre_oe_offs); i++) {
		u32 v = readl(mipitx + pre_oe_offs[i]);

		if (en)
			v |= BIT(0);
		else
			v &= ~BIT(0);
		writel(v, mipitx + pre_oe_offs[i]);
	}
}

static bool mt6835_dsi_exit_ulps(void __iomem *dsi, void __iomem *mipitx)
{
	bool ok = false;
	u32 tcon0;
	int i;

	writel(readl(dsi + DSI_CON_CTRL) | DSI_PHY_RESET, dsi + DSI_CON_CTRL);
	writel(readl(dsi + DSI_CON_CTRL) & ~DSI_PHY_RESET, dsi + DSI_CON_CTRL);

	mt6835_mipitx_pre_oe(mipitx, true);

	writel(0, dsi + DSI_INTSTA);
	writel(readl(dsi + DSI_PHY_LD0CON) | LDX_ULPM_AS_L0,
	       dsi + DSI_PHY_LD0CON);
	writel(readl(dsi + DSI_MODE_CTRL) | DSI_SLEEP_MODE,
	       dsi + DSI_MODE_CTRL);
	tcon0 = readl(dsi + DSI_TIME_CON0);
	if ((tcon0 & 0xffff) == 0)
		writel((tcon0 & ~0xffffU) | 0x7f, dsi + DSI_TIME_CON0);

	/* Free SW control on D2/D0/CK/D1/D3 */
	{
		static const u16 sw_ctl_offs[] = {
			0x144, 0x244, 0x344, 0x444, 0x544,
		};
		for (i = 0; i < ARRAY_SIZE(sw_ctl_offs); i++)
			writel(readl(mipitx + sw_ctl_offs[i]) & ~BIT(0),
			       mipitx + sw_ctl_offs[i]);
	}

	writel(0, dsi + DSI_START);
	writel(DSI_SLEEPOUT_START, dsi + DSI_START);

	for (i = 0; i < 500; i++) {
		if (readl(dsi + DSI_INTSTA) & DSI_INT_SLEEPOUT_DONE) {
			ok = true;
			break;
		}
		usleep_range(50, 100);
	}

	writel(readl(dsi + DSI_PHY_LD0CON) & ~LDX_ULPM_AS_L0,
	       dsi + DSI_PHY_LD0CON);
	writel(readl(dsi + DSI_MODE_CTRL) & ~DSI_SLEEP_MODE,
	       dsi + DSI_MODE_CTRL);
	writel(0, dsi + DSI_START);
	writel(0, dsi + DSI_INTSTA);

	writel(readl(dsi + DSI_CON_CTRL) | DSI_RESET, dsi + DSI_CON_CTRL);
	writel(readl(dsi + DSI_CON_CTRL) & ~DSI_RESET, dsi + DSI_CON_CTRL);

	return ok;
}

static int mt6835_panel_init_dcs(void __iomem *dsi)
{
	static const u8 cmd01[] = { 0x00, 0x00 };
	static const u8 cmd02[] = { 0xff, 0x87, 0x25, 0x01 };
	static const u8 cmd03[] = { 0x00, 0x80 };
	static const u8 cmd04[] = { 0xff, 0x87, 0x25 };
	static const u8 cmd05[] = { 0x00, 0xb0 };
	static const u8 cmd06[] = { 0xca, 0x05, 0x05, 0x0b };
	static const u8 cmd07[] = { 0x00, 0xb5 };
	static const u8 cmd08[] = { 0xca, 0x03 };
	static const u8 cmd09[] = { 0x00, 0x80 };
	static const u8 cmd10[] = { 0xa7, 0x03 };
	static const u8 cmd11[] = { 0x53, 0x2c };
	static const u8 cmd12[] = { 0x55, 0x01 };
	static const u8 cmd13[] = { 0x35, 0x00 };
	static const u8 cmd14[] = { 0x11, 0x00 };
	static const u8 cmd15[] = { 0x29, 0x00 };
	static const u8 cmd16[] = { 0x51, 0xfc, 0x0f };
	int ok = 0;

	ok += mt6835_dsi_dcs_write(dsi, cmd01, sizeof(cmd01), false);
	ok += mt6835_dsi_dcs_write(dsi, cmd02, sizeof(cmd02), true);
	ok += mt6835_dsi_dcs_write(dsi, cmd03, sizeof(cmd03), false);
	ok += mt6835_dsi_dcs_write(dsi, cmd04, sizeof(cmd04), true);
	ok += mt6835_dsi_dcs_write(dsi, cmd05, sizeof(cmd05), false);
	ok += mt6835_dsi_dcs_write(dsi, cmd06, sizeof(cmd06), true);
	ok += mt6835_dsi_dcs_write(dsi, cmd07, sizeof(cmd07), false);
	ok += mt6835_dsi_dcs_write(dsi, cmd08, sizeof(cmd08), true);
	ok += mt6835_dsi_dcs_write(dsi, cmd09, sizeof(cmd09), false);
	ok += mt6835_dsi_dcs_write(dsi, cmd10, sizeof(cmd10), false);
	ok += mt6835_dsi_dcs_write(dsi, cmd11, sizeof(cmd11), false);
	ok += mt6835_dsi_dcs_write(dsi, cmd12, sizeof(cmd12), false);
	ok += mt6835_dsi_dcs_write(dsi, cmd13, sizeof(cmd13), false);
	ok += mt6835_dsi_dcs_write(dsi, cmd14, sizeof(cmd14), false);
	msleep(100);
	ok += mt6835_dsi_dcs_write(dsi, cmd15, sizeof(cmd15), false);
	ok += mt6835_dsi_dcs_write(dsi, cmd16, sizeof(cmd16), false);
	msleep(20);

	return ok;
}

static void mt6835_stage2_hw_off(struct mt6835_kms *kms);
static void mt6835_stage2_hw_on(struct mt6835_kms *kms, bool log_resume);

/*
 * LK leaves display LARBs in untranslated bypass; cycling DISP once
 * after probe() returns (so really_probe()'s supplier runtime-PM ref on
 * 14022000.larb has been released) switches them to IOMMU translation in
 * TF-A before DRM registration (idea from Haipeng Lin / xt2575-mainline).
 */
static void mt6835_kms_init_work(struct work_struct *work)
{
	struct mt6835_kms *kms = container_of(work, struct mt6835_kms,
					      init_work.work);
	struct device *dev = kms->dev;
	int ret;

	if (dev->pm_domain) {
		struct generic_pm_domain *genpd = pd_to_genpd(dev->pm_domain);

		if (genpd && genpd->power_off && genpd->power_on) {
			ret = genpd->power_off(genpd);
			if (ret) {
				dev_err(dev, "init_work: DISP power_off failed: %d\n",
					ret);
			} else {
				ret = genpd->power_on(genpd);
				if (ret)
					dev_err(dev, "init_work: DISP power_on failed: %d\n",
						ret);
				else
					dev_info(dev, "init_work: DISP hardware power-cycled\n");
			}
		}
	}

	ret = pm_runtime_resume_and_get(dev);
	if (ret) {
		dev_err(dev, "init_work: pm_runtime_resume_and_get failed: %d\n",
			ret);
		return;
	}
	ret = clk_bulk_prepare_enable(ARRAY_SIZE(kms->clks), kms->clks);
	if (ret) {
		dev_err(dev, "init_work: clk_bulk_prepare_enable failed: %d\n",
			ret);
		pm_runtime_put_sync(dev);
		return;
	}

	mt6835_stage2_hw_on(kms, false);
	kms->hw_active = true;
	dev_info(dev, "DISP cycled into IOMMU translation mode\n");

	ret = drm_dev_register(&kms->drm, 0);
	if (ret) {
		dev_err(dev, "init_work: drm_dev_register failed: %d\n", ret);
		return;
	}
	drm_client_setup(&kms->drm, NULL);
	dev_info(dev, "scanout takeover ready (OVL1_2L L0, %dx%d@%d)\n", PANEL_W,
		 PANEL_H, drm_mode_vrefresh(&mt6835_mode));
}

static int mt6835_kms_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np, *bias_np;
	struct resource fb;
	struct mt6835_kms *kms;
	struct drm_device *drm;
	int irq, ret;

	/*
	 * Wait for disp_iommu to finish binding (even past deferred_probe_timeout
	 * while camera LARB clocks load as modules) so we never probe unmapped.
	 */
	if (of_property_present(dev->of_node, "iommus") &&
	    !device_iommu_mapped(dev))
		return -EPROBE_DEFER;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	kms = devm_drm_dev_alloc(dev, &mt6835_drm_driver, struct mt6835_kms, drm);
	if (IS_ERR(kms))
		return PTR_ERR(kms);
	kms->dev = dev;
	drm = &kms->drm;
	INIT_DELAYED_WORK(&kms->init_work, mt6835_kms_init_work);
	kms->hw_active = true;
	platform_set_drvdata(pdev, drm);

	kms->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(kms->regs))
		return PTR_ERR(kms->regs);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	kms->irq = irq;

	kms->clks[0].id = "smi_iommu";
	kms->clks[1].id = "mm_clk";
	kms->clks[2].id = "disp0";
	kms->clks[3].id = "mminfra";
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(kms->clks), kms->clks);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get display clocks\n");

	kms->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(kms->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(kms->reset_gpio),
				     "failed to get reset gpio\n");

	kms->biasp_gpio = devm_gpiod_get(dev, "biasp", GPIOD_ASIS);
	if (IS_ERR(kms->biasp_gpio))
		return dev_err_probe(dev, PTR_ERR(kms->biasp_gpio),
				     "failed to get biasp gpio\n");

	kms->biasn_gpio = devm_gpiod_get(dev, "biasn", GPIOD_ASIS);
	if (IS_ERR(kms->biasn_gpio))
		return dev_err_probe(dev, PTR_ERR(kms->biasn_gpio),
				     "failed to get biasn gpio\n");

	bias_np = of_parse_phandle(dev->of_node, "bias-i2c", 0);
	if (bias_np) {
		kms->bias_i2c = of_find_i2c_device_by_node(bias_np);
		of_node_put(bias_np);
		if (kms->bias_i2c)
			device_link_add(dev, &kms->bias_i2c->dev,
					DL_FLAG_STATELESS);
	}

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;
	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return ret;

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(kms->clks), kms->clks);
	if (ret) {
		pm_runtime_put_sync(dev);
		return ret;
	}

	/* quiesce the bootloader's OVL interrupts before the handler exists */
	writel(0, kms->regs + OVL_INTEN);
	writel(0, kms->regs + OVL_INTSTA);

	ret = mt6835_snapshot_blocks(kms, pdev);
	if (ret) {
		clk_bulk_disable_unprepare(ARRAY_SIZE(kms->clks), kms->clks);
		pm_runtime_put_sync(dev);
		return ret;
	}
	kms->larb0 = kms->blks[BLK_LARB0].base;
	kms->larb1 = kms->blks[BLK_LARB1].base;
	kms->mminfra_cfg = devm_ioremap(dev, 0x1e800000, 0x1000);
	if (!kms->mminfra_cfg) {
		clk_bulk_disable_unprepare(ARRAY_SIZE(kms->clks), kms->clks);
		pm_runtime_put_sync(dev);
		return -ENOMEM;
	}
	kms->saved_mminfra_cg0 = readl(kms->mminfra_cfg + 0x100);
	kms->saved_mminfra_cg1 = readl(kms->mminfra_cfg + 0x110);
	kms->stage2_ready = true;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		dev_warn(dev, "32-bit DMA mask failed: %d\n", ret);

	/* kick the firmware framebuffer (simpledrm) off the display */
	np = of_parse_phandle(dev->of_node, "memory-region", 0);
	if (np) {
		ret = of_address_to_resource(np, 0, &fb);
		of_node_put(np);
		if (!ret) {
			ret = aperture_remove_conflicting_devices(fb.start,
					resource_size(&fb), DRIVER_NAME);
			if (ret)
				return ret;
		}
	}

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;
	drm->mode_config.min_width = PANEL_W;
	drm->mode_config.max_width = PANEL_W;
	drm->mode_config.min_height = PANEL_H;
	drm->mode_config.max_height = PANEL_H;
	drm->mode_config.funcs = &mt6835_mode_config_funcs;
	drm->mode_config.preferred_depth = 24;

	ret = drm_vblank_init(drm, 1);
	if (ret)
		return ret;

	ret = drm_universal_plane_init(drm, &kms->plane, 0, &mt6835_plane_funcs,
				       mt6835_formats, ARRAY_SIZE(mt6835_formats),
				       NULL, DRM_PLANE_TYPE_PRIMARY, NULL);
	if (ret)
		return ret;
	drm_plane_helper_add(&kms->plane, &mt6835_plane_helper_funcs);

	ret = drm_crtc_init_with_planes(drm, &kms->crtc, &kms->plane, NULL,
					&mt6835_crtc_funcs, NULL);
	if (ret)
		return ret;
	drm_crtc_helper_add(&kms->crtc, &mt6835_crtc_helper_funcs);

	ret = drm_simple_encoder_init(drm, &kms->encoder, DRM_MODE_ENCODER_DSI);
	if (ret)
		return ret;
	kms->encoder.possible_crtcs = drm_crtc_mask(&kms->crtc);

	ret = drm_connector_init(drm, &kms->connector, &mt6835_connector_funcs,
				 DRM_MODE_CONNECTOR_DSI);
	if (ret)
		return ret;
	drm_connector_helper_add(&kms->connector, &mt6835_connector_helper_funcs);
	ret = drm_connector_attach_encoder(&kms->connector, &kms->encoder);
	if (ret)
		return ret;

	drm_mode_config_reset(drm);

	ret = devm_request_irq(dev, irq, mt6835_irq, 0, DRIVER_NAME, kms);
	if (ret)
		return ret;

	if (device_iommu_mapped(dev)) {
		mt6835_stage2_hw_off(kms);
		clk_bulk_disable_unprepare(ARRAY_SIZE(kms->clks), kms->clks);
		pm_runtime_put_sync(dev);
		kms->hw_active = false;
		schedule_delayed_work(&kms->init_work, msecs_to_jiffies(50));
		return 0;
	}

	ret = drm_dev_register(drm, 0);
	if (ret)
		return ret;

	drm_client_setup(drm, NULL);
	dev_info(dev, "scanout takeover ready (OVL1_2L L0, %dx%d@%d)\n", PANEL_W,
		 PANEL_H, drm_mode_vrefresh(&mt6835_mode));
	return 0;
}

static void mt6835_kms_remove(struct platform_device *pdev)
{
	struct drm_device *drm = platform_get_drvdata(pdev);
	struct mt6835_kms *kms = to_kms(drm);

	cancel_delayed_work_sync(&kms->init_work);
	drm_dev_unplug(drm);
	drm_atomic_helper_shutdown(drm);
	if (kms->bias_i2c)
		put_device(&kms->bias_i2c->dev);
	if (kms->hw_active) {
		clk_bulk_disable_unprepare(ARRAY_SIZE(kms->clks), kms->clks);
		pm_runtime_put_sync(&pdev->dev);
	}
}

static void mt6835_kms_shutdown(struct platform_device *pdev)
{
	drm_atomic_helper_shutdown(platform_get_drvdata(pdev));
}

static void mt6835_stage2_hw_off(struct mt6835_kms *kms)
{
	void __iomem *dsi = kms->blks[BLK_DSI0].base;
	static const u8 disp_off = 0x28;
	static const u8 sleep_in = 0x10;

	/* Stop upstream engines so DISP AXI/SMI transactions quiesce */
	writel(0, kms->blks[BLK_MUTEX0].base + MUTEX0_EN);
	writel(0, kms->blks[BLK_OVL1_2L].base + OVL_EN);
	writel(0, kms->blks[BLK_OVL0].base + OVL_EN);
	writel(readl(kms->blks[BLK_RDMA0].base + RDMA_GLOBAL_CON) & ~BIT(0),
	       kms->blks[BLK_RDMA0].base + RDMA_GLOBAL_CON);

	/* Stop DSI video mode and switch to LP command mode */
	writel(0, dsi + DSI_START);
	writel(0, dsi + DSI_MODE_CTRL);
	usleep_range(16000, 20000);

	/* Panel display off -> sleep in */
	mt6835_dsi_dcs_write(dsi, &disp_off, 1, false);
	msleep(20);
	mt6835_dsi_dcs_write(dsi, &sleep_in, 1, false);
	msleep(100);

	writel(0, dsi + DSI_START);
	writel(readl(dsi + DSI_CON_CTRL) & ~DSI_EN, dsi + DSI_CON_CTRL);

	/* Panel reset low, then OCP2138 bias off (ENN -> ENP) */
	gpiod_set_value_cansleep(kms->reset_gpio, 0);
	msleep(5);
	gpiod_set_value_cansleep(kms->biasn_gpio, 0);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(kms->biasp_gpio, 0);

	mt6835_mipitx_unprepare(kms->blks[BLK_MIPI_TX0].base);
}

static void mt6835_stage2_hw_on(struct mt6835_kms *kms, bool log_resume)
{
	struct device *dev = kms->dev;
	void __iomem *dsi = kms->blks[BLK_DSI0].base;
	bool sleepout_ok;
	int dcs_ok;
	int i;

	/* Restore MMINFRA_CONFIG CG0/CG1 and MMSYS clock gates/routing */
	writel(~kms->saved_mminfra_cg0, kms->mminfra_cfg + 0x108);
	writel(kms->saved_mminfra_cg0, kms->mminfra_cfg + 0x104);
	writel(~kms->saved_mminfra_cg1, kms->mminfra_cfg + 0x118);
	writel(kms->saved_mminfra_cg1, kms->mminfra_cfg + 0x114);
	mt6835_restore_block(&kms->blks[BLK_MMSYS], true);

	if (device_iommu_mapped(dev)) {
		int r;

		/* LK's boot framebuffer is what we restore first */
		if (kms->saved_l0_addr)
			mt6835_hypmmu_map(kms, kms->saved_l0_addr,
					  (size_t)(kms->saved_l0_pitch & 0xffff) *
					  PANEL_H);
		/* the hypervisor mapping may be lost over an MM_INFRA cycle */
		for (r = 0; r < kms->nr_hyp_ranges; r++)
			mt6835_hypmmu_sync(kms, kms->hyp_ranges[r].start,
					   kms->hyp_ranges[r].end);
	}

	/*
	 * When attached to disp_iommu, mtk-smi owns SMI_COMMON/LARB0/LARB1
	 * and programs MMU_EN=1 on runtime resume; otherwise restore bypass.
	 */
	if (!device_iommu_mapped(dev)) {
		mt6835_restore_block(&kms->blks[BLK_SMI_COMM], false);
		mt6835_restore_block(&kms->blks[BLK_LARB0], false);
		mt6835_restore_block(&kms->blks[BLK_LARB1], false);
		for (i = 0; i < 16; i++) {
			writel(0, kms->larb0 + 0x380 + i * 4);
			writel(0, kms->larb1 + 0x380 + i * 4);
		}
	}

	/* Prepare MIPI_TX0 PLL and exit DSI0 ULPS -> LP-11 before panel reset */
	mt6835_mipitx_prepare(kms);
	mt6835_restore_block(&kms->blks[BLK_DSI0], false);
	writel(0x1f0, dsi + DSI_ROLLBACK_REG);
	writel(readl(dsi + DSI_SHADOW_DEBUG) | DSI_BYPASS_SHADOW,
	       dsi + DSI_SHADOW_DEBUG);
	writel(readl(dsi + DSI_CON_CTRL) | DSI_EN, dsi + DSI_CON_CTRL);
	writel(readl(dsi + DSI_PHY_LCCON) & ~LC_HS_TX_EN,
	       dsi + DSI_PHY_LCCON);
	writel(0, dsi + DSI_MODE_CTRL);

	sleepout_ok = mt6835_dsi_exit_ulps(dsi, kms->blks[BLK_MIPI_TX0].base);

	/* OCP2138 bias on (ENP -> ENN) + panel reset pulse + FT8725 DCS init */
	gpiod_set_value_cansleep(kms->reset_gpio, 0);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(kms->biasp_gpio, 1);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(kms->biasn_gpio, 1);
	usleep_range(5000, 6000);

	if (kms->bias_i2c) {
		i2c_smbus_write_byte_data(kms->bias_i2c, 0x00, 0x0f);
		i2c_smbus_write_byte_data(kms->bias_i2c, 0x01, 0x0f);
		i2c_smbus_write_byte_data(kms->bias_i2c, 0x03, 0x33);
	}

	gpiod_set_value_cansleep(kms->reset_gpio, 1);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(kms->reset_gpio, 0);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(kms->reset_gpio, 1);
	usleep_range(10000, 12000);

	dcs_ok = mt6835_panel_init_dcs(dsi);
	if (log_resume) {
		u32 pwr = mt6835_dsi_dcs_read_reg(dsi, 0x0a);

		dev_info(dev, "stage2 resume: sleepout=%d dcs_ok=%d/16 pwr=0x%08x\n",
			 sleepout_ok, dcs_ok, pwr);
	}

	/* Restore display pipeline config registers (engines still disabled) */
	for (i = BLK_OVL1_2L; i <= BLK_DSC0; i++)
		mt6835_restore_block(&kms->blks[i], false);

	if (device_iommu_mapped(dev))
		/* Disable LK's leftover OVL0 local DMA layer (unmapped physical addr) */
		writel(0, kms->blks[BLK_OVL0].base + OVL_SRC_CON);

	if (kms->saved_l0_addr) {
		writel(kms->saved_l0_con, kms->regs + OVL_L0_CON);
		writel(kms->saved_l0_pitch, kms->regs + OVL_L0_PITCH);
		writel(kms->saved_l0_addr, kms->regs + OVL_L0_ADDR);
	} else {
		/* Keep L0 disabled until first IOMMU-mapped atomic_update() */
		writel(readl(kms->regs + OVL_SRC_CON) & ~OVL_SRC_CON_L0_EN,
		       kms->regs + OVL_SRC_CON);
	}

	/* Restore MUTEX0 config, then enable engines downstream-to-upstream */
	mt6835_restore_block(&kms->blks[BLK_MUTEX0], false);
	writel(kms->saved_dsc_con, kms->blks[BLK_DSC0].base + 0x000);
	writel(kms->saved_rdma_con, kms->blks[BLK_RDMA0].base + RDMA_GLOBAL_CON);
	writel(1, kms->blks[BLK_OVL0].base + OVL_EN);
	writel(1, kms->regs + OVL_EN);
	writel(readl(dsi + DSI_PHY_LCCON) | LC_HS_TX_EN,
	       dsi + DSI_PHY_LCCON);
	writel(kms->saved_dsi_mode, dsi + DSI_MODE_CTRL);
	writel(kms->saved_mutex_en,
	       kms->blks[BLK_MUTEX0].base + MUTEX0_EN);
	writel(0, dsi + DSI_START);
	writel(1, dsi + DSI_START);
}

static int mt6835_kms_suspend(struct device *dev)
{
	struct drm_device *drm = dev_get_drvdata(dev);
	struct mt6835_kms *kms = to_kms(drm);

	flush_delayed_work(&kms->init_work);

	kms->saved_inten = readl(kms->regs + OVL_INTEN);
	kms->saved_l0_con = readl(kms->regs + OVL_L0_CON);
	kms->saved_l0_pitch = readl(kms->regs + OVL_L0_PITCH);
	kms->saved_l0_addr = readl(kms->regs + OVL_L0_ADDR);

	writel(0, kms->regs + OVL_INTEN);
	writel(0, kms->regs + OVL_INTSTA);
	disable_irq(kms->irq);

	if (!kms->stage2_ready)
		return 0;

	mt6835_stage2_hw_off(kms);

	clk_bulk_disable_unprepare(ARRAY_SIZE(kms->clks), kms->clks);
	pm_runtime_put_sync(dev);

	return 0;
}

static int mt6835_kms_resume(struct device *dev)
{
	struct drm_device *drm = dev_get_drvdata(dev);
	struct mt6835_kms *kms = to_kms(drm);
	int ret;

	if (kms->stage2_ready) {
		ret = pm_runtime_resume_and_get(dev);
		if (ret)
			return ret;

		ret = clk_bulk_prepare_enable(ARRAY_SIZE(kms->clks), kms->clks);
		if (ret) {
			pm_runtime_put_sync(dev);
			return ret;
		}

		mt6835_stage2_hw_on(kms, true);
	} else if (kms->saved_l0_addr) {
		writel(kms->saved_l0_con, kms->regs + OVL_L0_CON);
		writel(kms->saved_l0_pitch, kms->regs + OVL_L0_PITCH);
		writel(kms->saved_l0_addr, kms->regs + OVL_L0_ADDR);
	}
	writel(0, kms->regs + OVL_INTSTA);
	writel(kms->saved_inten, kms->regs + OVL_INTEN);
	enable_irq(kms->irq);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mt6835_kms_pm_ops,
				mt6835_kms_suspend, mt6835_kms_resume);

static const struct of_device_id mt6835_kms_of_match[] = {
	{ .compatible = "vegas,mt6835-ovl-kms" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6835_kms_of_match);

static struct platform_driver mt6835_kms_driver = {
	.driver = {
		.name = DRIVER_NAME,
		.of_match_table = mt6835_kms_of_match,
		.pm = pm_sleep_ptr(&mt6835_kms_pm_ops),
	},
	.probe = mt6835_kms_probe,
	.remove = mt6835_kms_remove,
	.shutdown = mt6835_kms_shutdown,
};
module_platform_driver(mt6835_kms_driver);

MODULE_DESCRIPTION("MT6835 display scanout takeover KMS driver");
MODULE_LICENSE("GPL");
