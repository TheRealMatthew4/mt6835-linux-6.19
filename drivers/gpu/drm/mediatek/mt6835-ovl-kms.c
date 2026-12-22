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
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>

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
#define OVL_L0_CON		0x030
#define  L_CON_AEN		BIT(8)
#define OVL_L0_SRC_SIZE		0x038
#define OVL_L0_PITCH		0x044
#define OVL_L0_ADDR		0xf40

#define PANEL_W			1080
#define PANEL_H			2388

struct mt6835_kms {
	struct drm_device drm;
	void __iomem *regs;
	int irq;
	u32 saved_inten;
	u32 saved_l0_con;
	u32 saved_l0_pitch;
	u32 saved_l0_addr;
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

	writel(lower_32_bits(addr), kms->regs + OVL_L0_ADDR);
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

static int mt6835_kms_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np;
	struct resource fb;
	struct mt6835_kms *kms;
	struct drm_device *drm;
	int irq, ret;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	kms = devm_drm_dev_alloc(dev, &mt6835_drm_driver, struct mt6835_kms, drm);
	if (IS_ERR(kms))
		return PTR_ERR(kms);
	drm = &kms->drm;
	platform_set_drvdata(pdev, drm);

	kms->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(kms->regs))
		return PTR_ERR(kms->regs);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	kms->irq = irq;

	/* quiesce the bootloader's OVL interrupts before the handler exists */
	writel(0, kms->regs + OVL_INTEN);
	writel(0, kms->regs + OVL_INTSTA);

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

	drm_dev_unplug(drm);
	drm_atomic_helper_shutdown(drm);
}

static void mt6835_kms_shutdown(struct platform_device *pdev)
{
	drm_atomic_helper_shutdown(platform_get_drvdata(pdev));
}

static int mt6835_kms_suspend(struct device *dev)
{
	struct drm_device *drm = dev_get_drvdata(dev);
	struct mt6835_kms *kms = to_kms(drm);

	kms->saved_inten = readl(kms->regs + OVL_INTEN);
	kms->saved_l0_con = readl(kms->regs + OVL_L0_CON);
	kms->saved_l0_pitch = readl(kms->regs + OVL_L0_PITCH);
	kms->saved_l0_addr = readl(kms->regs + OVL_L0_ADDR);

	writel(0, kms->regs + OVL_INTEN);
	writel(0, kms->regs + OVL_INTSTA);
	disable_irq(kms->irq);

	return 0;
}

static int mt6835_kms_resume(struct device *dev)
{
	struct drm_device *drm = dev_get_drvdata(dev);
	struct mt6835_kms *kms = to_kms(drm);

	if (kms->saved_l0_addr) {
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
