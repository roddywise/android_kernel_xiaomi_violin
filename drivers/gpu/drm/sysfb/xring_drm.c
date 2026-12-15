// SPDX-License-Identifier: GPL-2.0-only
/*
 * Xiaomi XRING O1 Zero-Copy Continuous-Display Dual-DSI DRM KMS driver
 * (Xiaomi Pad 7S Pro 12.5 / violin / O81A)
 *
 * Takes over the UEFI-initialized Dual-DSI Video-Mode DSC 1.2 display pipeline
 * cleanly from simpledrm and provides:
 *  - Zero-copy DRM_GEM_DMA (CMA contiguous WC) direct RCH[9] hardware scanout
 *    (eliminates 27 MB/frame CPU memcpy and non-coherent GPU cache artifacts)
 *  - Hardware-synchronized VSync atomic page flips (verified via SC_BOTH_CFG_RDY)
 *  - Native 144 / 120 / 90 / 60 Hz display modes (shared 1197.504 Mbps DSI link)
 *  - Live Dual-DSI HS DCS + TMG + scene_ctl0 dynamic refresh-rate switching
 *  - DPU Profile 2 voltage/clock boost (750 mV / 557 MHz / 725 MHz) at >=120 Hz
 *  - LPDDR5X hardware vote_mng bandwidth floor voting (DPU channel 5)
 *  - Real-time RCH[9] RDMA/OBUF ARQoS priority & obuf urgent watermarks
 *  - Real hardware DPU online0 VSync IRQ (GIC SPI 236) & DRM vblank pacing
 */

#include <linux/aperture.h>
#include <linux/atomic.h>
#include <linux/completion.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/seq_file.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#include <soc/xring/vote_mng.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_atomic_state_helper.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_device.h>
#include <drm/drm_drv.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_modes.h>
#include <drm/drm_modeset_helper.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>

#define DRIVER_NAME		"xring-drm"
#define DRIVER_DESC		"Xiaomi XRING O1 Zero-Copy Dual-DSI DRM Driver"
#define DRIVER_MAJOR		2
#define DRIVER_MINOR		0

/* Hardware register blocks */
#define XR_DPU_BASE		0xE7000000UL
#define XR_DPU_SIZE		0x5A000UL
#define XR_DSI_CTRL0_BASE	0xE8081000UL
#define XR_DSI_CTRL1_BASE	0xE8181000UL
#define XR_DSI_CTRL_SIZE	0x800UL
#define XR_MEDIA1_CRG_BASE	0xE7A00000UL
#define XR_DVS_MEDIA_BASE	0xEB016000UL
#define XR_CRG_SIZE		0x1000UL

/* LPIS_ACTRL live LPDDR5X frequency status register (ACPU_LPIS_ACTRL + 0x794) */
#define XR_LPIS_DDR_FREQ_ADDR	0xE1508794UL
#define XR_LPIS_DDR_FREQ_MASK	0x00007FFFU

/* DDR DVFS hardware vote channel for DPU (ddr_dvfs_vote.h) */
#define XR_DDR_VOTE_CH_DPU	5U

/* MEDIA1_CRG fast-DFS registers (hiword write mask) */
#define M1_CLKSW0		0x0000
#define   M1_SW_DPU_CORE_SHIFT	0
#define   M1_SW_ACLK_BUS_SHIFT	6
#define   M1_SW_PCLK_CFG_SHIFT	8
#define M1_CLKST0		0x0004
#define M1_CLKDIV1		0x0008
#define   M1_DIV_DPU_CORE_SHIFT	1
#define M1_CLKDIV2		0x000c
#define   M1_DIV_ACLK_BUS_SHIFT	8
#define M1_CLKDIV3		0x0010
#define   M1_DIV_PCLK_CFG_SHIFT	0
#define M1_CLKST1		0x001c

/* DVS_MEDIA hardware voltage voter (ch0 = DPU) */
#define DVS_VOLT_REQ_0		0x0000
#define DVS_ENABLE		0x0068
#define DVS_SW_STATE_ACK	0x0074
#define DVS_CUR_STATE		0x007c
#define DVS_MEDIA_BASE_MV	300U
#define DVS_MEDIA_STEP_MV	5U

/* DPU sub-block offsets */
#define DPU_SCENE_CTL0_OFF	0x00300
#define   SC_NML_RCH_EN		0x00
#define   SC_NML_CMD_UPDT_EN	0x04
#define   SC_BOTH_CFG_RDY	0x08
#define   SC_VIDEO_MOD		0x0c

#define DPU_INTR_OFF		0x00700
#define   INTR_ONL0_EN		0x00
#define   INTR_ONL0_INTS	0x24
#define   INTR_ONL0_RAW		0x48
#define   INTR_VSYNC_BIT	BIT(0)
#define   INTR_EOF_BIT		BIT(1)
#define   INTR_UNDERFLOW_BIT	BIT(8)

#define DPU_RCH9_OFF		0x13000
#define   RCH_LEFT_ADDR0_LO	0x34
#define   RCH_LEFT_ADDR0_HI	0x38
#define   RCH_LEFT_STRIDE0	0x4c
#define   RCH_PIXEL_FORMAT	0x84
#define   RCH_ARQOS_OFFSET	0xb8
/* Exact stock DPU_RT_QOS_PAT from flowctrl_cfg_define.h (rdma={0,0,1,1}, obuf={4,6,8,A}) */
#define   XR_RCH_RT_ARQOS	0x1100A864U

/* Dual-DSI TMG register offsets */
#define DPU_TMG0_OFF		0x51200
#define DPU_TMG1_OFF		0x54200
#define   TMG_EN		0x00
#define   TMG_SCREEN_MODE	0x04
#define   TMG_BASE_SEL		0x08
#define   TMG_HACT		0x0c
#define   TMG_VACT		0x10
#define   TMG_HSA0_HBP0		0x14
#define   TMG_HFP0_VSA0		0x18
#define   TMG_VBP0		0x1c
#define   TMG_VFP0		0x20
#define   TMG_SOF_CFG_LN_NUM	0x58
#define   TMG_OBUF_DFC_L	0x64
#define   TMG_OBUF_DFC_H_URG_L	0x68
#define   TMG_OBUF_URG_H	0x6c
#define   TMG_CMDLIST_LN_START	0xb4
#define   TMG_CMDLIST_LN_END	0xb8
#define   TMG_DDR_ACT_DVFS_LN	0xc4
#define   TMG_UNDERFLOW_CNT_EN	0xfc
#define   TMG_UNDERFLOW_FM_CNT	0x104
#define   TMG_FORCE_UPDATE_EN	0x128
#define   TMG_DVFS_LINE_CNT	100

/* Synopsys DWC MIPI DSI2 Host Controller (CRI) registers */
#define DSI_MODE_STATUS		0x01c
#define DSI_CORE_STATUS		0x020
#define   DSI_CRI_BUSY		BIT(16)
#define DSI_CRI_TX_HDR		0x2c0
#define DSI_CRI_TX_PLD		0x2c4
#define DSI_CRI_TX_CTRL		0x2d0
#define   DSI_CRI_HOLD		BIT(0)

#define XR_PANEL_WIDTH		3200
#define XR_PANEL_HEIGHT		2136
#define XR_PANEL_HALF_W		1600
#define XR_PANEL_WIDTH_MM	264
#define XR_PANEL_HEIGHT_MM	176

static int default_fps = 144;
module_param(default_fps, int, 0444);
MODULE_PARM_DESC(default_fps, "Preferred display refresh rate (144, 120, 90, or 60; default 144)");

static bool use_cpa_pool = true;
module_param(use_cpa_pool, bool, 0444);
MODULE_PARM_DESC(use_cpa_pool, "Bind 256MiB xring_heap_cpa CMA pool for zero-copy scanout (default true)");

struct xring_disp_mode {
	u32 fps;
	u16 hsa;
	u16 hbp;
	u16 hfp;
	u16 vsa;
	u16 vbp;
	u32 vfp;
	u8 dcs_b3;
	u32 ddr_mbps;
};

/*
 * Exact timing table from dsi_panel_o81a_36_02_0a_dualdsi_dsc_lcd_video.dtsi.
 * All 4 modes share lane_rate=1197.504 Mbps, pixel_clk=24.948 MHz, DSC 1.2 PPS.
 */
static const struct xring_disp_mode xring_o81a_modes[] = {
	{ .fps = 144, .hsa = 12, .hbp = 8, .hfp = 25,  .vsa = 2, .vbp = 52,  .vfp = 26,   .dcs_b3 = 0x00, .ddr_mbps = 4266 },
	{ .fps = 120, .hsa = 16, .hbp = 8, .hfp = 69,  .vsa = 2, .vbp = 146, .vfp = 26,   .dcs_b3 = 0x40, .ddr_mbps = 3200 },
	{ .fps = 90,  .hsa = 12, .hbp = 8, .hfp = 213, .vsa = 2, .vbp = 52,  .vfp = 26,   .dcs_b3 = 0x80, .ddr_mbps = 2133 },
	{ .fps = 60,  .hsa = 12, .hbp = 8, .hfp = 73,  .vsa = 2, .vbp = 146, .vfp = 2336, .dcs_b3 = 0x40, .ddr_mbps = 1600 },
};

/* Burst 2: 17 HS DCS Short Writes (DT=0x15), identical across all refresh rates */
static const u8 xring_o81a_dcs_burst2[][2] = {
	{ 0xFF, 0x26 }, { 0xFB, 0x01 }, { 0xA7, 0x05 },
	{ 0xFF, 0x27 }, { 0xFB, 0x01 }, { 0x04, 0x00 }, { 0x05, 0x04 },
	{ 0xFF, 0x2A }, { 0xFB, 0x01 }, { 0xC4, 0x02 },
	{ 0xFF, 0x26 }, { 0xFB, 0x01 }, { 0x3B, 0x00 }, { 0x4B, 0x00 },
	{ 0xFF, 0x22 }, { 0xFB, 0x01 }, { 0xC4, 0x00 },
};

static const u32 xring_primary_plane_formats[] = {
	DRM_FORMAT_XRGB8888,
};

static const u64 xring_primary_plane_modifiers[] = {
	DRM_FORMAT_MOD_LINEAR,
	DRM_FORMAT_MOD_INVALID,
};

struct xring_drm_device {
	struct drm_device drm;

	void __iomem *dpu;
	void __iomem *dsi0;
	void __iomem *dsi1;
	void __iomem *media1_crg;
	void __iomem *dvs_media;
	void __iomem *lpis_ddr_freq;
	bool dpu_high_perf;
	int irq;

	/* LPDDR5X hardware vote_mng (DPU channel 5) */
	struct platform_device *ddr_vote_pdev;
	struct vote_mng *ddr_vote;
	u32 ddr_voted_mbps;
	struct delayed_work ddr_vote_work;

	/* UEFI simplefb fallback (safe target when primary plane is disabled) */
	resource_size_t uefi_fb_phys;
	size_t uefi_fb_size;
	u32 uefi_fb_stride;
	u32 rch_off;

	/* Current hardware scanout state */
	dma_addr_t cur_scanout_addr;
	u32 cur_scanout_stride;
	bool plane_dirty;
	const char *cma_pool_name;

	/* Modesetting objects */
	struct drm_plane primary_plane;
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct drm_connector connector;

	/* Refresh-rate, VSync & atomic flip completion */
	struct mutex mode_lock;
	int cur_mode_idx;
	spinlock_t irq_lock;
	bool vblank_enabled;
	struct completion vsync_comp;
	struct drm_pending_vblank_event *pending_event;
	u32 pending_event_vblanks;
	atomic64_t vsync_count;
	atomic64_t flip_count;
	atomic64_t underflow_count;
	ktime_t rate_window_start;
	u64 rate_window_frames;
	u32 measured_mhz_fps;

	struct dentry *dbg_dir;
};

static inline struct xring_drm_device *to_xring_drm(struct drm_device *dev)
{
	return container_of(dev, struct xring_drm_device, drm);
}

/* -------------------------------------------------------------------------
 * LPDDR5X hardware bandwidth floor voting (vote_mng_xctrlddr ch 5)
 * ------------------------------------------------------------------------- */

static u32 xring_ddr_get_cur_mbps(struct xring_drm_device *xdev)
{
	if (!xdev->lpis_ddr_freq)
		return 0;
	return readl(xdev->lpis_ddr_freq) & XR_LPIS_DDR_FREQ_MASK;
}

static void xring_ddr_vote_ensure(struct xring_drm_device *xdev)
{
	struct device_node *np;
	struct platform_device *ddr_pdev;
	struct vote_mng *vm;

	if (xdev->ddr_vote)
		return;

	np = of_find_compatible_node(NULL, NULL, "xring,ddr_vote_dev");
	if (!np)
		return;

	ddr_pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!ddr_pdev)
		return;

	vm = vote_mng_get(&ddr_pdev->dev, "vote_mng_ddr_vote_dev");
	if (!IS_ERR_OR_NULL(vm)) {
		xdev->ddr_vote = vm;
		xdev->ddr_vote_pdev = ddr_pdev;
		drm_info(&xdev->drm,
			 "bound LPDDR5X vote_mng (DPU ch=%u, cur=%u Mbps)\n",
			 XR_DDR_VOTE_CH_DPU, xring_ddr_get_cur_mbps(xdev));
	} else {
		platform_device_put(ddr_pdev);
	}
}

static void xring_ddr_vote_set_mbps(struct xring_drm_device *xdev, u32 mbps)
{
	int ret;

	xring_ddr_vote_ensure(xdev);
	if (!xdev->ddr_vote)
		return;

	if (xdev->ddr_voted_mbps == mbps)
		return;

	ret = vote_mng_vote_dmd(xdev->ddr_vote, XR_DDR_VOTE_CH_DPU, mbps);
	if (ret) {
		drm_warn(&xdev->drm, "DDR vote_dmd %u Mbps failed (%d)\n", mbps, ret);
		return;
	}
	xdev->ddr_voted_mbps = mbps;
}

static void xring_ddr_vote_work_fn(struct work_struct *work)
{
	struct xring_drm_device *xdev =
		container_of(to_delayed_work(work), struct xring_drm_device, ddr_vote_work);
	u32 target;

	mutex_lock(&xdev->mode_lock);
	target = xring_o81a_modes[xdev->cur_mode_idx].ddr_mbps;
	xring_ddr_vote_set_mbps(xdev, target);
	mutex_unlock(&xdev->mode_lock);

	if (!xdev->ddr_vote)
		schedule_delayed_work(&xdev->ddr_vote_work, msecs_to_jiffies(2000));
}

/* -------------------------------------------------------------------------
 * Synopsys DSI2 CRI HS packet transmission (broadcast to dsi0 + dsi1)
 * ------------------------------------------------------------------------- */

static int xring_dsi_wait_cri_idle(void __iomem *dsi)
{
	u32 val;

	return readl_poll_timeout_atomic(dsi + DSI_CORE_STATUS, val,
					 !(val & DSI_CRI_BUSY), 10, 25000);
}

static void xring_dsi_send_long2_hs(void __iomem *dsi, u8 b0, u8 b1)
{
	u32 pld = (u32)b0 | ((u32)b1 << 8);
	u32 hdr = (0U << 24) | (0U << 16) | (2U << 8) | 0x39U;

	writel(pld, dsi + DSI_CRI_TX_PLD);
	writel(hdr, dsi + DSI_CRI_TX_HDR);
}

static void xring_dsi_send_short1_hs(void __iomem *dsi, u8 cmd, u8 param)
{
	u32 hdr = (0U << 24) | ((u32)param << 16) | ((u32)cmd << 8) | 0x15U;

	writel(hdr, dsi + DSI_CRI_TX_HDR);
}

static int xring_dsi_send_timing_switch_cmds(struct xring_drm_device *xdev, u8 dcs_b3)
{
	void __iomem *ctrls[2] = { xdev->dsi0, xdev->dsi1 };
	int p, i, ret;

	/* Burst 1: 3 HS Long Writes (FF 10, FB 01, B3 <dcs_b3>) */
	for (p = 0; p < 2; p++) {
		ret = xring_dsi_wait_cri_idle(ctrls[p]);
		if (ret) {
			drm_err(&xdev->drm, "dsi%d CRI busy before burst1\n", p);
			return ret;
		}
	}

	for (p = 0; p < 2; p++)
		writel(DSI_CRI_HOLD, ctrls[p] + DSI_CRI_TX_CTRL);

	for (p = 0; p < 2; p++) {
		xring_dsi_send_long2_hs(ctrls[p], 0xFF, 0x10);
		xring_dsi_send_long2_hs(ctrls[p], 0xFB, 0x01);
		xring_dsi_send_long2_hs(ctrls[p], 0xB3, dcs_b3);
	}

	for (p = 0; p < 2; p++)
		writel(0, ctrls[p] + DSI_CRI_TX_CTRL);

	for (p = 0; p < 2; p++) {
		ret = xring_dsi_wait_cri_idle(ctrls[p]);
		if (ret) {
			drm_err(&xdev->drm, "dsi%d CRI timeout after burst1\n", p);
			return ret;
		}
	}

	/* Burst 2: 17 HS Short Writes */
	for (p = 0; p < 2; p++)
		writel(DSI_CRI_HOLD, ctrls[p] + DSI_CRI_TX_CTRL);

	for (p = 0; p < 2; p++) {
		for (i = 0; i < ARRAY_SIZE(xring_o81a_dcs_burst2); i++)
			xring_dsi_send_short1_hs(ctrls[p],
						 xring_o81a_dcs_burst2[i][0],
						 xring_o81a_dcs_burst2[i][1]);
	}

	for (p = 0; p < 2; p++)
		writel(0, ctrls[p] + DSI_CRI_TX_CTRL);

	for (p = 0; p < 2; p++) {
		ret = xring_dsi_wait_cri_idle(ctrls[p]);
		if (ret) {
			drm_err(&xdev->drm, "dsi%d CRI timeout after burst2\n", p);
			return ret;
		}
	}

	return 0;
}

/* -------------------------------------------------------------------------
 * DPU voltage/clock scaling (DVS_MEDIA + MEDIA1_CRG) & Dual-DSI TMG setup
 * ------------------------------------------------------------------------- */

static inline u32 xr_himask(u32 shift, u32 width, u32 val)
{
	u32 mask = (1U << width) - 1U;

	return ((mask << shift) << 16) | ((val & mask) << shift);
}

static u32 xring_dvs_media_get_mv(struct xring_drm_device *xdev)
{
	u32 state, code;

	if (!xdev->dvs_media)
		return 0;
	state = readl(xdev->dvs_media + DVS_CUR_STATE);
	code = (state >> 21) & 0xffU;
	return DVS_MEDIA_BASE_MV + code * DVS_MEDIA_STEP_MV;
}

static int xring_dvs_media_set_mv(struct xring_drm_device *xdev, u32 mv)
{
	void __iomem *dvs = xdev->dvs_media;
	u32 dac_code, val;
	int ret;

	if (!dvs)
		return -ENODEV;

	dac_code = DIV_ROUND_UP(mv - DVS_MEDIA_BASE_MV, DVS_MEDIA_STEP_MV);

	ret = readl_poll_timeout_atomic(dvs + DVS_SW_STATE_ACK, val,
					val & BIT(0), 1, 2000);
	if (ret) {
		drm_err(&xdev->drm, "dvs_media pre-ack timeout (ack=0x%x)\n", val);
		return ret;
	}

	writel((0x1ffU << 16) | BIT(8) | (dac_code & 0xffU), dvs + DVS_VOLT_REQ_0);
	udelay(1);

	ret = readl_poll_timeout_atomic(dvs + DVS_SW_STATE_ACK, val,
					val & BIT(0), 1, 2000);
	if (ret) {
		drm_err(&xdev->drm, "dvs_media post-ack timeout (ack=0x%x cur=%umV)\n",
			val, xring_dvs_media_get_mv(xdev));
		return ret;
	}

	writel((BIT(8) << 16), dvs + DVS_VOLT_REQ_0);

	if (mv >= 750 && xring_dvs_media_get_mv(xdev) < mv) {
		drm_err(&xdev->drm, "dvs_media voltage below target (%umV < %umV)\n",
			xring_dvs_media_get_mv(xdev), mv);
		return -EIO;
	}
	return 0;
}

static void xring_media1_set_clks(struct xring_drm_device *xdev, bool high_perf)
{
	void __iomem *crg = xdev->media1_crg;
	unsigned long flags;

	if (!crg)
		return;

	/*
	 * Glitch-free fast-DFS sequence matching stock clk-o1.c / xr-clk-fast-dfs.c:
	 *  Profile 1 (<=90Hz):  core=483.3MHz(sw=2,div=3), aclk=557.1MHz(sw=1,div=3), pclk=185.7MHz(sw=1,div=9)
	 *  Profile 2 (>=120Hz): core=557.1MHz(sw=1,div=3), aclk=725.0MHz(sw=2,div=2), pclk=241.7MHz(sw=2,div=6)
	 */
	local_irq_save(flags);
	if (high_perf) {
		writel(xr_himask(M1_DIV_DPU_CORE_SHIFT, 6, 4 - 1), crg + M1_CLKDIV1);
		udelay(1);
		writel(xr_himask(M1_SW_DPU_CORE_SHIFT, 2, 1), crg + M1_CLKSW0);
		udelay(1);
		writel(xr_himask(M1_DIV_DPU_CORE_SHIFT, 6, 3 - 1), crg + M1_CLKDIV1);
		udelay(2);

		writel(xr_himask(M1_DIV_ACLK_BUS_SHIFT, 6, 3 - 1), crg + M1_CLKDIV2);
		udelay(1);
		writel(xr_himask(M1_SW_ACLK_BUS_SHIFT, 2, 2), crg + M1_CLKSW0);
		udelay(1);
		writel(xr_himask(M1_DIV_ACLK_BUS_SHIFT, 6, 2 - 1), crg + M1_CLKDIV2);
		udelay(2);

		writel(xr_himask(M1_DIV_PCLK_CFG_SHIFT, 6, 9 - 1), crg + M1_CLKDIV3);
		udelay(1);
		writel(xr_himask(M1_SW_PCLK_CFG_SHIFT, 2, 2), crg + M1_CLKSW0);
		udelay(1);
		writel(xr_himask(M1_DIV_PCLK_CFG_SHIFT, 6, 6 - 1), crg + M1_CLKDIV3);
		udelay(2);
	} else {
		writel(xr_himask(M1_DIV_DPU_CORE_SHIFT, 6, 4 - 1), crg + M1_CLKDIV1);
		udelay(1);
		writel(xr_himask(M1_SW_DPU_CORE_SHIFT, 2, 2), crg + M1_CLKSW0);
		udelay(1);
		writel(xr_himask(M1_DIV_DPU_CORE_SHIFT, 6, 3 - 1), crg + M1_CLKDIV1);
		udelay(2);

		writel(xr_himask(M1_DIV_ACLK_BUS_SHIFT, 6, 3 - 1), crg + M1_CLKDIV2);
		udelay(1);
		writel(xr_himask(M1_SW_ACLK_BUS_SHIFT, 2, 1), crg + M1_CLKSW0);
		udelay(2);

		writel(xr_himask(M1_DIV_PCLK_CFG_SHIFT, 6, 9 - 1), crg + M1_CLKDIV3);
		udelay(1);
		writel(xr_himask(M1_SW_PCLK_CFG_SHIFT, 2, 1), crg + M1_CLKSW0);
		udelay(2);
	}
	local_irq_restore(flags);
}

static void xring_dpu_set_perf(struct xring_drm_device *xdev, bool high_perf)
{
	int ret;

	if (!xdev->media1_crg || !xdev->dvs_media)
		return;
	if (xdev->dpu_high_perf == high_perf)
		return;

	if (high_perf) {
		ret = xring_dvs_media_set_mv(xdev, 750);
		if (ret) {
			drm_warn(&xdev->drm,
				 "skipping DPU 557MHz boost because DVS 750mV failed (%d)\n", ret);
			return;
		}
		xring_media1_set_clks(xdev, true);
		xdev->dpu_high_perf = true;
	} else {
		xring_media1_set_clks(xdev, false);
		xring_dvs_media_set_mv(xdev, 650);
		xdev->dpu_high_perf = false;
	}
}

static void xring_tmg_write_mode(void __iomem *tmg, const struct xring_disp_mode *m,
				 bool is_master)
{
	u32 vblk = m->vsa + m->vbp;
	u32 vtotal = XR_PANEL_HEIGHT + vblk + m->vfp;
	u32 ln_end_v1 = vtotal - 100;
	u32 ln_end_v2 = vtotal - m->vfp + 6;
	u32 cmdlist_end, cmdlist_start;
	u32 sof_ln, sof_cfg, dvfs_ln, reg_end;

	if (is_master) {
		cmdlist_end = ((ln_end_v1 - 1) >= ln_end_v2) ? (ln_end_v1 - 1) : ln_end_v2;
		cmdlist_start = cmdlist_end - 3;
	} else {
		cmdlist_end = (ln_end_v1 >= (ln_end_v2 + 1)) ? ln_end_v1 : (ln_end_v2 + 1);
		cmdlist_start = cmdlist_end - 5;
	}

	if (vblk >= 80) {
		sof_ln = 80;
	} else {
		u32 sof_ref = 80 - vblk;

		sof_ln = ((vtotal - cmdlist_end - 1) < sof_ref) ?
			 (vtotal - cmdlist_end - 1 + vblk) : 80;
	}

	if (vblk > sof_ln)
		sof_cfg = sof_ln;
	else
		sof_cfg = (1U << 16) | (sof_ln - vblk);

	dvfs_ln = (vblk + TMG_DVFS_LINE_CNT) |
		  ((vblk + XR_PANEL_HEIGHT - TMG_DVFS_LINE_CNT) << 16);

	writel(((u32)m->hbp << 16) | m->hsa, tmg + TMG_HSA0_HBP0);
	writel(((u32)m->vsa << 16) | m->hfp, tmg + TMG_HFP0_VSA0);
	writel(m->vbp, tmg + TMG_VBP0);
	writel(m->vfp, tmg + TMG_VFP0);

	writel(cmdlist_start & 0xfffffU, tmg + TMG_CMDLIST_LN_START);
	reg_end = readl(tmg + TMG_CMDLIST_LN_END);
	reg_end = (reg_end & ~0xfffffU) | (cmdlist_end & 0xfffffU);
	writel(reg_end, tmg + TMG_CMDLIST_LN_END);

	writel(sof_cfg, tmg + TMG_SOF_CFG_LN_NUM);
	writel(dvfs_ln, tmg + TMG_DDR_ACT_DVFS_LN);

	/* Update obuf urgent watermarks (60us depth at 8bpp DSC, 240-bit obuf) */
	{
		u32 urg = (u32)div64_u64(60ULL * m->fps * vtotal * 8ULL * XR_PANEL_HALF_W,
					 1000000ULL * 240ULL);
		u32 urg_l = urg / 2;
		u32 urg_h = (urg * 11) / 20;
		u32 r64 = readl(tmg + TMG_OBUF_DFC_L);
		u32 r6c = readl(tmg + TMG_OBUF_URG_H);

		r64 = (r64 & ~(0x1fffU << 16)) | ((urg & 0x1fffU) << 16);
		writel(r64, tmg + TMG_OBUF_DFC_L);
		writel((urg & 0x1fffU) | ((urg_l & 0x1fffU) << 16),
		       tmg + TMG_OBUF_DFC_H_URG_L);
		r6c = (r6c & ~0x1fffU) | (urg_h & 0x1fffU);
		writel(r6c, tmg + TMG_OBUF_URG_H);
	}

	/* Enable hardware per-frame underflow counter & VSync shadow update */
	writel(1, tmg + TMG_UNDERFLOW_CNT_EN);
	writel(0x2, tmg + TMG_FORCE_UPDATE_EN);
}

static void xring_scene_ctl0_commit(struct xring_drm_device *xdev)
{
	void __iomem *sc = xdev->dpu + DPU_SCENE_CTL0_OFF;

	writel(1, sc + SC_NML_CMD_UPDT_EN);
	wmb();
	writel(1, sc + SC_BOTH_CFG_RDY);
}

static void xring_wait_one_vsync(struct xring_drm_device *xdev)
{
	unsigned long flags;
	bool enabled;

	spin_lock_irqsave(&xdev->irq_lock, flags);
	enabled = xdev->vblank_enabled;
	reinit_completion(&xdev->vsync_comp);
	spin_unlock_irqrestore(&xdev->irq_lock, flags);

	if (enabled) {
		wait_for_completion_timeout(&xdev->vsync_comp, msecs_to_jiffies(40));
		return;
	}

	spin_lock_irqsave(&xdev->irq_lock, flags);
	writel(INTR_VSYNC_BIT, xdev->dpu + DPU_INTR_OFF + INTR_ONL0_INTS);
	writel(readl(xdev->dpu + DPU_INTR_OFF + INTR_ONL0_EN) | INTR_VSYNC_BIT,
	       xdev->dpu + DPU_INTR_OFF + INTR_ONL0_EN);
	reinit_completion(&xdev->vsync_comp);
	spin_unlock_irqrestore(&xdev->irq_lock, flags);

	wait_for_completion_timeout(&xdev->vsync_comp, msecs_to_jiffies(40));

	spin_lock_irqsave(&xdev->irq_lock, flags);
	if (!xdev->vblank_enabled)
		writel(readl(xdev->dpu + DPU_INTR_OFF + INTR_ONL0_EN) & ~INTR_VSYNC_BIT,
		       xdev->dpu + DPU_INTR_OFF + INTR_ONL0_EN);
	spin_unlock_irqrestore(&xdev->irq_lock, flags);
}

static int xring_drm_apply_mode_idx(struct xring_drm_device *xdev, int mode_idx)
{
	const struct xring_disp_mode *m;
	bool need_high;
	int ret;

	if (mode_idx < 0 || mode_idx >= ARRAY_SIZE(xring_o81a_modes))
		return -EINVAL;

	mutex_lock(&xdev->mode_lock);
	m = &xring_o81a_modes[mode_idx];
	need_high = (m->fps >= 120);

	if (mode_idx == xdev->cur_mode_idx) {
		/* Still ensure perf & DDR floor are applied (e.g. boot 120Hz) */
		if (need_high)
			xring_dpu_set_perf(xdev, true);
		xring_ddr_vote_set_mbps(xdev, m->ddr_mbps);
		mutex_unlock(&xdev->mode_lock);
		return 0;
	}

	/* Boost DDR floor & DPU clocks/voltage BEFORE switching up */
	if (m->ddr_mbps > xdev->ddr_voted_mbps)
		xring_ddr_vote_set_mbps(xdev, m->ddr_mbps);
	if (need_high)
		xring_dpu_set_perf(xdev, true);

	/* Align switch cleanly right after a VSync boundary */
	xring_wait_one_vsync(xdev);

	/* 1. Send panel timing-switch DCS commands in HS to both DSI ports */
	ret = xring_dsi_send_timing_switch_cmds(xdev, m->dcs_b3);
	if (ret) {
		mutex_unlock(&xdev->mode_lock);
		return ret;
	}

	/* 2. Program Dual-DSI TMG0 & TMG1 timing registers */
	xring_tmg_write_mode(xdev->dpu + DPU_TMG0_OFF, m, true);
	xring_tmg_write_mode(xdev->dpu + DPU_TMG1_OFF, m, false);

	/* 3. Latch TMG shadow registers atomically at next VSync */
	xring_scene_ctl0_commit(xdev);

	xdev->cur_mode_idx = mode_idx;
	xdev->rate_window_start = ktime_get();
	xdev->rate_window_frames = 0;

	/* Wait two VSyncs for hardware to latch new timing and settle */
	xring_wait_one_vsync(xdev);
	if (!need_high)
		xring_dpu_set_perf(xdev, false);
	if (m->ddr_mbps < xdev->ddr_voted_mbps)
		xring_ddr_vote_set_mbps(xdev, m->ddr_mbps);
	writel(INTR_UNDERFLOW_BIT, xdev->dpu + DPU_INTR_OFF + INTR_ONL0_INTS);
	xring_wait_one_vsync(xdev);

	drm_info(&xdev->drm,
		 "switched display to %ux%u@%uHz (b3=0x%02x perf=%d ddr=%u/%uMbps cfg_rdy=%u uf_raw=%u)\n",
		 XR_PANEL_WIDTH, XR_PANEL_HEIGHT, m->fps, m->dcs_b3,
		 xdev->dpu_high_perf, xdev->ddr_voted_mbps,
		 xring_ddr_get_cur_mbps(xdev),
		 readl(xdev->dpu + DPU_SCENE_CTL0_OFF + SC_BOTH_CFG_RDY) & 1,
		 !!(readl(xdev->dpu + DPU_INTR_OFF + INTR_ONL0_RAW) & INTR_UNDERFLOW_BIT));

	mutex_unlock(&xdev->mode_lock);
	return 0;
}

static int xring_find_mode_idx_for_drm_mode(const struct drm_display_mode *mode)
{
	int vref = drm_mode_vrefresh(mode);
	int i;

	if (mode->hdisplay != XR_PANEL_WIDTH || mode->vdisplay != XR_PANEL_HEIGHT)
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(xring_o81a_modes); i++) {
		if (abs((int)xring_o81a_modes[i].fps - vref) <= 2)
			return i;
	}
	return -EINVAL;
}

static int xring_detect_boot_mode_idx(struct xring_drm_device *xdev)
{
	void __iomem *tmg0 = xdev->dpu + DPU_TMG0_OFF;
	u32 hfp = readl(tmg0 + TMG_HFP0_VSA0) & 0x3fff;
	u32 vbp = readl(tmg0 + TMG_VBP0) & 0x3fff;
	u32 vfp = readl(tmg0 + TMG_VFP0) & 0xfffff;
	int i;

	for (i = 0; i < ARRAY_SIZE(xring_o81a_modes); i++) {
		if (xring_o81a_modes[i].hfp == hfp &&
		    xring_o81a_modes[i].vbp == vbp &&
		    xring_o81a_modes[i].vfp == vfp)
			return i;
	}
	return 1; /* fallback 120 Hz */
}

static void xring_fill_drm_mode(struct drm_display_mode *mode,
				const struct xring_disp_mode *m,
				bool preferred)
{
	u32 hdisplay = XR_PANEL_WIDTH;
	u32 hsync_start = hdisplay + m->hfp * 2;
	u32 hsync_end = hsync_start + m->hsa * 2;
	u32 htotal = hsync_end + m->hbp * 2;
	u32 vdisplay = XR_PANEL_HEIGHT;
	u32 vsync_start = vdisplay + m->vfp;
	u32 vsync_end = vsync_start + m->vsa;
	u32 vtotal = vsync_end + m->vbp;

	memset(mode, 0, sizeof(*mode));
	mode->hdisplay = hdisplay;
	mode->hsync_start = hsync_start;
	mode->hsync_end = hsync_end;
	mode->htotal = htotal;
	mode->vdisplay = vdisplay;
	mode->vsync_start = vsync_start;
	mode->vsync_end = vsync_end;
	mode->vtotal = vtotal;
	mode->clock = DIV_ROUND_CLOSEST_ULL((u64)htotal * vtotal * m->fps, 1000ULL);
	mode->width_mm = XR_PANEL_WIDTH_MM;
	mode->height_mm = XR_PANEL_HEIGHT_MM;
	mode->type = DRM_MODE_TYPE_DRIVER | (preferred ? DRM_MODE_TYPE_PREFERRED : 0);
	drm_mode_set_name(mode);
}

/* -------------------------------------------------------------------------
 * DPU online0 hardware VSync IRQ handler + hardware-verified flip completion
 * ------------------------------------------------------------------------- */

static irqreturn_t xring_drm_irq_handler(int irq, void *data)
{
	struct xring_drm_device *xdev = data;
	void __iomem *ir = xdev->dpu + DPU_INTR_OFF;
	u32 status;

	status = readl(ir + INTR_ONL0_INTS);
	if (!status)
		return IRQ_NONE;

	/* W1C clear all active interrupts before servicing */
	writel(status, ir + INTR_ONL0_INTS);

	if (status & INTR_VSYNC_BIT) {
		ktime_t now = ktime_get();
		unsigned long flags;

		atomic64_inc(&xdev->vsync_count);
		xdev->rate_window_frames++;
		if (xdev->rate_window_frames >= 60) {
			s64 dt_ns = ktime_to_ns(ktime_sub(now, xdev->rate_window_start));

			if (dt_ns > 0)
				xdev->measured_mhz_fps =
					div64_u64(xdev->rate_window_frames * 1000000000000ULL,
						  (u64)dt_ns);
			xdev->rate_window_start = now;
			xdev->rate_window_frames = 0;
		}
		complete_all(&xdev->vsync_comp);
		drm_crtc_handle_vblank(&xdev->crtc);

		spin_lock_irqsave(&xdev->drm.event_lock, flags);
		if (xdev->pending_event) {
			u32 cfg_rdy = readl(xdev->dpu + DPU_SCENE_CTL0_OFF + SC_BOTH_CFG_RDY) & 1;

			xdev->pending_event_vblanks++;
			if (!cfg_rdy || xdev->pending_event_vblanks >= 2) {
				drm_crtc_send_vblank_event(&xdev->crtc, xdev->pending_event);
				xdev->pending_event = NULL;
				xdev->pending_event_vblanks = 0;
				drm_crtc_vblank_put(&xdev->crtc);
			}
		}
		spin_unlock_irqrestore(&xdev->drm.event_lock, flags);
	}

	if (status & INTR_UNDERFLOW_BIT) {
		atomic64_inc(&xdev->underflow_count);
		dev_warn_ratelimited(xdev->drm.dev, "DPU online0 underflow IRQ\n");
	}

	return IRQ_HANDLED;
}

/* -------------------------------------------------------------------------
 * Zero-Copy RCH[9] Primary Plane + CRTC + Connector callbacks
 * ------------------------------------------------------------------------- */

static void xring_rch9_program(struct xring_drm_device *xdev,
			       dma_addr_t addr, u32 stride)
{
	void __iomem *rch = xdev->dpu + xdev->rch_off;

	writel(lower_32_bits(addr), rch + RCH_LEFT_ADDR0_LO);
	writel(upper_32_bits(addr) & 0xfffU, rch + RCH_LEFT_ADDR0_HI);
	writel(stride & 0xffffU, rch + RCH_LEFT_STRIDE0);
	writel(XR_RCH_RT_ARQOS, rch + RCH_ARQOS_OFFSET);

	xdev->cur_scanout_addr = addr;
	xdev->cur_scanout_stride = stride;
}

static int xring_drm_plane_atomic_check(struct drm_plane *plane,
					struct drm_atomic_commit *state)
{
	struct drm_plane_state *new_plane_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *new_crtc_state;
	struct drm_framebuffer *fb = new_plane_state->fb;
	int ret;

	if (!new_plane_state->crtc || !fb)
		return 0;

	new_crtc_state = drm_atomic_get_new_crtc_state(state, new_plane_state->crtc);
	if (!new_crtc_state)
		return -EINVAL;

	ret = drm_atomic_helper_check_plane_state(new_plane_state, new_crtc_state,
						  DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING,
						  false, false);
	if (ret)
		return ret;

	if (!new_plane_state->visible)
		return 0;

	if (fb->pitches[0] > 0xffffU || (fb->pitches[0] & 0xfU))
		return -EINVAL;

	return 0;
}

static void xring_drm_plane_atomic_update(struct drm_plane *plane,
					  struct drm_atomic_commit *state)
{
	struct drm_plane_state *new_plane_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct drm_framebuffer *fb = new_plane_state->fb;
	struct xring_drm_device *xdev = to_xring_drm(plane->dev);
	dma_addr_t addr;

	if (!fb || !new_plane_state->visible)
		return;

	addr = drm_fb_dma_get_gem_addr(fb, new_plane_state, 0);
	if (!addr)
		return;

	xring_rch9_program(xdev, addr, fb->pitches[0]);
	xdev->plane_dirty = true;
}

static void xring_drm_plane_atomic_disable(struct drm_plane *plane,
					   struct drm_atomic_commit *state)
{
	struct xring_drm_device *xdev = to_xring_drm(plane->dev);

	/*
	 * Point RCH[9] back to the permanent UEFI reserved framebuffer before
	 * userspace frees its CMA scanout buffer so DPU DMA never reads freed RAM.
	 */
	if (xdev->uefi_fb_phys) {
		xring_rch9_program(xdev, xdev->uefi_fb_phys, xdev->uefi_fb_stride);
		xring_scene_ctl0_commit(xdev);
		xdev->plane_dirty = false;
		xring_wait_one_vsync(xdev);
	}
}

static const struct drm_plane_helper_funcs xring_primary_plane_helper_funcs = {
	.atomic_check = xring_drm_plane_atomic_check,
	.atomic_update = xring_drm_plane_atomic_update,
	.atomic_disable = xring_drm_plane_atomic_disable,
	.get_scanout_buffer = drm_fb_dma_get_scanout_buffer,
};

static const struct drm_plane_funcs xring_primary_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.reset = drm_atomic_helper_plane_reset,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_plane_destroy_state,
};

static enum drm_mode_status xring_drm_crtc_mode_valid(struct drm_crtc *crtc,
						      const struct drm_display_mode *mode)
{
	return (xring_find_mode_idx_for_drm_mode(mode) >= 0) ? MODE_OK : MODE_BAD;
}

static void xring_drm_crtc_atomic_enable(struct drm_crtc *crtc,
					 struct drm_atomic_commit *state)
{
	struct xring_drm_device *xdev = to_xring_drm(crtc->dev);
	struct drm_crtc_state *new_state = drm_atomic_get_new_crtc_state(state, crtc);
	int mode_idx;

	if (new_state) {
		mode_idx = xring_find_mode_idx_for_drm_mode(&new_state->adjusted_mode);
		if (mode_idx >= 0)
			xring_drm_apply_mode_idx(xdev, mode_idx);
	}
	drm_crtc_vblank_on(crtc);
}

static void xring_drm_crtc_atomic_disable(struct drm_crtc *crtc,
					  struct drm_atomic_commit *state)
{
	struct xring_drm_device *xdev = to_xring_drm(crtc->dev);
	unsigned long flags;

	spin_lock_irqsave(&crtc->dev->event_lock, flags);
	if (xdev->pending_event) {
		drm_crtc_send_vblank_event(crtc, xdev->pending_event);
		xdev->pending_event = NULL;
		xdev->pending_event_vblanks = 0;
		drm_crtc_vblank_put(crtc);
	}
	if (crtc->state->event) {
		drm_crtc_send_vblank_event(crtc, crtc->state->event);
		crtc->state->event = NULL;
	}
	spin_unlock_irqrestore(&crtc->dev->event_lock, flags);

	drm_crtc_vblank_off(crtc);
}

static void xring_drm_crtc_atomic_flush(struct drm_crtc *crtc,
					struct drm_atomic_commit *state)
{
	struct xring_drm_device *xdev = to_xring_drm(crtc->dev);
	struct drm_crtc_state *new_state = drm_atomic_get_new_crtc_state(state, crtc);
	struct drm_pending_vblank_event *event;
	unsigned long flags;

	if (new_state && new_state->active && new_state->mode_changed) {
		int mode_idx = xring_find_mode_idx_for_drm_mode(&new_state->adjusted_mode);

		if (mode_idx >= 0)
			xring_drm_apply_mode_idx(xdev, mode_idx);
	}

	spin_lock_irqsave(&crtc->dev->event_lock, flags);

	if (xdev->plane_dirty) {
		xring_scene_ctl0_commit(xdev);
		xdev->plane_dirty = false;
		atomic64_inc(&xdev->flip_count);
	}

	event = new_state ? new_state->event : NULL;
	if (event) {
		new_state->event = NULL;
		if (xdev->pending_event) {
			drm_crtc_send_vblank_event(crtc, xdev->pending_event);
			xdev->pending_event = NULL;
			xdev->pending_event_vblanks = 0;
			drm_crtc_vblank_put(crtc);
		}
		if (drm_crtc_vblank_get(crtc) == 0) {
			xdev->pending_event = event;
			xdev->pending_event_vblanks = 0;
		} else {
			drm_crtc_send_vblank_event(crtc, event);
		}
	}

	spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
}

static int xring_drm_crtc_enable_vblank(struct drm_crtc *crtc)
{
	struct xring_drm_device *xdev = to_xring_drm(crtc->dev);
	void __iomem *ir = xdev->dpu + DPU_INTR_OFF;
	unsigned long flags;

	spin_lock_irqsave(&xdev->irq_lock, flags);
	xdev->vblank_enabled = true;
	xdev->rate_window_start = ktime_get();
	xdev->rate_window_frames = 0;
	writel(INTR_VSYNC_BIT | INTR_UNDERFLOW_BIT, ir + INTR_ONL0_INTS);
	writel(readl(ir + INTR_ONL0_EN) | INTR_VSYNC_BIT | INTR_UNDERFLOW_BIT,
	       ir + INTR_ONL0_EN);
	spin_unlock_irqrestore(&xdev->irq_lock, flags);

	return 0;
}

static void xring_drm_crtc_disable_vblank(struct drm_crtc *crtc)
{
	struct xring_drm_device *xdev = to_xring_drm(crtc->dev);
	void __iomem *ir = xdev->dpu + DPU_INTR_OFF;
	unsigned long flags;

	spin_lock_irqsave(&xdev->irq_lock, flags);
	xdev->vblank_enabled = false;
	writel(readl(ir + INTR_ONL0_EN) & ~INTR_VSYNC_BIT, ir + INTR_ONL0_EN);
	spin_unlock_irqrestore(&xdev->irq_lock, flags);
}

static const struct drm_crtc_helper_funcs xring_crtc_helper_funcs = {
	.mode_valid = xring_drm_crtc_mode_valid,
	.atomic_flush = xring_drm_crtc_atomic_flush,
	.atomic_enable = xring_drm_crtc_atomic_enable,
	.atomic_disable = xring_drm_crtc_atomic_disable,
};

static const struct drm_crtc_funcs xring_crtc_funcs = {
	.reset = drm_atomic_helper_crtc_reset,
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
	.enable_vblank = xring_drm_crtc_enable_vblank,
	.disable_vblank = xring_drm_crtc_disable_vblank,
};

static const struct drm_encoder_funcs xring_encoder_funcs = {
	.destroy = drm_encoder_cleanup,
};

static int xring_drm_connector_get_modes(struct drm_connector *connector)
{
	struct drm_device *dev = connector->dev;
	int i, count = 0;
	bool found_pref = false;

	for (i = 0; i < ARRAY_SIZE(xring_o81a_modes); i++) {
		if ((int)xring_o81a_modes[i].fps == default_fps)
			found_pref = true;
	}

	for (i = 0; i < ARRAY_SIZE(xring_o81a_modes); i++) {
		struct drm_display_mode *mode = drm_mode_create(dev);
		bool pref = found_pref ? ((int)xring_o81a_modes[i].fps == default_fps)
				       : (i == 0);

		if (!mode)
			continue;
		xring_fill_drm_mode(mode, &xring_o81a_modes[i], pref);
		drm_mode_probed_add(connector, mode);
		count++;
	}

	connector->display_info.width_mm = XR_PANEL_WIDTH_MM;
	connector->display_info.height_mm = XR_PANEL_HEIGHT_MM;

	return count;
}

static const struct drm_connector_helper_funcs xring_connector_helper_funcs = {
	.get_modes = xring_drm_connector_get_modes,
};

static const struct drm_connector_funcs xring_connector_funcs = {
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.reset = drm_atomic_helper_connector_reset,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static const struct drm_mode_config_funcs xring_mode_config_funcs = {
	.fb_create = drm_gem_fb_create,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

/* -------------------------------------------------------------------------
 * DebugFS: /sys/kernel/debug/xring_drm/{regs,fps}
 * ------------------------------------------------------------------------- */

static int xring_dbg_regs_show(struct seq_file *m, void *v)
{
	struct xring_drm_device *xdev = m->private;
	void __iomem *t0 = xdev->dpu + DPU_TMG0_OFF;
	void __iomem *t1 = xdev->dpu + DPU_TMG1_OFF;
	void __iomem *sc = xdev->dpu + DPU_SCENE_CTL0_OFF;
	void __iomem *ir = xdev->dpu + DPU_INTR_OFF;
	void __iomem *rch = xdev->dpu + xdev->rch_off;
	u32 r0 = readl(t0 + TMG_HSA0_HBP0), r1 = readl(t0 + TMG_HFP0_VSA0);
	u32 vbp = readl(t0 + TMG_VBP0) & 0x3fff;
	u32 vfp = readl(t0 + TMG_VFP0) & 0xfffff;

	seq_printf(m, "mode_idx=%d target_fps=%u measured_fps=%u.%03u Hz (zero-copy DMA CMA=%s)\n",
		   xdev->cur_mode_idx,
		   xring_o81a_modes[xdev->cur_mode_idx].fps,
		   xdev->measured_mhz_fps / 1000, xdev->measured_mhz_fps % 1000,
		   xdev->cma_pool_name ? xdev->cma_pool_name : "default");
	seq_printf(m, "vsync_count=%lld flip_count=%lld underflow_count=%lld vblank_en=%d\n",
		   atomic64_read(&xdev->vsync_count),
		   atomic64_read(&xdev->flip_count),
		   atomic64_read(&xdev->underflow_count),
		   xdev->vblank_enabled);
	seq_printf(m, "tmg0: en=%u hact=%u vact=%u hsa=%u hbp=%u hfp=%u vsa=%u vbp=%u vfp=%u uf_hw=0x%08x\n",
		   readl(t0 + TMG_EN) & 1,
		   readl(t0 + TMG_HACT) & 0x3fff,
		   readl(t0 + TMG_VACT) & 0x3fff,
		   r0 & 0x3fff, (r0 >> 16) & 0x3fff,
		   r1 & 0x3fff, (r1 >> 16) & 0x3fff,
		   vbp, vfp, readl(t0 + TMG_UNDERFLOW_FM_CNT));
	seq_printf(m, "tmg1: hsa_hbp=0x%08x hfp_vsa=0x%08x vbp=%u vfp=%u uf_hw=0x%08x\n",
		   readl(t1 + TMG_HSA0_HBP0), readl(t1 + TMG_HFP0_VSA0),
		   readl(t1 + TMG_VBP0) & 0x3fff, readl(t1 + TMG_VFP0) & 0xfffff,
		   readl(t1 + TMG_UNDERFLOW_FM_CNT));
	seq_printf(m, "scene_ctl0: rch_en=0x%08x updt=0x%08x cfg_rdy=0x%08x vid_mod=0x%08x\n",
		   readl(sc + SC_NML_RCH_EN), readl(sc + SC_NML_CMD_UPDT_EN),
		   readl(sc + SC_BOTH_CFG_RDY), readl(sc + SC_VIDEO_MOD));
	seq_printf(m, "intr_onl0: en=0x%08x ints=0x%08x raw=0x%08x\n",
		   readl(ir + INTR_ONL0_EN), readl(ir + INTR_ONL0_INTS), readl(ir + INTR_ONL0_RAW));
	seq_printf(m, "rch@0x%x: L=0x%03x%08x str=0x%x fmt=0x%x qos=0x%08x uefi_fb=0x%llx\n",
		   xdev->rch_off,
		   readl(rch + RCH_LEFT_ADDR0_HI) & 0xfff,
		   readl(rch + RCH_LEFT_ADDR0_LO),
		   readl(rch + RCH_LEFT_STRIDE0),
		   readl(rch + RCH_PIXEL_FORMAT),
		   readl(rch + RCH_ARQOS_OFFSET),
		   (u64)xdev->uefi_fb_phys);
	seq_printf(m, "dsi0: mode=0x%08x status=0x%08x  dsi1: mode=0x%08x status=0x%08x\n",
		   readl(xdev->dsi0 + DSI_MODE_STATUS), readl(xdev->dsi0 + DSI_CORE_STATUS),
		   readl(xdev->dsi1 + DSI_MODE_STATUS), readl(xdev->dsi1 + DSI_CORE_STATUS));
	seq_printf(m, "perf: high=%d dvs_mv=%umV ddr_vote=%uMbps ddr_cur=%uMbps m1_sw0=0x%08x obuf_dfc=0x%08x\n",
		   xdev->dpu_high_perf, xring_dvs_media_get_mv(xdev),
		   xdev->ddr_voted_mbps, xring_ddr_get_cur_mbps(xdev),
		   xdev->media1_crg ? readl(xdev->media1_crg + M1_CLKSW0) : 0,
		   readl(t0 + TMG_OBUF_DFC_L));
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(xring_dbg_regs);

static ssize_t xring_dbg_fps_read(struct file *file, char __user *ubuf,
				  size_t count, loff_t *ppos)
{
	struct xring_drm_device *xdev = file->private_data;
	char buf[64];
	int len;

	len = scnprintf(buf, sizeof(buf), "%u (measured %u.%03u Hz)\n",
			xring_o81a_modes[xdev->cur_mode_idx].fps,
			xdev->measured_mhz_fps / 1000,
			xdev->measured_mhz_fps % 1000);
	return simple_read_from_buffer(ubuf, count, ppos, buf, len);
}

static ssize_t xring_dbg_fps_write(struct file *file, const char __user *ubuf,
				   size_t count, loff_t *ppos)
{
	struct xring_drm_device *xdev = file->private_data;
	u32 fps;
	int i, ret;

	ret = kstrtou32_from_user(ubuf, count, 10, &fps);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(xring_o81a_modes); i++) {
		if (xring_o81a_modes[i].fps == fps) {
			ret = xring_drm_apply_mode_idx(xdev, i);
			return ret ? ret : count;
		}
	}
	return -EINVAL;
}

static const struct file_operations xring_dbg_fps_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = xring_dbg_fps_read,
	.write = xring_dbg_fps_write,
	.llseek = default_llseek,
};

/* -------------------------------------------------------------------------
 * DRM driver & platform probe
 * ------------------------------------------------------------------------- */

DEFINE_DRM_GEM_DMA_FOPS(xring_drm_fops);

static const struct drm_driver xring_drm_driver = {
	.driver_features	= DRIVER_ATOMIC | DRIVER_GEM | DRIVER_MODESET,
	.name			= DRIVER_NAME,
	.desc			= DRIVER_DESC,
	.major			= DRIVER_MAJOR,
	.minor			= DRIVER_MINOR,
	.fops			= &xring_drm_fops,
	DRM_GEM_DMA_DRIVER_OPS,
	DRM_FBDEV_DMA_DRIVER_OPS,
};

static int xring_find_uefi_fb(struct xring_drm_device *xdev,
			      resource_size_t *fb_base, size_t *fb_size,
			      u32 *stride)
{
	struct device_node *fb_np;
	struct resource res;
	u32 w = 0, h = 0, st = 0;
	u64 rch_addr;
	u32 rch_str;

	fb_np = of_find_compatible_node(NULL, NULL, "simple-framebuffer");
	if (fb_np) {
		if (of_address_to_resource(fb_np, 0, &res) == 0 &&
		    of_property_read_u32(fb_np, "width", &w) == 0 &&
		    of_property_read_u32(fb_np, "height", &h) == 0 &&
		    of_property_read_u32(fb_np, "stride", &st) == 0 &&
		    w == XR_PANEL_WIDTH && h == XR_PANEL_HEIGHT) {
			*fb_base = res.start;
			*fb_size = resource_size(&res);
			*stride = st;
			of_node_put(fb_np);
			return 0;
		}
		of_node_put(fb_np);
	}

	rch_addr = readl(xdev->dpu + xdev->rch_off + RCH_LEFT_ADDR0_LO) |
		   ((u64)(readl(xdev->dpu + xdev->rch_off + RCH_LEFT_ADDR0_HI) & 0xfff) << 32);
	rch_str = readl(xdev->dpu + xdev->rch_off + RCH_LEFT_STRIDE0);
	if (!rch_addr || !rch_str)
		return -ENODEV;

	*fb_base = (resource_size_t)rch_addr;
	*stride = rch_str;
	*fb_size = ALIGN((size_t)rch_str * XR_PANEL_HEIGHT, PAGE_SIZE);
	return 0;
}

static void xring_bind_cma_pool(struct xring_drm_device *xdev, struct device *dev)
{
	struct device_node *cma_np;
	struct reserved_mem *rmem;

	if (!use_cpa_pool) {
		xdev->cma_pool_name = "linux,cma";
		return;
	}

	cma_np = of_find_node_by_path("/reserved-memory/xring_heap_cpa");
	if (!cma_np) {
		xdev->cma_pool_name = "linux,cma";
		return;
	}

	rmem = of_reserved_mem_lookup(cma_np);
	if (rmem && rmem->ops && rmem->ops->device_init &&
	    rmem->ops->device_init(rmem, dev) == 0) {
		xdev->cma_pool_name = rmem->name;
		dev_info(dev, "bound %llu MiB CMA pool %s (0x%pa) for zero-copy scanout\n",
			 (u64)rmem->size >> 20, rmem->name, &rmem->base);
	} else {
		xdev->cma_pool_name = "linux,cma";
	}
	of_node_put(cma_np);
}

static int xring_drm_probe(struct platform_device *pdev)
{
	struct xring_drm_device *xdev;
	struct drm_device *dev;
	resource_size_t fb_base = 0;
	size_t fb_size = 0;
	u32 stride = 0, rch_en;
	int i, ret;

	xdev = devm_drm_dev_alloc(&pdev->dev, &xring_drm_driver,
				  struct xring_drm_device, drm);
	if (IS_ERR(xdev))
		return PTR_ERR(xdev);

	platform_set_drvdata(pdev, xdev);
	dev = &xdev->drm;

	mutex_init(&xdev->mode_lock);
	spin_lock_init(&xdev->irq_lock);
	init_completion(&xdev->vsync_comp);
	INIT_DELAYED_WORK(&xdev->ddr_vote_work, xring_ddr_vote_work_fn);

	/* RCH[9] has 44-bit physical addressing (32-bit LO + 12-bit HI) */
	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(40));
	if (ret) {
		dev_err(&pdev->dev, "failed to set 40-bit DMA mask (%d)\n", ret);
		return ret;
	}

	xring_bind_cma_pool(xdev, &pdev->dev);

	xdev->dpu = devm_ioremap(&pdev->dev, XR_DPU_BASE, XR_DPU_SIZE);
	xdev->dsi0 = devm_ioremap(&pdev->dev, XR_DSI_CTRL0_BASE, XR_DSI_CTRL_SIZE);
	xdev->dsi1 = devm_ioremap(&pdev->dev, XR_DSI_CTRL1_BASE, XR_DSI_CTRL_SIZE);
	xdev->media1_crg = devm_ioremap(&pdev->dev, XR_MEDIA1_CRG_BASE, XR_CRG_SIZE);
	xdev->dvs_media = devm_ioremap(&pdev->dev, XR_DVS_MEDIA_BASE, XR_CRG_SIZE);
	xdev->lpis_ddr_freq = devm_ioremap(&pdev->dev, XR_LPIS_DDR_FREQ_ADDR, 4);
	if (!xdev->dpu || !xdev->dsi0 || !xdev->dsi1)
		return -ENOMEM;

	/* Verify UEFI continuous display pipeline is active before taking over */
	if (!(readl(xdev->dpu + DPU_TMG0_OFF + TMG_EN) & 1) ||
	    (readl(xdev->dpu + DPU_TMG0_OFF + TMG_HACT) & 0x3fff) != XR_PANEL_HALF_W ||
	    (readl(xdev->dpu + DPU_TMG0_OFF + TMG_VACT) & 0x3fff) != XR_PANEL_HEIGHT) {
		dev_err(&pdev->dev, "UEFI Dual-DSI TMG0 not active for 3200x2136 panel\n");
		return -ENODEV;
	}

	/* Detect active UEFI RCH channel (expected RCH[9] -> bit 9) */
	rch_en = readl(xdev->dpu + DPU_SCENE_CTL0_OFF + SC_NML_RCH_EN) & 0x3ffU;
	xdev->rch_off = DPU_RCH9_OFF;
	for (i = 0; i < 10; i++) {
		if (rch_en & BIT(i)) {
			xdev->rch_off = 0x10000 + i * 0x500;
			if (i == 9)
				xdev->rch_off = DPU_RCH9_OFF;
			break;
		}
	}

	ret = xring_find_uefi_fb(xdev, &fb_base, &fb_size, &stride);
	if (ret) {
		dev_err(&pdev->dev, "failed to locate UEFI framebuffer (%d)\n", ret);
		return ret;
	}

	xdev->uefi_fb_phys = fb_base;
	xdev->uefi_fb_size = fb_size;
	xdev->uefi_fb_stride = stride;
	xdev->cur_scanout_addr = fb_base;
	xdev->cur_scanout_stride = stride;

	/* Evict simpledrm / simplefb before registering our native KMS device */
	ret = aperture_remove_conflicting_devices(fb_base, fb_size, DRIVER_NAME);
	if (ret)
		return ret;

	/* Program stock RT ARQoS on RCH[9] immediately */
	writel(XR_RCH_RT_ARQOS, xdev->dpu + xdev->rch_off + RCH_ARQOS_OFFSET);

	xdev->cur_mode_idx = xring_detect_boot_mode_idx(xdev);

	/* Try binding LPDDR5X vote_mng early; retry asynchronously if not yet probed */
	xring_ddr_vote_ensure(xdev);
	if (xdev->ddr_vote)
		xring_ddr_vote_set_mbps(xdev, xring_o81a_modes[xdev->cur_mode_idx].ddr_mbps);
	else
		schedule_delayed_work(&xdev->ddr_vote_work, msecs_to_jiffies(1500));

	/* Mask & clear online0 IRQ before requesting */
	writel(0, xdev->dpu + DPU_INTR_OFF + INTR_ONL0_EN);
	writel(0xFFFFFFFFU, xdev->dpu + DPU_INTR_OFF + INTR_ONL0_INTS);

	xdev->irq = platform_get_irq_byname(pdev, "online0_irq");
	if (xdev->irq < 0)
		return xdev->irq;

	ret = devm_request_irq(&pdev->dev, xdev->irq, xring_drm_irq_handler,
			       0, DRIVER_NAME, xdev);
	if (ret) {
		dev_err(&pdev->dev, "failed to request online0_irq %d (%d)\n",
			xdev->irq, ret);
		return ret;
	}

	/* Modesetting pipeline */
	ret = drmm_mode_config_init(dev);
	if (ret)
		return ret;

	dev->mode_config.min_width = XR_PANEL_WIDTH;
	dev->mode_config.max_width = XR_PANEL_WIDTH;
	dev->mode_config.min_height = XR_PANEL_HEIGHT;
	dev->mode_config.max_height = XR_PANEL_HEIGHT;
	dev->mode_config.preferred_depth = 32;
	dev->mode_config.funcs = &xring_mode_config_funcs;

	ret = drm_universal_plane_init(dev, &xdev->primary_plane, 0,
				       &xring_primary_plane_funcs,
				       xring_primary_plane_formats,
				       ARRAY_SIZE(xring_primary_plane_formats),
				       xring_primary_plane_modifiers,
				       DRM_PLANE_TYPE_PRIMARY, NULL);
	if (ret)
		return ret;
	drm_plane_helper_add(&xdev->primary_plane, &xring_primary_plane_helper_funcs);

	ret = drm_crtc_init_with_planes(dev, &xdev->crtc, &xdev->primary_plane,
					NULL, &xring_crtc_funcs, NULL);
	if (ret)
		return ret;
	drm_crtc_helper_add(&xdev->crtc, &xring_crtc_helper_funcs);

	ret = drm_encoder_init(dev, &xdev->encoder, &xring_encoder_funcs,
			       DRM_MODE_ENCODER_DSI, NULL);
	if (ret)
		return ret;
	xdev->encoder.possible_crtcs = drm_crtc_mask(&xdev->crtc);

	ret = drm_connector_init(dev, &xdev->connector, &xring_connector_funcs,
				 DRM_MODE_CONNECTOR_DSI);
	if (ret)
		return ret;
	drm_connector_helper_add(&xdev->connector, &xring_connector_helper_funcs);

	ret = drm_connector_attach_encoder(&xdev->connector, &xdev->encoder);
	if (ret)
		return ret;

	ret = drm_vblank_init(dev, 1);
	if (ret)
		return ret;

	drm_mode_config_reset(dev);

	ret = drm_dev_register(dev, 0);
	if (ret)
		return ret;

	drm_client_setup_with_fourcc(dev, DRM_FORMAT_XRGB8888);

	xdev->dbg_dir = debugfs_create_dir("xring_drm", NULL);
	if (!IS_ERR_OR_NULL(xdev->dbg_dir)) {
		debugfs_create_file("regs", 0444, xdev->dbg_dir, xdev, &xring_dbg_regs_fops);
		debugfs_create_file("fps", 0644, xdev->dbg_dir, xdev, &xring_dbg_fps_fops);
	}

	drm_info(dev,
		 "XRING O1 Zero-Copy Dual-DSI KMS ready (uefi_fb=0x%llx, cma=%s, cur=%uHz, pref=%dHz, ddr=%uMbps, irq=%d)\n",
		 (u64)fb_base, xdev->cma_pool_name,
		 xring_o81a_modes[xdev->cur_mode_idx].fps, default_fps,
		 xring_ddr_get_cur_mbps(xdev), xdev->irq);

	return 0;
}

static void xring_drm_remove(struct platform_device *pdev)
{
	struct xring_drm_device *xdev = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&xdev->ddr_vote_work);
	debugfs_remove_recursive(xdev->dbg_dir);
	drm_dev_unplug(&xdev->drm);
	if (xdev->ddr_vote && xdev->ddr_vote_pdev) {
		vote_mng_put(&xdev->ddr_vote_pdev->dev, xdev->ddr_vote);
		platform_device_put(xdev->ddr_vote_pdev);
		xdev->ddr_vote = NULL;
		xdev->ddr_vote_pdev = NULL;
	}
}

static const struct of_device_id xring_drm_of_match[] = {
	{ .compatible = "xring,dpu-kms" },
	{ }
};
MODULE_DEVICE_TABLE(of, xring_drm_of_match);

static struct platform_driver xring_drm_platform_driver = {
	.driver = {
		.name = DRIVER_NAME,
		.of_match_table = xring_drm_of_match,
	},
	.probe = xring_drm_probe,
	.remove = xring_drm_remove,
};

module_platform_driver(xring_drm_platform_driver);

MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_LICENSE("GPL");
