// SPDX-License-Identifier: GPL-2.0-only
/*
 * Xiaomi XRING O1 GPU power domain & regulator helper (vdd_gpu + gpu_subsys)
 * and Krake (Mali-G925-Immortalis) SRAM memory repair helper for drm/panthor.
 */

#include <linux/arm-smccc.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/hwspinlock.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/machine.h>
#include <linux/regulator/of_regulator.h>
#include <soc/xring/vote_mng.h>
#include <soc/xring/xr_gpu_pwr.h>

#define XR_VDD_GPU_ID			0U
#define XR_GPU_SUBSYS_ID		1U
#define XR_MEDIA_POWER_OFF		0U
#define XR_MEDIA_POWER_ON		1U

#define XR_GPC_ENABLE			0x00010001U
#define XR_GPC_DISABLE			0x00010000U
#define XR_GPC_TIMEOUT_US		500U
#define XR_GPC_POWER_ON_DONE		BIT(2)
#define XR_GPC_POWER_OFF_DONE		BIT(3)
#define XR_HWSPINLOCK_TIMEOUT_MS	500U

/* Register offsets */
#define XR_LPCTRL_GPU_GPC_REQ		0x0000
#define XR_LPCTRL_GPU_GPC_INTR		0x000c
#define XR_PERI_CRG_AUTOFSCTRL27	0x0614
#define XR_GPU_XCTRL_ADB_QCH_CFG	0x0040
#define XR_GPU_XCTRL_QCH_STATE_2	0x0048
#define XR_GPU_XCTRL_SND_SYS_CTRL	0x008c

#define XR_GPU_AUTOFS_EN		BIT(0)
#define XR_GPU_AUTOFS_MASK		BIT(16)
#define XR_ADB_PWR_SLV_CLKS		(BIT(18) | BIT(19) | BIT(20) | BIT(21))
#define XR_ADB_PWR_SLV_STATE_ON		0x249U
#define XR_ADB_PWR_SLV_STATE_OFF	0xFFFU
#define XR_GPU_SND_SYS_CTRL_16		BIT(16)

/* Mali CSF shader power control registers */
#define MALI_SHADER_READY_LO		0x140
#define MALI_SHADER_READY_HI		0x144
#define MALI_SHADER_PWRON_LO		0x180
#define MALI_SHADER_PWRON_HI		0x184
#define MALI_SHADER_PWROFF_LO		0x1C0
#define MALI_SHADER_PWROFF_HI		0x1C4
#define MALI_SHADER_PWRTRANS_LO		0x200
#define MALI_SHADER_PWRTRANS_HI		0x204

/* BL31 SMC: make_fid(BL31_GPU_PROFILE_GROUP=0x23, 0x00) */
#define FID_BL31_GPU_POWER_GET		0xC3002300UL

struct xr_vdd_gpu_dev {
	struct device *dev;
	struct vote_mng *vote;
	struct mutex lock;
	bool enabled;
};

struct xr_gpu_subsys_dev {
	struct device *dev;
	struct regulator_dev *rdev;
	struct regulator_desc desc;
	struct hwspinlock *hwlock;
	void __iomem *gpu_lpctrl;
	void __iomem *peri_crg;
	void __iomem *gpu_ctrl;
	u32 off_on_delay_us;
	u64 last_off_ns;
	bool enabled;
};

static struct xr_vdd_gpu_dev *g_vdd_gpu;
static struct xr_gpu_subsys_dev *g_gpu_subsys;

static int xr_vdd_gpu_set_power(struct xr_vdd_gpu_dev *vdd, bool on)
{
	u32 msg[4] = { XR_VDD_GPU_ID, on ? XR_MEDIA_POWER_ON : XR_MEDIA_POWER_OFF,
		       0xff, 0xff };
	int ret;

	mutex_lock(&vdd->lock);
	if (vdd->enabled == on) {
		mutex_unlock(&vdd->lock);
		return 0;
	}

	ret = vote_mng_msg_send(vdd->vote, msg, ARRAY_SIZE(msg),
				on ? VOTE_MNG_MSG_SYNC : VOTE_MNG_MSG_ASYNC);
	if (ret || (on && msg[2])) {
		dev_err(vdd->dev, "vdd_gpu power %s failed (ret=%d, status=0x%x)\n",
			on ? "on" : "off", ret, msg[2]);
		mutex_unlock(&vdd->lock);
		return ret ? ret : -EAGAIN;
	}

	vdd->enabled = on;
	dev_info(vdd->dev, "vdd_gpu power %s OK\n", on ? "ON" : "OFF");
	mutex_unlock(&vdd->lock);
	return 0;
}

static int xr_vdd_gpu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct xr_vdd_gpu_dev *vdd;
	const char *rname = NULL;

	if (of_property_read_string(dev->of_node, "regulator-name", &rname) ||
	    strcmp(rname, "vdd_gpu") != 0)
		return -ENODEV;

	vdd = devm_kzalloc(dev, sizeof(*vdd), GFP_KERNEL);
	if (!vdd)
		return -ENOMEM;

	vdd->dev = dev;
	mutex_init(&vdd->lock);

	vdd->vote = vote_mng_get(dev, "m3_mng_gpu_subsys");
	if (IS_ERR(vdd->vote))
		return dev_err_probe(dev, PTR_ERR(vdd->vote),
				     "failed to get vdd_gpu vote_mng\n");

	platform_set_drvdata(pdev, vdd);
	g_vdd_gpu = vdd;
	dev_info(dev, "ready: XRING vdd_gpu xctrl_cpu supply (managed by gpu_subsys)\n");
	return 0;
}

static const struct of_device_id xr_vdd_gpu_of_match[] = {
	{ .compatible = "xring,regulator_xctrl_cpu" },
	{ }
};

static struct platform_driver xr_vdd_gpu_driver = {
	.probe = xr_vdd_gpu_probe,
	.driver = {
		.name = "xring-vdd-gpu",
		.of_match_table = xr_vdd_gpu_of_match,
	},
};

/* ---------------- gpu_subsys (GPC + Q-Channel) ---------------- */

static void xr_gpu_log_bl31_state(struct device *dev, const char *tag)
{
	struct arm_smccc_res res = {};

	arm_smccc_smc(FID_BL31_GPU_POWER_GET, 0, 0, 0, 0, 0, 0, 0, &res);
	dev_info(dev, "%s: BL31 gpu_power_get err=%ld exist=%lu subchip=%lu subsys=%lu\n",
		 tag, (long)res.a0, res.a1, res.a2, res.a3);
}

static int xr_gpu_subsys_reg_enable(struct regulator_dev *rdev)
{
	struct xr_gpu_subsys_dev *sub = rdev_get_drvdata(rdev);
	unsigned long flags;
	u32 val, timeout;
	int ret;

	if (!g_vdd_gpu)
		return -EPROBE_DEFER;

	ret = xr_vdd_gpu_set_power(g_vdd_gpu, true);
	if (ret)
		return ret;

	if (sub->last_off_ns && sub->off_on_delay_us) {
		u64 elapsed_us = (ktime_get_boottime_ns() - sub->last_off_ns) / 1000ULL;

		if (elapsed_us < sub->off_on_delay_us)
			udelay(sub->off_on_delay_us - elapsed_us);
	}

	ret = hwspin_lock_timeout_irqsave(sub->hwlock, XR_HWSPINLOCK_TIMEOUT_MS, &flags);
	if (ret) {
		dev_err(sub->dev, "gpu_subsys hwspinlock timeout (%d)\n", ret);
		return -EBUSY;
	}

	val = readl(sub->gpu_lpctrl + XR_LPCTRL_GPU_GPC_INTR);
	if (val & XR_GPC_POWER_ON_DONE)
		goto out_unlock;

	writel(XR_GPU_AUTOFS_EN | XR_GPU_AUTOFS_MASK,
	       sub->peri_crg + XR_PERI_CRG_AUTOFSCTRL27);

	writel(XR_GPC_ENABLE, sub->gpu_lpctrl + XR_LPCTRL_GPU_GPC_REQ);
	timeout = XR_GPC_TIMEOUT_US;
	while (timeout--) {
		val = readl(sub->gpu_lpctrl + XR_LPCTRL_GPU_GPC_INTR);
		if ((val & XR_GPC_POWER_ON_DONE) == XR_GPC_POWER_ON_DONE)
			break;
		udelay(1);
	}
	if (!(val & XR_GPC_POWER_ON_DONE)) {
		dev_err(sub->dev, "gpu_subsys GPC enable timeout (intr=0x%x)\n", val);
		ret = -EAGAIN;
		goto out_err;
	}

	val = readl(sub->gpu_ctrl + XR_GPU_XCTRL_ADB_QCH_CFG);
	writel(val | XR_ADB_PWR_SLV_CLKS, sub->gpu_ctrl + XR_GPU_XCTRL_ADB_QCH_CFG);

	timeout = XR_GPC_TIMEOUT_US;
	while (timeout--) {
		val = readl(sub->gpu_ctrl + XR_GPU_XCTRL_QCH_STATE_2);
		if ((val & XR_ADB_PWR_SLV_STATE_ON) == XR_ADB_PWR_SLV_STATE_ON)
			break;
		udelay(1);
	}
	if ((val & XR_ADB_PWR_SLV_STATE_ON) != XR_ADB_PWR_SLV_STATE_ON) {
		dev_err(sub->dev, "gpu_subsys Q-channel ON timeout (state2=0x%x)\n", val);
		ret = -EAGAIN;
		goto out_err;
	}

	writel(XR_GPU_AUTOFS_MASK, sub->peri_crg + XR_PERI_CRG_AUTOFSCTRL27);

	val = readl(sub->gpu_ctrl + XR_GPU_XCTRL_SND_SYS_CTRL);
	writel(val | XR_GPU_SND_SYS_CTRL_16, sub->gpu_ctrl + XR_GPU_XCTRL_SND_SYS_CTRL);

out_unlock:
	hwspin_unlock_irqrestore(sub->hwlock, &flags);
	sub->enabled = true;
	xr_gpu_log_bl31_state(sub->dev, "gpu_subsys ON");
	return 0;

out_err:
	writel(XR_GPU_AUTOFS_MASK, sub->peri_crg + XR_PERI_CRG_AUTOFSCTRL27);
	hwspin_unlock_irqrestore(sub->hwlock, &flags);
	xr_gpu_log_bl31_state(sub->dev, "gpu_subsys ON_FAIL");
	return ret;
}

static int xr_gpu_subsys_reg_disable(struct regulator_dev *rdev)
{
	struct xr_gpu_subsys_dev *sub = rdev_get_drvdata(rdev);
	unsigned long flags;
	u32 val, timeout;
	int ret;

	ret = hwspin_lock_timeout_irqsave(sub->hwlock, XR_HWSPINLOCK_TIMEOUT_MS, &flags);
	if (ret)
		return -EBUSY;

	val = readl(sub->gpu_lpctrl + XR_LPCTRL_GPU_GPC_INTR);
	if (val & XR_GPC_POWER_OFF_DONE)
		goto out_unlock;

	writel(XR_GPU_AUTOFS_EN | XR_GPU_AUTOFS_MASK,
	       sub->peri_crg + XR_PERI_CRG_AUTOFSCTRL27);

	val = readl(sub->gpu_ctrl + XR_GPU_XCTRL_ADB_QCH_CFG);
	writel(val & ~XR_ADB_PWR_SLV_CLKS, sub->gpu_ctrl + XR_GPU_XCTRL_ADB_QCH_CFG);

	timeout = XR_GPC_TIMEOUT_US;
	while (timeout--) {
		val = readl(sub->gpu_ctrl + XR_GPU_XCTRL_QCH_STATE_2);
		if (!(val & XR_ADB_PWR_SLV_STATE_OFF))
			break;
		udelay(1);
	}

	writel(XR_GPC_DISABLE, sub->gpu_lpctrl + XR_LPCTRL_GPU_GPC_REQ);
	timeout = XR_GPC_TIMEOUT_US;
	while (timeout--) {
		val = readl(sub->gpu_lpctrl + XR_LPCTRL_GPU_GPC_INTR);
		if ((val & XR_GPC_POWER_OFF_DONE) == XR_GPC_POWER_OFF_DONE)
			break;
		udelay(1);
	}

	writel(XR_GPU_AUTOFS_MASK, sub->peri_crg + XR_PERI_CRG_AUTOFSCTRL27);
	sub->last_off_ns = ktime_get_boottime_ns();

out_unlock:
	hwspin_unlock_irqrestore(sub->hwlock, &flags);
	sub->enabled = false;
	if (g_vdd_gpu)
		xr_vdd_gpu_set_power(g_vdd_gpu, false);
	return 0;
}

static int xr_gpu_subsys_reg_is_enabled(struct regulator_dev *rdev)
{
	struct xr_gpu_subsys_dev *sub = rdev_get_drvdata(rdev);

	return sub->enabled ? 1 : 0;
}

static const struct regulator_ops xr_gpu_subsys_ops = {
	.enable = xr_gpu_subsys_reg_enable,
	.disable = xr_gpu_subsys_reg_disable,
	.is_enabled = xr_gpu_subsys_reg_is_enabled,
};

static void __iomem *xr_map_parent_reg(struct device *dev,
				       struct device_node *parent,
				       const char *name)
{
	struct resource res;
	int idx, ret;

	idx = of_property_match_string(parent, "reg-names", name);
	if (idx < 0) {
		dev_err(dev, "parent missing reg-name %s\n", name);
		return ERR_PTR(-ENOENT);
	}

	ret = of_address_to_resource(parent, idx, &res);
	if (ret)
		return ERR_PTR(ret);

	return devm_ioremap(dev, res.start, resource_size(&res));
}

static int xr_gpu_subsys_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *parent = dev->of_node ? dev->of_node->parent : NULL;
	struct regulator_config cfg = {};
	struct xr_gpu_subsys_dev *sub;
	const char *rname = NULL;
	u32 hwlock_id = 10;

	if (of_property_read_string(dev->of_node, "regulator-name", &rname) ||
	    strcmp(rname, "gpu_subsys") != 0)
		return -ENODEV;

	if (!g_vdd_gpu)
		return -EPROBE_DEFER;

	if (!parent)
		return -ENODEV;

	sub = devm_kzalloc(dev, sizeof(*sub), GFP_KERNEL);
	if (!sub)
		return -ENOMEM;

	sub->dev = dev;

	sub->gpu_lpctrl = xr_map_parent_reg(dev, parent, "acpu-gpu-lpctrl");
	if (IS_ERR_OR_NULL(sub->gpu_lpctrl))
		return -ENOMEM;

	sub->peri_crg = xr_map_parent_reg(dev, parent, "acpu-peri-crg");
	if (IS_ERR_OR_NULL(sub->peri_crg))
		return -ENOMEM;

	sub->gpu_ctrl = xr_map_parent_reg(dev, parent, "acpu-gpu-ctrl");
	if (IS_ERR_OR_NULL(sub->gpu_ctrl))
		return -ENOMEM;

	of_property_read_u32(dev->of_node, "xring,hwlock_id", &hwlock_id);
	sub->hwlock = hwspin_lock_request_specific(hwlock_id);
	if (!sub->hwlock)
		return -EPROBE_DEFER;

	if (of_property_read_u32(dev->of_node, "off-on-delay", &sub->off_on_delay_us))
		sub->off_on_delay_us = 150;

	sub->desc.name = "gpu_subsys";
	sub->desc.id = XR_GPU_SUBSYS_ID;
	sub->desc.type = REGULATOR_VOLTAGE;
	sub->desc.ops = &xr_gpu_subsys_ops;
	sub->desc.owner = THIS_MODULE;

	cfg.dev = dev;
	cfg.of_node = dev->of_node;
	cfg.driver_data = sub;
	cfg.init_data = of_get_regulator_init_data(dev, dev->of_node, &sub->desc);

	sub->rdev = devm_regulator_register(dev, &sub->desc, &cfg);
	if (IS_ERR(sub->rdev)) {
		hwspin_lock_free(sub->hwlock);
		return dev_err_probe(dev, PTR_ERR(sub->rdev),
				     "failed to register gpu_subsys regulator\n");
	}

	platform_set_drvdata(pdev, sub);
	g_gpu_subsys = sub;
	dev_info(dev, "registered XRING gpu_subsys regulator (hwlock=%u delay=%uus)\n",
		 hwlock_id, sub->off_on_delay_us);
	return 0;
}

static const struct of_device_id xr_gpu_subsys_of_match[] = {
	{ .compatible = "xring,regulator_gpc" },
	{ }
};

static struct platform_driver xr_gpu_subsys_driver = {
	.probe = xr_gpu_subsys_probe,
	.driver = {
		.name = "xring-gpu-subsys",
		.of_match_table = xr_gpu_subsys_of_match,
	},
};

/* Krake (Immortalis-G925) SRAM memory repair mode sequence from mali_kbase_xr_pm.c */
static u64 xr_mali_read64(void __iomem *base, u32 off)
{
	return (u64)readl(base + off) | ((u64)readl(base + off + 4) << 32);
}

static void xr_mali_write64(void __iomem *base, u32 off, u64 val)
{
	writel((u32)val, base + off);
	writel((u32)(val >> 32), base + off + 4);
}

int xr_gpu_config_memory_repair(void __iomem *gpu_iomem, u64 shader_present)
{
	u64 ready = 0, trans = 0;
	u32 repair_mask, val;
	int i, shader_num;

	if (!g_gpu_subsys || !g_gpu_subsys->gpu_ctrl || !gpu_iomem || !shader_present)
		return 0;

	shader_num = hweight64(shader_present);
	repair_mask = (shader_num >= 32) ? 0xFFFFFFFFU : ((1U << shader_num) - 1U);

	/* Power on all shader cores */
	xr_mali_write64(gpu_iomem, MALI_SHADER_PWRON_LO, shader_present);
	for (i = 0; i < 100000; i++) {
		ready = xr_mali_read64(gpu_iomem, MALI_SHADER_READY_LO);
		if ((ready & shader_present) == shader_present)
			break;
		udelay(1);
	}
	if ((ready & shader_present) != shader_present) {
		dev_err(g_gpu_subsys->dev,
			"memory repair: shader power-on timeout (ready=0x%llx want=0x%llx)\n",
			ready, shader_present);
		return -ETIMEDOUT;
	}

	/* Set memory repair bitmask in GPU_XCTRL_GPU_SND_SYS_CTRL (0x8c) */
	val = readl(g_gpu_subsys->gpu_ctrl + XR_GPU_XCTRL_SND_SYS_CTRL);
	val |= repair_mask;
	writel(val, g_gpu_subsys->gpu_ctrl + XR_GPU_XCTRL_SND_SYS_CTRL);

	/* Power off all shader cores */
	xr_mali_write64(gpu_iomem, MALI_SHADER_PWROFF_LO, shader_present);
	for (i = 0; i < 100000; i++) {
		ready = xr_mali_read64(gpu_iomem, MALI_SHADER_READY_LO);
		if ((ready & shader_present) == 0)
			break;
		udelay(1);
	}
	for (i = 0; i < 100000; i++) {
		trans = xr_mali_read64(gpu_iomem, MALI_SHADER_PWRTRANS_LO);
		if ((trans & shader_present) == 0)
			break;
		udelay(1);
	}

	val = readl(g_gpu_subsys->gpu_ctrl + XR_GPU_XCTRL_SND_SYS_CTRL);
	dev_info(g_gpu_subsys->dev,
		 "Krake SRAM memory repair configured (%d cores, gpu_ctrl+0x8c=0x%08x)\n",
		 shader_num, val);
	return 0;
}
EXPORT_SYMBOL_GPL(xr_gpu_config_memory_repair);

/* -------------------------------------------------------------------------
 * XRING O1 GPU DVFS voter (/gpufreq -> m2_arbiter_xctrlcpu ch6, mode2 ch0)
 * ------------------------------------------------------------------------- */
#define XR_GPUFREQ_VOTEMNG_CH		0U
#define XR_GPUFREQ_MHZ			1000000UL

static DEFINE_MUTEX(xr_gpufreq_lock);
static struct vote_mng *g_gpufreq_vote;
static unsigned long g_gpufreq_cur_hz;

bool xr_gpu_dvfs_ready(void)
{
	return READ_ONCE(g_gpufreq_vote) != NULL;
}
EXPORT_SYMBOL_GPL(xr_gpu_dvfs_ready);

int xr_gpu_dvfs_set_rate(unsigned long freq_hz)
{
	u32 freq_mhz;
	int ret;

	mutex_lock(&xr_gpufreq_lock);
	if (!g_gpufreq_vote) {
		mutex_unlock(&xr_gpufreq_lock);
		return -ENODEV;
	}

	freq_mhz = (u32)(freq_hz / XR_GPUFREQ_MHZ);
	if (!freq_mhz)
		freq_mhz = 208;

	ret = vote_mng_vote_dmd(g_gpufreq_vote, XR_GPUFREQ_VOTEMNG_CH, freq_mhz);
	if (!ret)
		g_gpufreq_cur_hz = freq_hz;
	mutex_unlock(&xr_gpufreq_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(xr_gpu_dvfs_set_rate);

unsigned long xr_gpu_dvfs_get_rate(void)
{
	u32 freq_mhz = 0;
	unsigned long hz;
	int ret;

	mutex_lock(&xr_gpufreq_lock);
	if (!g_gpufreq_vote) {
		mutex_unlock(&xr_gpufreq_lock);
		return 0;
	}

	ret = vote_mng_mode2_get_dmd(g_gpufreq_vote, XR_GPUFREQ_VOTEMNG_CH, &freq_mhz);
	if (!ret && freq_mhz) {
		/* Match exact OPP Hz if our cached OPP matches this MHz bin */
		if (g_gpufreq_cur_hz && (g_gpufreq_cur_hz / XR_GPUFREQ_MHZ) == freq_mhz)
			hz = g_gpufreq_cur_hz;
		else
			hz = (unsigned long)freq_mhz * XR_GPUFREQ_MHZ;
	} else {
		hz = g_gpufreq_cur_hz;
	}
	mutex_unlock(&xr_gpufreq_lock);
	return hz;
}
EXPORT_SYMBOL_GPL(xr_gpu_dvfs_get_rate);

static int xr_gpufreq_vote_probe(struct platform_device *pdev)
{
	struct vote_mng *vote;
	u32 freq_mhz = 0;
	int ret;

	vote = vote_mng_get(&pdev->dev, "gpufreq_vote");
	if (IS_ERR_OR_NULL(vote))
		return dev_err_probe(&pdev->dev,
				     IS_ERR(vote) ? PTR_ERR(vote) : -EPROBE_DEFER,
				     "failed to get gpufreq_vote\n");

	ret = vote_mng_mode2_get_dmd(vote, XR_GPUFREQ_VOTEMNG_CH, &freq_mhz);
	mutex_lock(&xr_gpufreq_lock);
	g_gpufreq_vote = vote;
	if (!ret && freq_mhz)
		g_gpufreq_cur_hz = (unsigned long)freq_mhz * XR_GPUFREQ_MHZ;
	mutex_unlock(&xr_gpufreq_lock);

	dev_info(&pdev->dev, "XRING O1 GPU DVFS voter ready (boot=%u MHz, ret=%d)\n",
		 freq_mhz, ret);
	return 0;
}

static const struct of_device_id xr_gpufreq_vote_of_match[] = {
	{ .compatible = "xring,gpufreq" },
	{ }
};

static struct platform_driver xr_gpufreq_vote_driver = {
	.probe = xr_gpufreq_vote_probe,
	.driver = {
		.name = "xring-gpufreq-vote",
		.of_match_table = xr_gpufreq_vote_of_match,
	},
};

static int __init xr_gpu_pwr_init(void)
{
	int ret;

	ret = platform_driver_register(&xr_vdd_gpu_driver);
	if (ret)
		return ret;
	ret = platform_driver_register(&xr_gpu_subsys_driver);
	if (ret)
		return ret;
	return platform_driver_register(&xr_gpufreq_vote_driver);
}
subsys_initcall_sync(xr_gpu_pwr_init);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Xiaomi XRING O1 GPU power domain & memory repair helper");
