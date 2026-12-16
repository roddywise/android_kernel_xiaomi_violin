// SPDX-License-Identifier: GPL-2.0-only
/*
 * Xiaomi XRING O1 core clock controller (HSS1 UFS/USB & peripheral clocks)
 */

#define pr_fmt(fmt) "xring-clk-o1: " fmt

#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <dt-bindings/xring/xr-o1-clock.h>
#include <soc/xring/xsp_ffa.h>
#include "../../ufs/host/xring-regs/hss1_crg.h"
#include "../../ufs/host/xring-regs/peri_crg.h"
#include <dt-bindings/xring/platform-specific/hss2_crg.h>
#include <soc/xring/xr_spmi.h>

#define XR_HSS1_CRG_PHYS	0xe1a83000ULL
#define XR_HSS1_CRG_SIZE	0x1000
#define XR_PERI_CRG_PHYS	0xec001000ULL
#define XR_PERI_CRG_SIZE	0x1000
#define XR_HSS2_CRG_PHYS	0xcf401000ULL
#define XR_HSS2_CRG_SIZE	0x1000

#define FFA_MSG_CLK_PLL		0xc3002802U
#define FFA_PLL_DISABLE		0U
#define FFA_PLL_ENABLE		1U
#define SAFE_PLL_PCIE_PLL	0U
#define VCO_RATE_2D4G		1U
#define VCO_RATE_4D8G		2U
#define TOP_REG_CRG_CONFIG3_2	0x1001U

static DEFINE_SPINLOCK(xr_peri_clk_lock);

#define XR_W1S_SET_OFF		0x0
#define XR_W1S_CLR_OFF		0x4
#define XR_W1S_STAT_OFF		0x8

struct xr_w1s_gate {
	struct clk_hw hw;
	void __iomem *reg;
	u8 bit_idx;
};

#define to_xr_w1s_gate(_hw) container_of(_hw, struct xr_w1s_gate, hw)

static int xr_w1s_gate_enable(struct clk_hw *hw)
{
	struct xr_w1s_gate *gate = to_xr_w1s_gate(hw);

	writel(BIT(gate->bit_idx), gate->reg + XR_W1S_SET_OFF);
	return 0;
}

static void xr_w1s_gate_disable(struct clk_hw *hw)
{
	struct xr_w1s_gate *gate = to_xr_w1s_gate(hw);

	writel(BIT(gate->bit_idx), gate->reg + XR_W1S_CLR_OFF);
}

static int xr_w1s_gate_is_enabled(struct clk_hw *hw)
{
	struct xr_w1s_gate *gate = to_xr_w1s_gate(hw);

	return !!(readl(gate->reg + XR_W1S_STAT_OFF) & BIT(gate->bit_idx));
}

static const struct clk_ops xr_w1s_gate_ops = {
	.enable = xr_w1s_gate_enable,
	.disable = xr_w1s_gate_disable,
	.is_enabled = xr_w1s_gate_is_enabled,
};

static struct clk_hw *devm_xr_w1s_gate(struct device *dev, const char *name,
				       const char *parent_name,
				       void __iomem *reg, u8 bit_idx,
				       unsigned long flags)
{
	struct xr_w1s_gate *gate;
	struct clk_init_data init = {};
	int ret;

	gate = devm_kzalloc(dev, sizeof(*gate), GFP_KERNEL);
	if (!gate)
		return ERR_PTR(-ENOMEM);

	init.name = name;
	init.ops = &xr_w1s_gate_ops;
	init.flags = flags | CLK_IGNORE_UNUSED;
	init.parent_names = parent_name ? &parent_name : NULL;
	init.num_parents = parent_name ? 1 : 0;

	gate->reg = reg;
	gate->bit_idx = bit_idx;
	gate->hw.init = &init;

	ret = devm_clk_hw_register(dev, &gate->hw);
	if (ret)
		return ERR_PTR(ret);

	return &gate->hw;
}


#define XR_MAKE_FFA_FID(grp, id)	((((0xc3U << 16) + (grp)) << 8) + (id))
#define FFA_CLK_GROUP			0x28
#define FFA_MSG_CLK_SECDIV		XR_MAKE_FFA_FID(FFA_CLK_GROUP, 0x03)
#define FFA_MSG_CLK_SECGATE		XR_MAKE_FFA_FID(FFA_CLK_GROUP, 0x04)
#define FFA_CLK_OPS_READ		0
#define FFA_CLK_OPS_WRITE		1
#define SAFE_PCLK_SPI_DMA_GT		6
#define SAFE_CLK_SPI_DMA_GT		8
#define SAFE_DIV_CLK_SPI_DMA		0

struct xr_ffa_gate {
	struct clk_hw hw;
	u32 safe_id;
};

#define to_xr_ffa_gate(_hw) container_of(_hw, struct xr_ffa_gate, hw)

static int xr_ffa_gate_enable(struct clk_hw *hw)
{
	struct xr_ffa_gate *g = to_xr_ffa_gate(hw);
	struct xsp_ffa_msg msg = {
		.fid = FFA_MSG_CLK_SECGATE,
		.data0 = g->safe_id,
		.data1 = FFA_CLK_OPS_WRITE,
		.data2 = 1,
	};
	int ret = xrsp_ffa_direct_message(&msg);

	if (ret || msg.ret) {
		pr_err("ffa safe gate %u enable failed: ret=%d msg.ret=0x%lx\n",
		       g->safe_id, ret, msg.ret);
		return ret ? ret : -EINVAL;
	}
	return 0;
}

static void xr_ffa_gate_disable(struct clk_hw *hw)
{
	struct xr_ffa_gate *g = to_xr_ffa_gate(hw);
	struct xsp_ffa_msg msg = {
		.fid = FFA_MSG_CLK_SECGATE,
		.data0 = g->safe_id,
		.data1 = FFA_CLK_OPS_WRITE,
		.data2 = 0,
	};

	xrsp_ffa_direct_message(&msg);
}

static int xr_ffa_gate_is_enabled(struct clk_hw *hw)
{
	struct xr_ffa_gate *g = to_xr_ffa_gate(hw);
	struct xsp_ffa_msg msg = {
		.fid = FFA_MSG_CLK_SECGATE,
		.data0 = g->safe_id,
		.data1 = FFA_CLK_OPS_READ,
	};

	if (!xrsp_ffa_is_ready())
		return 0;
	if (xrsp_ffa_direct_message(&msg))
		return 0;
	return !!msg.ret;
}

static const struct clk_ops xr_ffa_gate_ops = {
	.enable = xr_ffa_gate_enable,
	.disable = xr_ffa_gate_disable,
	.is_enabled = xr_ffa_gate_is_enabled,
};

static struct clk_hw *devm_xr_ffa_gate(struct device *dev, const char *name,
				       const char *parent_name, u32 safe_id,
				       unsigned long flags)
{
	struct xr_ffa_gate *g;
	struct clk_init_data init = {};
	int ret;

	g = devm_kzalloc(dev, sizeof(*g), GFP_KERNEL);
	if (!g)
		return ERR_PTR(-ENOMEM);
	init.name = name;
	init.ops = &xr_ffa_gate_ops;
	init.flags = flags | CLK_IGNORE_UNUSED;
	init.parent_names = parent_name ? &parent_name : NULL;
	init.num_parents = parent_name ? 1 : 0;
	g->safe_id = safe_id;
	g->hw.init = &init;
	ret = devm_clk_hw_register(dev, &g->hw);
	return ret ? ERR_PTR(ret) : &g->hw;
}

struct xr_ffa_div {
	struct clk_hw hw;
	u32 safe_id;
	u8 width;
};

#define to_xr_ffa_div(_hw) container_of(_hw, struct xr_ffa_div, hw)

static unsigned long xr_ffa_div_recalc_rate(struct clk_hw *hw,
					    unsigned long parent_rate)
{
	struct xr_ffa_div *d = to_xr_ffa_div(hw);
	struct xsp_ffa_msg msg = {
		.fid = FFA_MSG_CLK_SECDIV,
		.data0 = d->safe_id,
		.data1 = FFA_CLK_OPS_READ,
	};
	unsigned int val = 0;

	if (xrsp_ffa_is_ready() && !xrsp_ffa_direct_message(&msg))
		val = (unsigned int)msg.ret & ((1U << d->width) - 1);
	return DIV_ROUND_UP_ULL((u64)parent_rate, val + 1);
}

static int xr_ffa_div_determine_rate(struct clk_hw *hw,
				     struct clk_rate_request *req)
{
	struct xr_ffa_div *d = to_xr_ffa_div(hw);
	unsigned int max_div = 1U << d->width;
	unsigned int div;

	if (!req->rate)
		req->rate = 1;
	div = DIV_ROUND_UP(req->best_parent_rate, req->rate);
	div = clamp(div, 1U, max_div);
	req->rate = DIV_ROUND_UP(req->best_parent_rate, div);
	return 0;
}

static int xr_ffa_div_set_rate(struct clk_hw *hw, unsigned long rate,
			       unsigned long parent_rate)
{
	struct xr_ffa_div *d = to_xr_ffa_div(hw);
	unsigned int max_div = 1U << d->width;
	unsigned int div = clamp((unsigned int)DIV_ROUND_UP(parent_rate, rate), 1U, max_div);
	struct xsp_ffa_msg msg = {
		.fid = FFA_MSG_CLK_SECDIV,
		.data0 = d->safe_id,
		.data1 = FFA_CLK_OPS_WRITE,
		.data2 = div - 1,
	};
	int ret = xrsp_ffa_direct_message(&msg);

	if (ret || msg.ret) {
		pr_err("ffa secdiv %u set div=%u failed: ret=%d msg.ret=0x%lx\n",
		       d->safe_id, div, ret, msg.ret);
		return ret ? ret : -EINVAL;
	}
	return 0;
}

static const struct clk_ops xr_ffa_div_ops = {
	.recalc_rate = xr_ffa_div_recalc_rate,
	.determine_rate = xr_ffa_div_determine_rate,
	.set_rate = xr_ffa_div_set_rate,
};

static struct clk_hw *devm_xr_ffa_div(struct device *dev, const char *name,
				      const char *parent_name, u32 safe_id,
				      u8 width)
{
	struct xr_ffa_div *d;
	struct clk_init_data init = {};
	int ret;

	d = devm_kzalloc(dev, sizeof(*d), GFP_KERNEL);
	if (!d)
		return ERR_PTR(-ENOMEM);
	init.name = name;
	init.ops = &xr_ffa_div_ops;
	init.flags = CLK_IGNORE_UNUSED | CLK_GET_RATE_NOCACHE;
	init.parent_names = &parent_name;
	init.num_parents = 1;
	d->safe_id = safe_id;
	d->width = width;
	d->hw.init = &init;
	ret = devm_clk_hw_register(dev, &d->hw);
	return ret ? ERR_PTR(ret) : &d->hw;
}

struct xr_ffa_pll {
	struct clk_hw hw;
	void __iomem *lock_reg;
	u32 lock_mask;
	u32 safe_id;
	u32 vco_rate_flag;
	unsigned long fixed_rate;
};

#define to_xr_ffa_pll(_hw) container_of(_hw, struct xr_ffa_pll, hw)

static int xr_ffa_pll_is_enabled(struct clk_hw *hw)
{
	struct xr_ffa_pll *p = to_xr_ffa_pll(hw);

	return !!(readl(p->lock_reg) & p->lock_mask);
}

static int xr_ffa_pll_enable(struct clk_hw *hw)
{
	struct xr_ffa_pll *p = to_xr_ffa_pll(hw);
	struct xsp_ffa_msg msg = {
		.fid = FFA_MSG_CLK_PLL,
		.data0 = p->safe_id,
		.data1 = 1, /* FFA_CLK_OPS_WRITE */
		.data2 = FFA_PLL_ENABLE,
		.data3 = p->vco_rate_flag,
	};
	int ret;

	if (xr_ffa_pll_is_enabled(hw))
		return 0;

	if (!xrsp_ffa_is_ready()) {
		pr_err("ffa pll %u enable: xsp_ffa not ready\n", p->safe_id);
		return -EPROBE_DEFER;
	}

	ret = xrsp_ffa_direct_message(&msg);
	if (ret || msg.ret) {
		pr_err("ffa pll %u enable failed: ret=%d msg.ret=0x%lx\n",
		       p->safe_id, ret, msg.ret);
		return -EINVAL;
	}
	return 0;
}

static void xr_ffa_pll_disable(struct clk_hw *hw)
{
	struct xr_ffa_pll *p = to_xr_ffa_pll(hw);
	struct xsp_ffa_msg msg = {
		.fid = FFA_MSG_CLK_PLL,
		.data0 = p->safe_id,
		.data1 = 1, /* FFA_CLK_OPS_WRITE */
		.data2 = FFA_PLL_DISABLE,
		.data3 = 0,
	};

	if (xrsp_ffa_is_ready())
		xrsp_ffa_direct_message(&msg);
}

static unsigned long xr_ffa_pll_recalc_rate(struct clk_hw *hw,
					    unsigned long parent_rate)
{
	struct xr_ffa_pll *p = to_xr_ffa_pll(hw);

	return p->fixed_rate;
}

static const struct clk_ops xr_ffa_pll_ops = {
	.enable = xr_ffa_pll_enable,
	.disable = xr_ffa_pll_disable,
	.is_enabled = xr_ffa_pll_is_enabled,
	.recalc_rate = xr_ffa_pll_recalc_rate,
};

static struct clk_hw *devm_xr_ffa_pll(struct device *dev, const char *name,
				      const char *parent_name,
				      void __iomem *lock_reg, u32 lock_mask,
				      u32 safe_id, u32 vco_rate_flag,
				      unsigned long fixed_rate)
{
	struct xr_ffa_pll *p;
	struct clk_init_data init = {};
	int ret;

	p = devm_kzalloc(dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return ERR_PTR(-ENOMEM);

	p->lock_reg = lock_reg;
	p->lock_mask = lock_mask;
	p->safe_id = safe_id;
	p->vco_rate_flag = vco_rate_flag;
	p->fixed_rate = fixed_rate;

	init.name = name;
	init.ops = &xr_ffa_pll_ops;
	init.parent_names = parent_name ? &parent_name : NULL;
	init.num_parents = parent_name ? 1 : 0;
	p->hw.init = &init;

	ret = devm_clk_hw_register(dev, &p->hw);
	if (ret)
		return ERR_PTR(ret);
	return &p->hw;
}

struct xr_pmu_clk {
	struct clk_hw hw;
	u16 reg;
	u8 mask;
};

#define to_xr_pmu_clk(_hw) container_of(_hw, struct xr_pmu_clk, hw)

static int xr_pmu_clk_enable(struct clk_hw *hw)
{
	struct xr_pmu_clk *c = to_xr_pmu_clk(hw);
	u8 val = 0;
	int ret;

	ret = xr_spmi_read_pmic_byte(c->reg, &val);
	if (ret)
		return ret;
	val |= c->mask;
	return xr_spmi_write_pmic_byte(c->reg, val);
}

static void xr_pmu_clk_disable(struct clk_hw *hw)
{
	struct xr_pmu_clk *c = to_xr_pmu_clk(hw);
	u8 val = 0;

	if (!xr_spmi_read_pmic_byte(c->reg, &val)) {
		val &= ~c->mask;
		xr_spmi_write_pmic_byte(c->reg, val);
	}
}

static int xr_pmu_clk_is_enabled(struct clk_hw *hw)
{
	struct xr_pmu_clk *c = to_xr_pmu_clk(hw);
	u8 val = 0;

	if (xr_spmi_read_pmic_byte(c->reg, &val))
		return 0;
	return !!(val & c->mask);
}

static const struct clk_ops xr_pmu_clk_ops = {
	.enable = xr_pmu_clk_enable,
	.disable = xr_pmu_clk_disable,
	.is_enabled = xr_pmu_clk_is_enabled,
};

static struct clk_hw *devm_xr_pmu_clk(struct device *dev, const char *name,
				      const char *parent_name, u16 reg, u8 mask)
{
	struct xr_pmu_clk *c;
	struct clk_init_data init = {};
	int ret;

	c = devm_kzalloc(dev, sizeof(*c), GFP_KERNEL);
	if (!c)
		return ERR_PTR(-ENOMEM);

	c->reg = reg;
	c->mask = mask;
	init.name = name;
	init.ops = &xr_pmu_clk_ops;
	init.parent_names = parent_name ? &parent_name : NULL;
	init.num_parents = parent_name ? 1 : 0;
	c->hw.init = &init;

	ret = devm_clk_hw_register(dev, &c->hw);
	if (ret)
		return ERR_PTR(ret);
	return &c->hw;
}

static DEFINE_SPINLOCK(xr_hss2_clk_lock);
static DEFINE_SPINLOCK(xr_hss1_clk_lock);

static int xr_o1_clk_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct clk_hw_onecell_data *data;
	struct clk_hw **hws;
	void __iomem *hss1, *hss2, *peri;
	int i, ret;

	hss1 = devm_ioremap(dev, XR_HSS1_CRG_PHYS, XR_HSS1_CRG_SIZE);
	if (!hss1)
		return -ENOMEM;

	peri = devm_ioremap(dev, XR_PERI_CRG_PHYS, XR_PERI_CRG_SIZE);
	if (!peri)
		return -ENOMEM;

	hss2 = devm_ioremap(dev, XR_HSS2_CRG_PHYS, XR_HSS2_CRG_SIZE);
	if (!hss2)
		return -ENOMEM;

	data = devm_kzalloc(dev, struct_size(data, hws, XR_CLK_END), GFP_KERNEL);
	if (!data)
		return -ENOMEM;
	data->num = XR_CLK_END;
	hws = data->hws;
	for (i = 0; i < XR_CLK_END; i++)
		hws[i] = ERR_PTR(-ENOENT);

	/* Fixed PLL root already locked by UEFI: GPLL_PERI = 1671.168 MHz */
	devm_clk_hw_register_fixed_rate(dev, "clk_gpll_peri", NULL, 0, 1671168000UL);

	/* HSS1 bus root clocks: clk_hss1 = 417.792 MHz, bus_cfg = 208.896 MHz */
	hws[XR_CLK_HSS1] = devm_clk_hw_register_fixed_factor(dev, "clk_hss1",
			"clk_gpll_peri", CLK_IGNORE_UNUSED, 1, 4);
	hws[XR_CLK_HSS1_BUS_CFG_DIV] = devm_clk_hw_register_fixed_factor(dev,
			"clk_hss1_bus_cfg_div", "clk_hss1", CLK_IGNORE_UNUSED, 1, 2);
	hws[XR_CLK_HSS1_BUS_CFG_INI] = devm_clk_hw_register_fixed_factor(dev,
			"clk_hss1_bus_cfg_ini", "clk_hss1_bus_cfg_div", CLK_IGNORE_UNUSED, 1, 1);

	/* UFS core clock chain (417.792 MHz) */
	hws[XR_CLK_UFS_CORE_SC_GT] = devm_clk_hw_register_gate(dev, "clk_ufs_core_sc_gt",
			"clk_hss1", CLK_IGNORE_UNUSED,
			hss1 + HSS1_CRG_CLKDIV1,
			HSS1_CRG_CLKDIV1_SC_GT_CLK_UFS_CORE_SHIFT,
			CLK_GATE_HIWORD_MASK, &xr_hss1_clk_lock);
	hws[XR_CLK_UFS_CORE_DIV] = devm_clk_hw_register_divider(dev, "clk_ufs_core_div",
			"clk_ufs_core_sc_gt", CLK_IGNORE_UNUSED,
			hss1 + HSS1_CRG_CLKDIV1,
			HSS1_CRG_CLKDIV1_DIV_CLK_UFS_CORE_SHIFT, 6,
			CLK_DIVIDER_HIWORD_MASK, &xr_hss1_clk_lock);
	hws[XR_CLK_UFS_CORE_INI] = devm_clk_hw_register_fixed_factor(dev, "clk_ufs_core_ini",
			"clk_ufs_core_div", CLK_SET_RATE_PARENT | CLK_IGNORE_UNUSED, 1, 1);
	hws[XR_CLK_UFS_CORE] = devm_xr_w1s_gate(dev, "clk_ufs_core", "clk_ufs_core_ini",
			hss1 + HSS1_CRG_CLKGT0_W1S,
			HSS1_CRG_CLKGT0_W1S_GT_CLK_UFS_CORE_SHIFT,
			CLK_SET_RATE_PARENT);

	/* UFS APB clock (208.896 MHz) */
	hws[XR_PCLK_UFS_APB] = devm_xr_w1s_gate(dev, "pclk_ufs_apb", "clk_hss1_bus_cfg_ini",
			hss1 + HSS1_CRG_CLKGT0_W1S,
			HSS1_CRG_CLKGT0_W1S_GT_PCLK_UFS_APB_SHIFT, 0);

	/* UFS MPHY cfg clock chain (104.448 MHz) */
	hws[XR_CLK_UFS_MPHY_CFG_SC_GT] = devm_clk_hw_register_gate(dev, "clk_ufs_mphy_cfg_sc_gt",
			"clk_hss1", CLK_IGNORE_UNUSED,
			hss1 + HSS1_CRG_CLKDIV2,
			HSS1_CRG_CLKDIV2_SC_GT_CLK_UFS_MPHY_CFG_SHIFT,
			CLK_GATE_HIWORD_MASK, &xr_hss1_clk_lock);
	hws[XR_CLK_UFS_MPHY_CFG_DIV] = devm_clk_hw_register_divider(dev, "clk_ufs_mphy_cfg_div",
			"clk_ufs_mphy_cfg_sc_gt", CLK_IGNORE_UNUSED,
			hss1 + HSS1_CRG_CLKDIV2,
			HSS1_CRG_CLKDIV2_DIV_CLK_UFS_MPHY_CFG_SHIFT, 6,
			CLK_DIVIDER_HIWORD_MASK, &xr_hss1_clk_lock);
	hws[XR_CLK_UFS_MPHY_CFG] = devm_xr_w1s_gate(dev, "clk_ufs_mphy_cfg", "clk_ufs_mphy_cfg_div",
			hss1 + HSS1_CRG_CLKGT0_W1S,
			HSS1_CRG_CLKGT0_W1S_GT_CLK_UFS_MPHY_CFG_SHIFT,
			CLK_SET_RATE_PARENT);

	/* UFS TPC & AXI bridge gates */
	hws[XR_ACLK_UFSCTRL_TPC] = devm_xr_w1s_gate(dev, "aclk_ufsctrl_tpc", "clk_ufs_core_ini",
			hss1 + HSS1_CRG_CLKGT2_W1S,
			HSS1_CRG_CLKGT2_W1S_GT_ACLK_UFSCTRL_TPC_SHIFT, 0);
	hws[XR_ACLK_UFSCTRL_ABRG_SLV] = devm_xr_w1s_gate(dev, "aclk_ufsctrl_abrg_slv",
			"clk_ufs_core_ini", hss1 + HSS1_CRG_CLKGT0_W1S,
			HSS1_CRG_CLKGT0_W1S_GT_ACLK_UFSCTRL_ABRG_SLV_SHIFT, 0);
	hws[XR_ACLK_UFSESI_ABRG_SLV] = devm_xr_w1s_gate(dev, "aclk_ufsesi_abrg_slv",
			"clk_ufs_core_ini", hss1 + HSS1_CRG_CLKGT0_W1S,
			HSS1_CRG_CLKGT0_W1S_GT_ACLK_UFSESI_ABRG_SLV_SHIFT, 0);

	/* HSS1 USB 2.0/3.0 subsystem clocks (dwc3@E1AC0000 / xr_usb@E1890000) */
	devm_clk_hw_register_fixed_rate(dev, "clkin_sys", NULL, 0, 38400000UL);
	hws[XR_CLK_SYS_HSS1] = devm_clk_hw_register_fixed_factor(dev, "clk_sys_hss1",
			"clkin_sys", CLK_IGNORE_UNUSED, 1, 1);
	hws[XR_CLK_REF_HSS1] = devm_clk_hw_register_fixed_factor(dev, "clkin_ref_hss1",
			"clkin_sys", CLK_IGNORE_UNUSED, 1, 1);
	hws[XR_CLK_SYS_DIV2] = devm_clk_hw_register_fixed_factor(dev, "clk_sys_div2",
			"clk_sys_hss1", CLK_IGNORE_UNUSED, 1, 2);

	hws[XR_PCLK_EUSB_ABRG_SLV] = devm_xr_w1s_gate(dev, "pclk_eusb_abrg_slv",
			"clk_hss1_bus_cfg_ini", hss1 + HSS1_CRG_CLKGT2_W1S,
			HSS1_CRG_CLKGT2_W1S_GT_PCLK_EUSB_ABRG_SLV_SHIFT, 0);
	hws[XR_PCLK_USB_COMBOPHY_APB0] = devm_xr_w1s_gate(dev, "pclk_usb_combophy_apb0",
			"clk_hss1_bus_cfg_ini", hss1 + HSS1_CRG_CLKGT0_W1S,
			HSS1_CRG_CLKGT0_W1S_GT_PCLK_USB_COMBOPHY_APB0_SHIFT, 0);
	hws[XR_PCLK_USB_COMBOPHY_APB1] = devm_xr_w1s_gate(dev, "pclk_usb_combophy_apb1",
			"clk_hss1_bus_cfg_ini", hss1 + HSS1_CRG_CLKGT0_W1S,
			HSS1_CRG_CLKGT0_W1S_GT_PCLK_USB_COMBOPHY_APB1_SHIFT, 0);
	hws[XR_PCLK_USB_COMBOPHY_TCA] = devm_xr_w1s_gate(dev, "pclk_usb_combophy_tca",
			"clk_hss1_bus_cfg_ini", hss1 + HSS1_CRG_CLKGT0_W1S,
			HSS1_CRG_CLKGT0_W1S_GT_PCLK_USB_COMBOPHY_TCA_SHIFT, 0);

	hws[XR_PCLK_DPTX_TRNG_APB_SC_GT] = devm_clk_hw_register_gate(dev,
			"pclk_dptx_trng_apb_sc_gt", "clk_hss1_bus_cfg_ini",
			CLK_IGNORE_UNUSED, hss1 + HSS1_CRG_CLKDIV1,
			HSS1_CRG_CLKDIV1_SC_GT_PCLK_DPTX_TRNG_APB_SHIFT,
			CLK_GATE_HIWORD_MASK, &xr_hss1_clk_lock);
	hws[XR_PCLK_DPTX_TRNG_APB_DIV] = devm_clk_hw_register_divider(dev,
			"pclk_dptx_trng_apb_div", "pclk_dptx_trng_apb_sc_gt",
			CLK_IGNORE_UNUSED, hss1 + HSS1_CRG_CLKDIV1,
			HSS1_CRG_CLKDIV1_DIV_PCLK_DPTX_TRNG_APB_SHIFT, 2,
			CLK_DIVIDER_HIWORD_MASK, &xr_hss1_clk_lock);
	hws[XR_PCLK_USB_EUSB_APB] = devm_xr_w1s_gate(dev, "pclk_usb_eusb_apb",
			"pclk_dptx_trng_apb_div", hss1 + HSS1_CRG_CLKGT0_W1S,
			HSS1_CRG_CLKGT0_W1S_GT_PCLK_USB_EUSB_APB_SHIFT, 0);
	hws[XR_PCLK_USB_SUBSYS_SCTRL_APB] = devm_xr_w1s_gate(dev,
			"pclk_usb_subsys_sctrl_apb", "clk_hss1_bus_cfg_ini",
			hss1 + HSS1_CRG_CLKGT0_W1S,
			HSS1_CRG_CLKGT0_W1S_GT_PCLK_USB_SUBSYS_SCTRL_APB_SHIFT, 0);

	hws[XR_CLK_USB_BUS_EARLY_SC_GT] = devm_clk_hw_register_gate(dev,
			"clk_usb_bus_early_sc_gt", "clk_hss1",
			CLK_IGNORE_UNUSED, hss1 + HSS1_CRG_CLKDIV2,
			HSS1_CRG_CLKDIV2_SC_GT_CLK_USB_BUS_EARLY_SHIFT,
			CLK_GATE_HIWORD_MASK, &xr_hss1_clk_lock);
	hws[XR_CLK_USB_BUS_EARLY_DIV] = devm_clk_hw_register_divider(dev,
			"clk_usb_bus_early_div", "clk_usb_bus_early_sc_gt",
			CLK_IGNORE_UNUSED, hss1 + HSS1_CRG_CLKDIV2,
			HSS1_CRG_CLKDIV2_DIV_CLK_USB_BUS_EARLY_SHIFT, 6,
			CLK_DIVIDER_HIWORD_MASK, &xr_hss1_clk_lock);
	hws[XR_CLK_USB_BUS_EARLY_INI] = devm_clk_hw_register_fixed_factor(dev,
			"clk_usb_bus_early_ini", "clk_usb_bus_early_div",
			CLK_SET_RATE_PARENT | CLK_IGNORE_UNUSED, 1, 1);
	hws[XR_CLK_USB_BUS_EARLY] = devm_xr_w1s_gate(dev, "clk_usb_bus_early",
			"clk_usb_bus_early_ini", hss1 + HSS1_CRG_CLKGT0_W1S,
			HSS1_CRG_CLKGT0_W1S_GT_CLK_USB_BUS_EARLY_SHIFT,
			CLK_SET_RATE_PARENT);

	hws[XR_CLK_USB_COMBOPHY_FW] = devm_xr_w1s_gate(dev, "clk_usb_combophy_fw",
			"clk_hss1_bus_cfg_ini", hss1 + HSS1_CRG_CLKGT0_W1S,
			HSS1_CRG_CLKGT0_W1S_GT_CLK_USB_COMBOPHY_FW_SHIFT, 0);
	hws[XR_CLK_USB_COMPHY_SUSPEND] = devm_clk_hw_register_fixed_factor(dev,
			"clk_usb_comphy_suspend", "clkin_ref_hss1",
			CLK_IGNORE_UNUSED, 1, 1);
	hws[XR_CLK_USB_CONTROLLER_SUSPEND] = devm_clk_hw_register_fixed_factor(dev,
			"clk_usb_controller_suspend", "clkin_ref_hss1",
			CLK_IGNORE_UNUSED, 1, 1);
	hws[XR_CLK_USB_REF_ALT] = devm_xr_w1s_gate(dev, "clk_usb_ref_alt",
			"clk_sys_hss1", hss1 + HSS1_CRG_CLKGT0_W1S,
			HSS1_CRG_CLKGT0_W1S_GT_CLK_USB_REF_ALT_SHIFT, 0);
	hws[XR_CLK_USB_EUSB_REF] = devm_xr_w1s_gate(dev, "clk_usb_eusb_ref",
			"clk_sys_div2", hss1 + HSS1_CRG_CLKGT0_W1S,
			HSS1_CRG_CLKGT0_W1S_GT_CLK_USB_EUSB_REF_SHIFT, 0);
	hws[XR_CLK_USB_CONTROLLER_REF_INI] = devm_clk_hw_register_fixed_factor(dev,
			"clk_usb_controller_ref_ini", "clk_sys_div2",
			CLK_IGNORE_UNUSED, 1, 1);
	hws[XR_CLK_USB_CONTROLLER_REF] = devm_xr_w1s_gate(dev, "clk_usb_controller_ref",
			"clk_usb_controller_ref_ini", hss1 + HSS1_CRG_CLKGT0_W1S,
			HSS1_CRG_CLKGT0_W1S_GT_CLK_USB_CONTROLLER_REF_SHIFT, 0);
	hws[XR_ACLK_USBCTRL_TPC] = devm_xr_w1s_gate(dev, "aclk_usbctrl_tpc",
			"clk_usb_bus_early_ini", hss1 + HSS1_CRG_CLKGT2_W1S,
			HSS1_CRG_CLKGT2_W1S_GT_ACLK_USBCTRL_TPC_SHIFT, 0);


	/* LPIS SPI_DMAC (dw_spi9 touchscreen) clocks via FF-A secure partition */
	hws[XR_CLK_GPLL] = devm_clk_hw_register_fixed_rate(dev, "clk_gpll", NULL, 0, 1671168000);
	hws[XR_CLK_LPPLL] = devm_clk_hw_register_fixed_rate(dev, "clk_lppll", NULL, 0, 491520000);
	hws[XR_CLK_LPLL_LPIS] = devm_clk_hw_register_fixed_factor(dev, "clk_lppll_lpis",
			"clk_lppll", CLK_IGNORE_UNUSED, 1, 1);
	hws[XR_PCLK_LPIS_BUS_INI] = devm_clk_hw_register_fixed_factor(dev, "pclk_lpis_bus_ini",
			"clk_gpll", CLK_IGNORE_UNUSED, 1, 4);
	hws[XR_PCLK_LPIS_SPI_DMAC] = devm_xr_ffa_gate(dev, "pclk_lpis_spi_dmac",
			"pclk_lpis_bus_ini", SAFE_PCLK_SPI_DMA_GT, 0);
	hws[XR_CLK_SPI_DMAC_DIV] = devm_xr_ffa_div(dev, "clk_spi_dmac_div",
			"clk_lppll_lpis", SAFE_DIV_CLK_SPI_DMA, 6);
	hws[XR_CLK_SPI_DMAC] = devm_xr_ffa_gate(dev, "clk_spi_dmac",
			"clk_spi_dmac_div", SAFE_CLK_SPI_DMA_GT, CLK_SET_RATE_PARENT);

	/* PERI_CRG I2C10 (POGO floating keyboard + trackpad) clock chain */
	hws[XR_CLK_CFGBUS_SW] = devm_clk_hw_register_fixed_factor(dev, "clk_cfgbus_sw",
			"clk_gpll", CLK_IGNORE_UNUSED, 1, 7);
	hws[XR_CLK_PERICFG_BUS_INI] = devm_clk_hw_register_fixed_factor(dev,
			"clk_pericfg_bus_ini", "clk_cfgbus_sw", CLK_IGNORE_UNUSED, 1, 2);
	hws[XR_PCLK_I2C10] = devm_xr_w1s_gate(dev, "pclk_i2c10", "clk_pericfg_bus_ini",
			peri + PERI_CRG_CLKGT1_W1S,
			PERI_CRG_CLKGT1_W1S_GT_PCLK_I2C10_SHIFT, 0);
	hws[XR_PCLK_I2C12] = devm_xr_w1s_gate(dev, "pclk_i2c12", "clk_pericfg_bus_ini",
			peri + PERI_CRG_CLKGT1_W1S,
			PERI_CRG_CLKGT1_W1S_GT_PCLK_I2C12_SHIFT, 0);
	hws[XR_PCLK_I2C6] = devm_xr_w1s_gate(dev, "pclk_i2c6", "clk_pericfg_bus_ini",
			peri + PERI_CRG_CLKGT1_W1S,
			PERI_CRG_CLKGT1_W1S_GT_PCLK_I2C6_SHIFT, 0);
	hws[XR_PCLK_I2C20] = devm_xr_w1s_gate(dev, "pclk_i2c20", "clk_pericfg_bus_ini",
			peri + PERI_CRG_CLKGT1_W1S,
			PERI_CRG_CLKGT1_W1S_GT_PCLK_I2C20_SHIFT, 0);
	hws[XR_PCLK_I2C3] = devm_xr_w1s_gate(dev, "pclk_i2c3", "clk_pericfg_bus_ini",
			peri + PERI_CRG_CLKGT1_W1S,
			PERI_CRG_CLKGT1_W1S_GT_PCLK_I2C3_SHIFT, 0);
	hws[XR_PCLK_I2C11] = devm_xr_w1s_gate(dev, "pclk_i2c11", "clk_pericfg_bus_ini",
			peri + PERI_CRG_CLKGT1_W1S,
			PERI_CRG_CLKGT1_W1S_GT_PCLK_I2C11_SHIFT, 0);

	hws[XR_CLK_IP_SW] = devm_clk_hw_register_fixed_factor(dev, "clk_ip_sw",
			"clk_gpll_peri", CLK_IGNORE_UNUSED, 1, 1);
	hws[XR_CLK_I2C_SC_GT] = devm_clk_hw_register_gate(dev, "clk_i2c_sc_gt",
			"clk_ip_sw", CLK_IGNORE_UNUSED,
			peri + PERI_CRG_CLKDIV12,
			PERI_CRG_CLKDIV12_SC_GT_CLK_I2C_SHIFT,
			CLK_GATE_HIWORD_MASK, &xr_peri_clk_lock);
	hws[XR_CLK_I2C_DIV] = devm_clk_hw_register_divider(dev, "clk_i2c_div",
			"clk_i2c_sc_gt", CLK_IGNORE_UNUSED,
			peri + PERI_CRG_CLKDIV12,
			PERI_CRG_CLKDIV12_DIV_CLK_I2C_SHIFT, 6,
			CLK_DIVIDER_HIWORD_MASK, &xr_peri_clk_lock);
	hws[XR_CLK_I2C_INI] = devm_clk_hw_register_fixed_factor(dev, "clk_i2c_ini",
			"clk_i2c_div", CLK_SET_RATE_PARENT | CLK_IGNORE_UNUSED, 1, 1);
	hws[XR_CLK_I2C10] = devm_xr_w1s_gate(dev, "clk_i2c10", "clk_i2c_ini",
			peri + PERI_CRG_CLKGT2_W1S,
			PERI_CRG_CLKGT2_W1S_GT_CLK_I2C10_SHIFT,
			CLK_SET_RATE_PARENT);
	hws[XR_CLK_I2C12] = devm_xr_w1s_gate(dev, "clk_i2c12", "clk_i2c_ini",
			peri + PERI_CRG_CLKGT2_W1S,
			PERI_CRG_CLKGT2_W1S_GT_CLK_I2C12_SHIFT,
			CLK_SET_RATE_PARENT);
	hws[XR_CLK_I2C6] = devm_xr_w1s_gate(dev, "clk_i2c6", "clk_i2c_ini",
			peri + PERI_CRG_CLKGT2_W1S,
			PERI_CRG_CLKGT2_W1S_GT_CLK_I2C6_SHIFT,
			CLK_SET_RATE_PARENT);
	hws[XR_CLK_I2C20] = devm_xr_w1s_gate(dev, "clk_i2c20", "clk_i2c_ini",
			peri + PERI_CRG_CLKGT2_W1S,
			PERI_CRG_CLKGT2_W1S_GT_CLK_I2C20_SHIFT,
			CLK_SET_RATE_PARENT);
	hws[XR_CLK_I2C3] = devm_xr_w1s_gate(dev, "clk_i2c3", "clk_i2c_ini",
			peri + PERI_CRG_CLKGT2_W1S,
			PERI_CRG_CLKGT2_W1S_GT_CLK_I2C3_SHIFT,
			CLK_SET_RATE_PARENT);
	hws[XR_CLK_I2C11] = devm_xr_w1s_gate(dev, "clk_i2c11", "clk_i2c_ini",
			peri + PERI_CRG_CLKGT2_W1S,
			PERI_CRG_CLKGT2_W1S_GT_CLK_I2C11_SHIFT,
			CLK_SET_RATE_PARENT);

	/* PERI_CRG UART3 (MT6639 Bluetooth 5.4) clock chain */
	hws[XR_PCLK_UART3_ABRG] = devm_xr_w1s_gate(dev, "pclk_uart3_abrg",
			"clk_pericfg_bus_ini", peri + PERI_CRG_CLKGT1_W1S,
			PERI_CRG_CLKGT1_W1S_GT_PCLK_UART3_ABRG_SHIFT, 0);
	hws[XR_CLK_UART_SC_GT] = devm_clk_hw_register_gate(dev, "clk_uart_sc_gt",
			"clk_ip_sw", CLK_IGNORE_UNUSED,
			peri + PERI_CRG_CLKDIV3,
			PERI_CRG_CLKDIV3_SC_GT_CLK_UART_SHIFT,
			CLK_GATE_HIWORD_MASK, &xr_peri_clk_lock);
	hws[XR_CLK_UART_DIV] = devm_clk_hw_register_divider(dev, "clk_uart_div",
			"clk_uart_sc_gt", CLK_IGNORE_UNUSED,
			peri + PERI_CRG_CLKDIV3,
			PERI_CRG_CLKDIV3_DIV_CLK_UART_SHIFT, 6,
			CLK_DIVIDER_HIWORD_MASK, &xr_peri_clk_lock);
	hws[XR_CLK_UART_INI] = devm_clk_hw_register_fixed_factor(dev, "clk_uart_ini",
			"clk_uart_div", CLK_SET_RATE_PARENT | CLK_IGNORE_UNUSED, 1, 1);
	hws[XR_CLK_UART3] = devm_xr_w1s_gate(dev, "clk_uart3", "clk_uart_ini",
			peri + PERI_CRG_CLKGT1_W1S,
			PERI_CRG_CLKGT1_W1S_GT_CLK_UART3_SHIFT,
			CLK_SET_RATE_PARENT);

	/* PERI_CRG PCIe AUX clock chain (491.52 MHz -> ~19.67 MHz) */
	hws[XR_CLK_LPPLL_PERI] = devm_clk_hw_register_fixed_factor(dev, "clk_lppll_peri",
			"clk_lppll", CLK_IGNORE_UNUSED, 1, 1);
	hws[XR_CLK_PCIE_AUX_SC_GT] = devm_clk_hw_register_gate(dev, "clk_pcie_aux_sc_gt",
			"clk_lppll_peri", CLK_IGNORE_UNUSED,
			peri + PERI_CRG_CLKDIV23,
			PERI_CRG_CLKDIV23_SC_GT_CLK_PCIE_AUX_SHIFT,
			CLK_GATE_HIWORD_MASK, &xr_peri_clk_lock);
	hws[XR_CLK_PCIE_AUX_DIV] = devm_clk_hw_register_divider(dev, "clk_pcie_aux_div",
			"clk_pcie_aux_sc_gt", CLK_IGNORE_UNUSED,
			peri + PERI_CRG_CLKDIV23,
			PERI_CRG_CLKDIV23_DIV_CLK_PCIE_AUX_SHIFT, 6,
			CLK_DIVIDER_HIWORD_MASK, &xr_peri_clk_lock);
	hws[XR_CLK_PCIE_AUX] = devm_xr_w1s_gate(dev, "clk_pcie_aux", "clk_pcie_aux_div",
			peri + PERI_CRG_CLKGT0_W1S,
			PERI_CRG_CLKGT0_W1S_GT_CLK_PCIE_AUX_SHIFT,
			CLK_SET_RATE_PARENT);

	/* HSS2_CRG PCIe1 (MT6639 Wi-Fi 7) clock tree */
	hws[XR_CLK_PLL_LOGIC] = devm_clk_hw_register_fixed_factor(dev, "clk_pll_logic",
			"clkin_sys", CLK_IGNORE_UNUSED, 1, 32);
	hws[XR_CLK_HSS2] = devm_clk_hw_register_fixed_factor(dev, "clk_hss2",
			"clk_gpll_peri", CLK_IGNORE_UNUSED, 1, 4);
	hws[XR_CLK_HSS2_BUS_CFG_DIV] = devm_clk_hw_register_divider(dev,
			"clk_hss2_bus_cfg_div", "clk_hss2", CLK_IGNORE_UNUSED,
			hss2 + HSS2_CRG_CLKDIV0,
			HSS2_CRG_CLKDIV0_DIV_CLK_HSS2_BUS_CFG_SHIFT, 6,
			CLK_DIVIDER_HIWORD_MASK, &xr_hss2_clk_lock);
	hws[XR_CLK_HSS2_BUS_CFG_INI] = devm_clk_hw_register_fixed_factor(dev,
			"clk_hss2_bus_cfg_ini", "clk_hss2_bus_cfg_div",
			CLK_IGNORE_UNUSED, 1, 1);

	hws[XR_CLK_HSS2_BUS_DATA_SC_GT] = devm_clk_hw_register_gate(dev,
			"clk_hss2_bus_data_sc_gt", "clk_hss2", CLK_IGNORE_UNUSED,
			hss2 + HSS2_CRG_CLKDIV1,
			HSS2_CRG_CLKDIV1_SC_GT_CLK_HSS2_BUS_DATA_SHIFT,
			CLK_GATE_HIWORD_MASK, &xr_hss2_clk_lock);
	hws[XR_CLK_HSS2_BUS_DATA_DIV] = devm_clk_hw_register_divider(dev,
			"clk_hss2_bus_data_div", "clk_hss2_bus_data_sc_gt",
			CLK_IGNORE_UNUSED, hss2 + HSS2_CRG_CLKDIV1,
			HSS2_CRG_CLKDIV1_DIV_CLK_HSS2_BUS_DATA_SHIFT, 6,
			CLK_DIVIDER_HIWORD_MASK, &xr_hss2_clk_lock);
	hws[XR_CLK_HSS2_BUS_DATA_INI] = devm_clk_hw_register_fixed_factor(dev,
			"clk_hss2_bus_data_ini", "clk_hss2_bus_data_div",
			CLK_IGNORE_UNUSED, 1, 1);

	hws[XR_PCLK_PCIE1_APB] = devm_xr_w1s_gate(dev, "pclk_pcie1_apb",
			"clk_hss2_bus_cfg_ini", hss2 + HSS2_CRG_CLKGT0_W1S,
			HSS2_CRG_CLKGT0_W1S_GT_PCLK_PCIE1_APB_SHIFT, 0);
	hws[XR_PCLK_HSS2_TCU_SLV] = devm_xr_w1s_gate(dev, "pclk_hss2_tcu_slv",
			"clk_hss2_bus_cfg_ini", hss2 + HSS2_CRG_CLKGT0_W1S,
			HSS2_CRG_CLKGT0_W1S_GT_PCLK_HSS2_TCU_SLV_SHIFT, 0);
	hws[XR_ACLK_PCIE1_AXI_SLV] = devm_xr_w1s_gate(dev, "aclk_pcie1_axi_slv",
			"clk_hss2_bus_cfg_ini", hss2 + HSS2_CRG_CLKGT0_W1S,
			HSS2_CRG_CLKGT0_W1S_GT_ACLK_PCIE1_AXI_SLV_SHIFT, 0);
	hws[XR_ACLK_HSS2_TCU] = devm_xr_w1s_gate(dev, "aclk_hss2_tcu",
			"clk_hss2_bus_data_ini", hss2 + HSS2_CRG_CLKGT0_W1S,
			HSS2_CRG_CLKGT0_W1S_GT_ACLK_HSS2_TCU_SHIFT, 0);
	hws[XR_ACLK_HSS2_TBU0] = devm_xr_w1s_gate(dev, "aclk_hss2_tbu0",
			"clk_hss2_bus_data_ini", hss2 + HSS2_CRG_CLKGT0_W1S,
			HSS2_CRG_CLKGT0_W1S_GT_ACLK_HSS2_TBU0_SHIFT, 0);
	hws[XR_ACLK_HSS2_TBU1] = devm_xr_w1s_gate(dev, "aclk_hss2_tbu1",
			"clk_hss2_bus_data_ini", hss2 + HSS2_CRG_CLKGT0_W1S,
			HSS2_CRG_CLKGT0_W1S_GT_ACLK_HSS2_TBU1_SHIFT, 0);
	hws[XR_ACLK_PCIE1_AXI_MST] = devm_xr_w1s_gate(dev, "aclk_pcie1_axi_mst",
			"clk_hss2_bus_data_ini", hss2 + HSS2_CRG_CLKGT0_W1S,
			HSS2_CRG_CLKGT0_W1S_GT_ACLK_PCIE1_AXI_MST_SHIFT, 0);

	hws[XR_CLK_PCIE0_FW_SC_GT] = devm_clk_hw_register_gate(dev, "clk_pcie0_fw_sc_gt",
			"clk_hss2", CLK_IGNORE_UNUSED, hss2 + HSS2_CRG_CLKDIV2,
			HSS2_CRG_CLKDIV2_SC_GT_CLK_PCIE0_FW_SHIFT,
			CLK_GATE_HIWORD_MASK, &xr_hss2_clk_lock);
	hws[XR_CLK_PCIE0_FW_DIV] = devm_clk_hw_register_divider(dev, "clk_pcie0_fw_div",
			"clk_pcie0_fw_sc_gt", CLK_IGNORE_UNUSED,
			hss2 + HSS2_CRG_CLKDIV2,
			HSS2_CRG_CLKDIV2_DIV_CLK_PCIE0_FW_SHIFT, 6,
			CLK_DIVIDER_HIWORD_MASK, &xr_hss2_clk_lock);
	hws[XR_CLK_PCIE0_FW_INI] = devm_clk_hw_register_fixed_factor(dev,
			"clk_pcie0_fw_ini", "clk_pcie0_fw_div",
			CLK_SET_RATE_PARENT | CLK_IGNORE_UNUSED, 1, 1);
	hws[XR_CLK_PCIE1_FW] = devm_xr_w1s_gate(dev, "clk_pcie1_fw", "clk_pcie0_fw_ini",
			hss2 + HSS2_CRG_CLKGT0_W1S,
			HSS2_CRG_CLKGT0_W1S_GT_SW_CLK_PCIE1_FW_SHIFT,
			CLK_SET_RATE_PARENT);

	hws[XR_CLK_PCIE0_AUX_INI] = devm_clk_hw_register_fixed_factor(dev,
			"clk_pcie0_aux_ini", "clk_pcie_aux",
			CLK_SET_RATE_PARENT | CLK_IGNORE_UNUSED, 1, 1);
	hws[XR_CLK_PCIE1_AUX] = devm_xr_w1s_gate(dev, "clk_pcie1_aux", "clk_pcie0_aux_ini",
			hss2 + HSS2_CRG_CLKGT0_W1S,
			HSS2_CRG_CLKGT0_W1S_GT_CLK_PCIE1_AUX_SHIFT,
			CLK_SET_RATE_PARENT);

	hws[XR_CLK_PCIE_PLL_LOGIC] = devm_xr_w1s_gate(dev, "clk_pcie_pll_logic",
			"clk_pll_logic", hss2 + HSS2_CRG_CLKGT0_W1S,
			HSS2_CRG_CLKGT0_W1S_GT_CLK_PCIE_PLL_LOGIC_SHIFT, 0);
	hws[XR_CLK_PCIE_PLL] = devm_xr_ffa_pll(dev, "clk_pcie_pll", "clk_pcie_pll_logic",
			hss2 + HSS2_CRG_PCIE_PLL_LOCK_STATE,
			HSS2_CRG_PCIE_PLL_LOCK_STATE_PLL_LOCK_MASK,
			SAFE_PLL_PCIE_PLL, VCO_RATE_2D4G, 100000000UL);

	hws[XR_CLK_PCIE1_TPC] = devm_xr_w1s_gate(dev, "clk_pcie1_tpc",
			"clk_hss2_bus_data_ini", hss2 + HSS2_CRG_CLKGT0_W1S,
			HSS2_CRG_CLKGT0_W1S_GT_CLK_PCIE1_TPC_SHIFT, 0);
	hws[XR_CLK_TCU_TPC] = devm_xr_w1s_gate(dev, "clk_tcu_tpc",
			"clk_hss2_bus_data_ini", hss2 + HSS2_CRG_CLKGT0_W1S,
			HSS2_CRG_CLKGT0_W1S_GT_CLK_TCU_TPC_SHIFT, 0);

	/* PMIC 32.768 kHz external clock O2 for MT6639 WCN */
	devm_clk_hw_register_fixed_rate(dev, "clkin_ref", NULL, 0, 32768UL);
	hws[XR_CLK_32K_O2] = devm_xr_pmu_clk(dev, "clk_32k_o2", "clkin_ref",
			TOP_REG_CRG_CONFIG3_2, BIT(0));

	ret = devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, data);
	if (ret)
		return ret;

	dev_info(dev, "registered XRING O1 HSS1/HSS2/PERI/PMIC clock provider\n");
	return 0;
}

static const struct of_device_id xr_o1_clk_of_match[] = {
	{ .compatible = "xring,xr-o1-ccm" },
	{ }
};
MODULE_DEVICE_TABLE(of, xr_o1_clk_of_match);

static struct platform_driver xr_o1_clk_driver = {
	.probe = xr_o1_clk_probe,
	.driver = {
		.name = "xring-o1-clk",
		.of_match_table = xr_o1_clk_of_match,
	},
};

static int __init xr_o1_clk_init(void)
{
	return platform_driver_register(&xr_o1_clk_driver);
}
core_initcall(xr_o1_clk_init);

MODULE_DESCRIPTION("Xiaomi XRING O1 Core Clock Controller");
MODULE_LICENSE("GPL");
