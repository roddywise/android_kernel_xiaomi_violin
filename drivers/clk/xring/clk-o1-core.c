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
#include "../../ufs/host/xring-regs/hss1_crg.h"

#define XR_HSS1_CRG_PHYS	0xe1a83000ULL
#define XR_HSS1_CRG_SIZE	0x1000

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

static DEFINE_SPINLOCK(xr_hss1_clk_lock);

static int xr_o1_clk_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct clk_hw_onecell_data *data;
	struct clk_hw **hws;
	void __iomem *hss1;
	int i, ret;

	hss1 = devm_ioremap(dev, XR_HSS1_CRG_PHYS, XR_HSS1_CRG_SIZE);
	if (!hss1)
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

	ret = devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, data);
	if (ret)
		return ret;

	dev_info(dev, "registered XRING O1 HSS1/UFS clock provider\n");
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
