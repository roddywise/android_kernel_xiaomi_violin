// SPDX-License-Identifier: GPL-2.0-only
/*
 * dwc3-xring.c - Xiaomi XRING O1 DWC3 USB 2.0 High-Speed Gadget Glue + PTN3222 Repeater
 *
 * Implements the full XRING O1 ASIC bring-up sequence:
 *  1. PTN3222 eUSB2-to-USB2 repeater release (gpio_154 HIGH) + device-mode I2C12 config
 *  2. HSS1 USB clocks/resets + LPIS bus idle exit
 *  3. eUSB2 HS PHY enable
 *  4. ComboPHY ROM-mode release + TCA toggle to USB_MODE (provides PIPE3 clocks for DWC3 reset)
 *  5. VBUS valid CC override + DWC3 controller release + USB 2.0 HS peripheral mode
 */

#include <linux/atomic.h>
#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/i2c.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/property.h>

#include "glue.h"
#include "io.h"

/* HSS1 CRG (0xe1a83000) */
#define HSS1_CRG_RST0_W1S			0x0020
#define HSS1_CRG_RST0_W1C			0x0024
#define HSS1_CRG_RST0_RO			0x0028
#define HSS1_RST_USB_SCTRL_APB_N		BIT(9)
#define HSS1_RST_USB_EUSB_APB_N			BIT(10)
#define HSS1_RST_USB_COMBOPHY_TCA_N		BIT(11)
#define HSS1_RST_USB_COMBOPHY_APB1_N		BIT(12)
#define HSS1_RST_USB_COMBOPHY_APB0_N		BIT(13)
#define HSS1_RST_USB_VCC_N			BIT(14)
#define HSS1_RST_USBCTRL_TPC_N			BIT(21)
#define HSS1_USBSYS_APB_N_MASK \
	(HSS1_RST_USB_EUSB_APB_N | HSS1_RST_USB_COMBOPHY_TCA_N | \
	 HSS1_RST_USB_COMBOPHY_APB1_N | HSS1_RST_USB_COMBOPHY_APB0_N)

/* LPIS/HSS1 ACTRL (0xe1508000) */
#define LPIS_ACTRL_HSS1_BUS_PDOM_REQ		0x04c0
#define LPIS_ACTRL_HSS1_BUS_PDOM_IDLE		0x04c4
#define HSS1_BUS_USB_IDLEREQ_SHIFT		2
#define HSS1_BUS_USB_IDLEACK_BIT		BIT(2)
#define HSS1_BUS_USB_IDLE_BIT			BIT(8)
#define HSS1_BUS_USB_IDLE_STATUS \
	(HSS1_BUS_USB_IDLEACK_BIT | HSS1_BUS_USB_IDLE_BIT)
#define BMBW(n)					(BIT(n) << 16)

/* USB SCTRL (0xe1890000) */
#define USB_VBUS_VALID_CC_SEL			0x0040
#define USB_VBUS_VALID_SEL_BIT			BIT(0)
#define USB_VBUS_VALID_CC_BIT			BIT(1)
#define USB_INTR_MASK				0x00bc
#define USB_INTR_ACPU_MASK			BIT(0)
#define USB_IP_RST_CTRL_REG_N_W1S		0x00c0
#define USB_IP_RST_CTRL_REG_N_W1C		0x00c4
#define USB_IP_RST_CTRL_REG_N_RO		0x00c8
#define USB_PHY_CFG_PLL_CPBIAS_CNTRL		0x010c
#define USB_PHY_CFG_PLL_CPBIAS_MASK		0x7fU
#define USB_EUSB_SOFT_ENABLE			0x0138
#define USB_EUSB_SOFT_ENABLE_BIT		BIT(0)
#define USB_TEST_IDDQ				0x0150
#define USB_TEST_IDDQ_BIT			BIT(0)
#define USB_IP_RST_EUSB_REG_W1S			0x016c
#define USB_IP_RST_EUSB_REG_W1C			0x0170
#define USB_IP_RST_EUSB_REG_RO			0x0174
#define USB_PHY_TEST_MODE			0x0224
#define USB_PHY_TEST_POWERDOWN_BIT		BIT(1)
#define USB_PHY_LANE0_POWER_PRESENT		0x023c
#define USB_PHY0_APB0_IF_MODE			0x0250
#define USB_IP_RST_COMBOPHY_REG_W1S		0x0290
#define USB_IP_RST_COMBOPHY_REG_W1C		0x0294
#define USB_PHY0_PCS_PWR_EN			0x02a0
#define USB_PHY0_PCS_PWR_EN_MASK		0x07U
#define USB_PHY0_PCS_PWR_STABLE			0x02a4
#define USB_PHY0_PCS_PWR_STABLE_MASK		0x03U
#define USB_PHY_SRAM_EXT_DONE_BYPASS_MODE	0x02a8
#define USB_SRAM_BYPASS_ROM_VAL			((3U << 1) | (3U << 3))
#define USB_SRAM_BYPASS_MASK			(0x06U | 0x18U)
#define USB_TYPEC_FLIP_INVERT			0x02b4

/* ComboPHY TCA (0xe1840000) */
#define XR_USB_TCA_PHYS				0xe1840000ULL
#define XR_USB_TCA_SIZE				0x10000U
#define TCA_INTR_EN				0x0004
#define TCA_INTR_STS				0x0008
#define TCA_XA_ACK_EVT				BIT(0)
#define TCA_XA_TIMEOUT_EVT			BIT(1)
#define TCA_EVT_STATUS				(TCA_XA_ACK_EVT | TCA_XA_TIMEOUT_EVT)
#define TCA_TCPC				0x0014
#define TCA_TCPC_USB_MODE			1U
#define TCA_TCPC_VALID				BIT(4)
#define TCA_CTRLSSYNC_CFG1			0x0024
#define TCA_XA_TIMEOUT_VAL_MASK			0xfffffU
#define TCA_CTRLSSYNC_DBG2			0x0030
#define TCA_DPALT_DIS_CTRL_EN			BIT(2)
#define TCA_DPALT_DIS_CTRL_VAL			BIT(18)
#define TCA_PSTATE_0				0x0050
#define TCA_UPCS_PHY_STATUS			(BIT(8) | BIT(24))

/* XRING DWC3 core quirks (from xr-usb-hsphy.c) */
#define XR_DWC3_GBMUCTL				0xc164
#define XR_DWC3_GBMUCTL_ACTIVE_ID_EN		BIT(1)
#define XR_DWC3_GUCTL1_HW_LPM_HLE_DISABLE	BIT(13)
#define XR_DWC3_GUCTL1_HW_LPM_CAP_DISABLE	BIT(14)

static atomic_t xr_ptn3222_ready = ATOMIC_INIT(0);

/* ---- PTN3222 eUSB2-to-USB2 repeater on dw_i2c12 (0x4f) ---- */

static int xr_ptn3222_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct pinctrl *pctl;
	struct pinctrl_state *rel_state;
	u32 params[32];
	int cnt, i, ret;
	s32 rev, id0, id1, id2;

	/* Release PTN3222 reset (PAD_GPIO_154 output-high) */
	pctl = devm_pinctrl_get(dev);
	if (!IS_ERR(pctl)) {
		rel_state = pinctrl_lookup_state(pctl, "release");
		if (!IS_ERR(rel_state)) {
			ret = pinctrl_select_state(pctl, rel_state);
			if (ret)
				dev_warn(dev, "pinctrl release failed: %d\n", ret);
		}
	}

	usleep_range(2000, 3000);

	rev = i2c_smbus_read_byte_data(client, 0x13);
	id0 = i2c_smbus_read_byte_data(client, 0x14);
	id1 = i2c_smbus_read_byte_data(client, 0x15);
	id2 = i2c_smbus_read_byte_data(client, 0x16);
	dev_info(dev, "PTN3222 eUSB2 repeater online (rev=0x%02x id=%02x%02x%02x)\n",
		 rev & 0xff, id0 & 0xff, id1 & 0xff, id2 & 0xff);

	cnt = of_property_count_u32_elems(dev->of_node, "device-repeater");
	if (cnt > 0 && cnt <= ARRAY_SIZE(params) && (cnt % 2) == 0) {
		if (of_property_read_u32_array(dev->of_node, "device-repeater",
					       params, cnt) == 0) {
			for (i = 0; i < cnt; i += 2) {
				ret = i2c_smbus_write_byte_data(client,
								params[i + 1],
								params[i]);
				if (ret)
					dev_warn(dev, "write reg 0x%02x=0x%02x failed: %d\n",
						 params[i + 1], params[i], ret);
			}
			dev_info(dev, "PTN3222 configured %d device-mode params\n", cnt / 2);
		}
	} else {
		/* Fallback o81a device-mode repeater tuning */
		static const u8 fallback[][2] = {
			{ 0x04, 0x33 }, { 0x06, 0x52 }, { 0x07, 0x22 },
			{ 0x08, 0x65 }, { 0x0a, 0x03 },
		};
		for (i = 0; i < ARRAY_SIZE(fallback); i++)
			i2c_smbus_write_byte_data(client, fallback[i][0], fallback[i][1]);
	}

	atomic_set(&xr_ptn3222_ready, 1);
	return 0;
}

static const struct of_device_id xr_ptn3222_of_match[] = {
	{ .compatible = "usb-repeater,PTN3222" },
	{}
};

static struct i2c_driver xr_ptn3222_driver = {
	.driver = {
		.name = "xr-ptn3222",
		.of_match_table = xr_ptn3222_of_match,
	},
	.probe = xr_ptn3222_probe,
};

/* ---- DWC3 core child driver ---- */

struct dwc3_xring {
	struct device *dev;
	void __iomem *usbsctrl;
	void __iomem *hss1actrl;
	void __iomem *hss1crg;
	void __iomem *tca;
	struct clk_bulk_data *clks;
	int num_clks;
	struct platform_device *core_pdev;
};

struct dwc3_xring_core {
	struct dwc3 dwc;
};

static const struct property_entry dwc3_xring_core_props[] = {
	PROPERTY_ENTRY_STRING("dr_mode", "peripheral"),
	PROPERTY_ENTRY_STRING("maximum-speed", "high-speed"),
	PROPERTY_ENTRY_STRING("snps,hsphy_interface", "utmi"),
	PROPERTY_ENTRY_BOOL("linux,sysdev_is_parent"),
	PROPERTY_ENTRY_BOOL("snps,dis_enblslpm_quirk"),
	PROPERTY_ENTRY_BOOL("snps,usb2-gadget-lpm-disable"),
	PROPERTY_ENTRY_BOOL("snps,dis_u2_susphy_quirk"),
	PROPERTY_ENTRY_BOOL("snps,dis_u3_susphy_quirk"),
	PROPERTY_ENTRY_BOOL("snps,dis-del-phy-power-chg-quirk"),
	{}
};

static void dwc3_xring_apply_core_quirks(struct dwc3 *dwc)
{
	u32 reg;

	/* Disable active ID feature */
	reg = dwc3_readl(dwc, XR_DWC3_GBMUCTL);
	reg &= ~XR_DWC3_GBMUCTL_ACTIVE_ID_EN;
	dwc3_writel(dwc, XR_DWC3_GBMUCTL, reg);

	/* Disable core clock gating */
	reg = dwc3_readl(dwc, DWC3_GCTL);
	reg |= DWC3_GCTL_DSBLCLKGTNG;
	dwc3_writel(dwc, DWC3_GCTL, reg);

	/* Disable HW LPM */
	reg = dwc3_readl(dwc, DWC3_GUCTL1);
	reg |= XR_DWC3_GUCTL1_HW_LPM_CAP_DISABLE |
	       XR_DWC3_GUCTL1_HW_LPM_HLE_DISABLE;
	dwc3_writel(dwc, DWC3_GUCTL1, reg);

	/* Force 8-bit UTMI HS PHY interface (matching DT phy_type = "utmi") */
	reg = dwc3_readl(dwc, DWC3_GUSB2PHYCFG(0));
	reg &= ~(DWC3_GUSB2PHYCFG_PHYIF_MASK |
		 DWC3_GUSB2PHYCFG_USBTRDTIM_MASK |
		 DWC3_GUSB2PHYCFG_ENBLSLPM |
		 DWC3_GUSB2PHYCFG_SUSPHY);
	reg |= DWC3_GUSB2PHYCFG_PHYIF(UTMI_PHYIF_8_BIT) |
	       DWC3_GUSB2PHYCFG_USBTRDTIM(USBTRDTIM_UTMI_8_BIT);
	dwc3_writel(dwc, DWC3_GUSB2PHYCFG(0), reg);
}

static int dwc3_xring_core_probe(struct platform_device *pdev)
{
	struct dwc3_probe_data probe_data = {};
	struct device *dev = &pdev->dev;
	struct dwc3_xring_core *core;
	struct resource *res;
	int ret;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -ENODEV;

	core = devm_kzalloc(dev, sizeof(*core), GFP_KERNEL);
	if (!core)
		return -ENOMEM;

	core->dwc.dev = dev;
	probe_data.dwc = &core->dwc;
	probe_data.res = res;
	probe_data.properties = DWC3_DEFAULT_PROPERTIES;
	probe_data.ignore_clocks_and_resets = true;
	probe_data.skip_core_init_mode = true;

	ret = dwc3_core_probe(&probe_data);
	if (ret) {
		dev_err(dev, "dwc3_core_probe failed: %d\n", ret);
		return ret;
	}

	dwc3_xring_apply_core_quirks(&core->dwc);
	dwc3_set_prtcap(&core->dwc, DWC3_GCTL_PRTCAP_DEVICE, true);

	ret = dwc3_gadget_init(&core->dwc);
	if (ret) {
		dev_err(dev, "dwc3_gadget_init failed: %d\n", ret);
		dwc3_core_remove(&core->dwc);
		return ret;
	}

	dev_info(dev, "DWC3 core online: GSNPSID=0x%08x GCTL=0x%08x GUCTL1=0x%08x GUSB2PHYCFG=0x%08x DCTL=0x%08x DSTS=0x%08x\n",
		 dwc3_readl(&core->dwc, DWC3_GSNPSID),
		 dwc3_readl(&core->dwc, DWC3_GCTL),
		 dwc3_readl(&core->dwc, DWC3_GUCTL1),
		 dwc3_readl(&core->dwc, DWC3_GUSB2PHYCFG(0)),
		 dwc3_readl(&core->dwc, DWC3_DCTL),
		 dwc3_readl(&core->dwc, DWC3_DSTS));

	return 0;
}

static void dwc3_xring_core_remove(struct platform_device *pdev)
{
	struct dwc3 *dwc = platform_get_drvdata(pdev);

	if (dwc) {
		dwc3_gadget_exit(dwc);
		dwc3_core_remove(dwc);
	}
}

static struct platform_driver dwc3_xring_core_driver = {
	.probe = dwc3_xring_core_probe,
	.remove = dwc3_xring_core_remove,
	.driver = {
		.name = "dwc3-xring-core",
	},
};

/* ---- XRING O1 USB subsystem wrapper ---- */

static void __iomem *dwc3_xring_ioremap_byname(struct platform_device *pdev,
					       const char *name)
{
	struct resource *res;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
	if (!res)
		return NULL;

	return devm_ioremap(&pdev->dev, res->start, resource_size(res));
}

static int dwc3_xring_exit_bus_idle(struct dwc3_xring *xr)
{
	u32 reg, val;
	int ret;

	reg = readl(xr->hss1actrl + LPIS_ACTRL_HSS1_BUS_PDOM_IDLE);
	if (!(reg & HSS1_BUS_USB_IDLE_BIT))
		return 0;

	writel(BMBW(HSS1_BUS_USB_IDLEREQ_SHIFT),
	       xr->hss1actrl + LPIS_ACTRL_HSS1_BUS_PDOM_REQ);
	ret = read_poll_timeout(readl, val, !(val & HSS1_BUS_USB_IDLE_STATUS),
				10, 1000, false,
				xr->hss1actrl + LPIS_ACTRL_HSS1_BUS_PDOM_IDLE);
	if (ret)
		dev_err(xr->dev, "HSS1 USB bus idle exit timeout (idle=0x%08x)\n", val);
	return ret;
}

static int dwc3_xring_combophy_rom_init(struct dwc3_xring *xr)
{
	u32 val;
	int ret;

	/* Flip invert bit matching xr-usb-combophy.c PHY_FLIP_INVERT */
	val = readl(xr->usbsctrl + USB_TYPEC_FLIP_INVERT);
	val = (val & ~1U) | 1U;
	writel(val, xr->usbsctrl + USB_TYPEC_FLIP_INVERT);

	/* Wait for ComboPHY power enable */
	ret = read_poll_timeout(readl, val,
				(val & USB_PHY0_PCS_PWR_EN_MASK) == USB_PHY0_PCS_PWR_EN_MASK,
				50, 3000, false,
				xr->usbsctrl + USB_PHY0_PCS_PWR_EN);
	if (ret) {
		dev_err(xr->dev, "ComboPHY PCS_PWR_EN timeout (val=0x%x)\n", val);
		return ret;
	}

	/* Set ComboPHY power stable */
	val = readl(xr->usbsctrl + USB_PHY0_PCS_PWR_STABLE);
	val |= USB_PHY0_PCS_PWR_STABLE_MASK;
	writel(val, xr->usbsctrl + USB_PHY0_PCS_PWR_STABLE);
	usleep_range(50, 100);

	/* Lane0 power present & APB0 IF mode */
	val = readl(xr->usbsctrl + USB_PHY_LANE0_POWER_PRESENT);
	val |= BIT(0);
	writel(val, xr->usbsctrl + USB_PHY_LANE0_POWER_PRESENT);

	val = readl(xr->usbsctrl + USB_PHY0_APB0_IF_MODE);
	val = (val & ~3U) | BIT(0);
	writel(val, xr->usbsctrl + USB_PHY0_APB0_IF_MODE);

	/* Release ComboPHY in ROM mode (no 184KB SRAM firmware upload required) */
	val = readl(xr->usbsctrl + USB_PHY_SRAM_EXT_DONE_BYPASS_MODE);
	val = (val & ~USB_SRAM_BYPASS_MASK) | USB_SRAM_BYPASS_ROM_VAL;
	writel(val, xr->usbsctrl + USB_PHY_SRAM_EXT_DONE_BYPASS_MODE);

	writel(BIT(0), xr->usbsctrl + USB_IP_RST_COMBOPHY_REG_W1C);

	val = readl(xr->tca + TCA_CTRLSSYNC_CFG1);
	val |= TCA_XA_TIMEOUT_VAL_MASK;
	writel(val, xr->tca + TCA_CTRLSSYNC_CFG1);

	return 0;
}

static int dwc3_xring_tca_usb_mode(struct dwc3_xring *xr)
{
	u32 val;
	int ret;

	/* Wait for UPCS PHY status init done (not both bits stuck high) */
	ret = read_poll_timeout(readl, val,
				(val & TCA_UPCS_PHY_STATUS) != TCA_UPCS_PHY_STATUS,
				1000, 30000, false,
				xr->tca + TCA_PSTATE_0);
	if (ret) {
		dev_err(xr->dev, "TCA PSTATE_0 init timeout (val=0x%08x)\n", val);
		return ret;
	}

	/* Enable TCA ACK/TIMEOUT events and wait for NC mode transition */
	val = readl(xr->tca + TCA_INTR_EN);
	val |= TCA_EVT_STATUS;
	writel(val, xr->tca + TCA_INTR_EN);

	ret = read_poll_timeout(readl, val, (val & TCA_EVT_STATUS),
				1000, 500000, false,
				xr->tca + TCA_INTR_STS);
	if (ret || (val & TCA_XA_TIMEOUT_EVT)) {
		dev_err(xr->dev, "TCA NC mode failed (ret=%d sts=0x%x)\n", ret, val);
		if (val & TCA_XA_TIMEOUT_EVT)
			writel(TCA_XA_TIMEOUT_EVT, xr->tca + TCA_INTR_STS);
		return -ETIMEDOUT;
	}
	writel(TCA_XA_ACK_EVT, xr->tca + TCA_INTR_STS);

	/* Disable DPAlt for pure USB mode */
	val = readl(xr->tca + TCA_CTRLSSYNC_DBG2);
	val |= TCA_DPALT_DIS_CTRL_VAL | TCA_DPALT_DIS_CTRL_EN;
	writel(val, xr->tca + TCA_CTRLSSYNC_DBG2);

	/* Toggle TCA to USB_MODE */
	val = readl(xr->tca + TCA_TCPC);
	val = (val & ~0x1fU) | TCA_TCPC_USB_MODE | TCA_TCPC_VALID;
	writel(val, xr->tca + TCA_TCPC);

	ret = read_poll_timeout(readl, val, (val & TCA_EVT_STATUS),
				1000, 500000, false,
				xr->tca + TCA_INTR_STS);
	if (ret || (val & TCA_XA_TIMEOUT_EVT)) {
		dev_err(xr->dev, "TCA USB_MODE failed (ret=%d sts=0x%x)\n", ret, val);
		if (val & TCA_XA_TIMEOUT_EVT)
			writel(TCA_XA_TIMEOUT_EVT, xr->tca + TCA_INTR_STS);
		return -ETIMEDOUT;
	}
	writel(TCA_XA_ACK_EVT, xr->tca + TCA_INTR_STS);

	dev_info(xr->dev, "ComboPHY ROM + TCA USB_MODE ready (pstate0=0x%08x)\n",
		 readl(xr->tca + TCA_PSTATE_0));
	return 0;
}

static int dwc3_xring_hw_init(struct dwc3_xring *xr)
{
	u32 reg;
	int ret;

	/* 1. Release HSS1 USB APB/SCTRL/VCC/TPC resets */
	writel(HSS1_USBSYS_APB_N_MASK | HSS1_RST_USB_SCTRL_APB_N |
	       HSS1_RST_USB_VCC_N | HSS1_RST_USBCTRL_TPC_N,
	       xr->hss1crg + HSS1_CRG_RST0_W1S);
	usleep_range(20, 40);

	/* 2. Exit HSS1 USB bus idle */
	ret = dwc3_xring_exit_bus_idle(xr);
	if (ret)
		return ret;

	/* 3. Clear any PHY powerdown / IDDQ bits */
	reg = readl(xr->usbsctrl + USB_TEST_IDDQ);
	reg &= ~USB_TEST_IDDQ_BIT;
	writel(reg, xr->usbsctrl + USB_TEST_IDDQ);

	reg = readl(xr->usbsctrl + USB_PHY_TEST_MODE);
	reg &= ~USB_PHY_TEST_POWERDOWN_BIT;
	writel(reg, xr->usbsctrl + USB_PHY_TEST_MODE);

	/* 4. Hold DWC3 controller in reset while bringing up PHYs */
	writel(BIT(0), xr->usbsctrl + USB_IP_RST_CTRL_REG_N_W1C);
	usleep_range(20, 50);

	/* 5. Enable eUSB2 HS PHY (PTN3222 repeater is already released & tuned) */
	reg = readl(xr->usbsctrl + USB_PHY_CFG_PLL_CPBIAS_CNTRL);
	reg &= ~USB_PHY_CFG_PLL_CPBIAS_MASK;
	writel(reg, xr->usbsctrl + USB_PHY_CFG_PLL_CPBIAS_CNTRL);

	writel(BIT(0), xr->usbsctrl + USB_IP_RST_EUSB_REG_W1C);
	reg = readl(xr->usbsctrl + USB_EUSB_SOFT_ENABLE);
	reg |= USB_EUSB_SOFT_ENABLE_BIT;
	writel(reg, xr->usbsctrl + USB_EUSB_SOFT_ENABLE);
	usleep_range(100, 200);

	/* 6. Release ComboPHY in ROM mode (ASIC sequence, no FPGA bypass!) */
	ret = dwc3_xring_combophy_rom_init(xr);
	if (ret)
		return ret;

	/* 7. Force VBUS valid via CC override and release DWC3 controller */
	reg = readl(xr->usbsctrl + USB_VBUS_VALID_CC_SEL);
	reg &= ~USB_VBUS_VALID_SEL_BIT;
	reg |= USB_VBUS_VALID_CC_BIT;
	writel(reg, xr->usbsctrl + USB_VBUS_VALID_CC_SEL);

	writel(BIT(0), xr->usbsctrl + USB_IP_RST_CTRL_REG_N_W1S);
	usleep_range(100, 200);

	/* 8. Toggle ComboPHY TCA into USB_MODE so PIPE3 clock & status settle */
	ret = dwc3_xring_tca_usb_mode(xr);
	if (ret)
		return ret;

	/* Mask AP USB IRQ while core probes (unmasked once gadget is ready) */
	reg = readl(xr->usbsctrl + USB_INTR_MASK);
	reg |= USB_INTR_ACPU_MASK;
	writel(reg, xr->usbsctrl + USB_INTR_MASK);

	return 0;
}

static int dwc3_xring_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *dwc3_np, *rptr_np;
	struct platform_device_info pdevinfo = {};
	struct resource res[2] = {};
	struct dwc3_xring *xr;
	int irq, ret;
	u32 reg;

	/* Wait for PTN3222 eUSB2 repeater on dw_i2c12 if present in DT */
	rptr_np = of_find_compatible_node(NULL, NULL, "usb-repeater,PTN3222");
	if (rptr_np) {
		bool avail = of_device_is_available(rptr_np);
		of_node_put(rptr_np);
		if (avail && !atomic_read(&xr_ptn3222_ready))
			return -EPROBE_DEFER;
	}

	xr = devm_kzalloc(dev, sizeof(*xr), GFP_KERNEL);
	if (!xr)
		return -ENOMEM;

	xr->dev = dev;
	xr->usbsctrl = dwc3_xring_ioremap_byname(pdev, "usbsctrl");
	xr->hss1actrl = dwc3_xring_ioremap_byname(pdev, "hss1actrl");
	xr->hss1crg = dwc3_xring_ioremap_byname(pdev, "hss1crg");
	xr->tca = devm_ioremap(dev, XR_USB_TCA_PHYS, XR_USB_TCA_SIZE);
	if (!xr->usbsctrl || !xr->hss1actrl || !xr->hss1crg || !xr->tca) {
		dev_err(dev, "failed to map USB subsystem registers\n");
		return -ENOMEM;
	}

	xr->num_clks = devm_clk_bulk_get_all(dev, &xr->clks);
	if (xr->num_clks < 0)
		return dev_err_probe(dev, xr->num_clks, "failed to get USB clocks\n");

	ret = clk_bulk_prepare_enable(xr->num_clks, xr->clks);
	if (ret) {
		dev_err(dev, "failed to enable %d USB clocks: %d\n", xr->num_clks, ret);
		return ret;
	}

	ret = dwc3_xring_hw_init(xr);
	if (ret)
		goto err_clk;

	dwc3_np = of_get_compatible_child(dev->of_node, "xring,snps,dwc3");
	if (!dwc3_np) {
		dev_err(dev, "missing xring,snps,dwc3 child node\n");
		ret = -ENODEV;
		goto err_clk;
	}

	ret = of_address_to_resource(dwc3_np, 0, &res[0]);
	irq = of_irq_get(dwc3_np, 0);
	of_node_put(dwc3_np);
	if (ret || irq <= 0) {
		dev_err(dev, "failed to get dwc3 core mem/irq (ret=%d irq=%d)\n", ret, irq);
		ret = ret ? ret : (irq ? irq : -ENODEV);
		goto err_clk;
	}

	res[1].start = irq;
	res[1].end = irq;
	res[1].flags = IORESOURCE_IRQ | IRQ_TYPE_LEVEL_HIGH;
	res[1].name = "peripheral";

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(64));
	if (ret)
		dev_warn(dev, "64-bit DMA mask failed (%d), continuing\n", ret);

	pdevinfo.parent = dev;
	pdevinfo.name = "dwc3-xring-core";
	pdevinfo.id = PLATFORM_DEVID_NONE;
	pdevinfo.res = res;
	pdevinfo.num_res = ARRAY_SIZE(res);
	pdevinfo.dma_mask = DMA_BIT_MASK(64);
	pdevinfo.properties = dwc3_xring_core_props;

	platform_set_drvdata(pdev, xr);

	xr->core_pdev = platform_device_register_full(&pdevinfo);
	if (IS_ERR(xr->core_pdev)) {
		ret = PTR_ERR(xr->core_pdev);
		xr->core_pdev = NULL;
		dev_err(dev, "failed to register dwc3-xring-core: %d\n", ret);
		goto err_clk;
	}

	/* Unmask AP USB interrupt now that DWC3 gadget is initialized */
	reg = readl(xr->usbsctrl + USB_INTR_MASK);
	reg &= ~USB_INTR_ACPU_MASK;
	writel(reg, xr->usbsctrl + USB_INTR_MASK);

	dev_info(dev, "XRING O1 USB 2.0 HS gadget ready (%d clks, irq=%d, intr_mask=0x%x)\n",
		 xr->num_clks, irq, readl(xr->usbsctrl + USB_INTR_MASK));
	return 0;

err_clk:
	clk_bulk_disable_unprepare(xr->num_clks, xr->clks);
	return ret;
}

static void dwc3_xring_remove(struct platform_device *pdev)
{
	struct dwc3_xring *xr = platform_get_drvdata(pdev);

	if (xr->core_pdev)
		platform_device_unregister(xr->core_pdev);
	clk_bulk_disable_unprepare(xr->num_clks, xr->clks);
}

static const struct of_device_id dwc3_xring_of_match[] = {
	{ .compatible = "xring,o1,usb" },
	{}
};
MODULE_DEVICE_TABLE(of, dwc3_xring_of_match);

static struct platform_driver dwc3_xring_driver = {
	.probe = dwc3_xring_probe,
	.remove = dwc3_xring_remove,
	.driver = {
		.name = "dwc3-xring",
		.of_match_table = dwc3_xring_of_match,
	},
};

static int __init dwc3_xring_init(void)
{
	int ret;

	ret = i2c_add_driver(&xr_ptn3222_driver);
	if (ret)
		return ret;

	ret = platform_driver_register(&dwc3_xring_core_driver);
	if (ret) {
		i2c_del_driver(&xr_ptn3222_driver);
		return ret;
	}

	ret = platform_driver_register(&dwc3_xring_driver);
	if (ret) {
		platform_driver_unregister(&dwc3_xring_core_driver);
		i2c_del_driver(&xr_ptn3222_driver);
	}

	return ret;
}
module_init(dwc3_xring_init);

static void __exit dwc3_xring_exit(void)
{
	platform_driver_unregister(&dwc3_xring_driver);
	platform_driver_unregister(&dwc3_xring_core_driver);
	i2c_del_driver(&xr_ptn3222_driver);
}
module_exit(dwc3_xring_exit);

MODULE_DESCRIPTION("Xiaomi XRING O1 DWC3 USB 2.0 HS Gadget Glue + PTN3222");
MODULE_LICENSE("GPL");
