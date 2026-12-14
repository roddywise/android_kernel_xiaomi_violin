// SPDX-License-Identifier: GPL-2.0-only
/*
 * Xiaomi XRING O1 MT6639 (Wi-Fi 7 + Bluetooth 5.4) & MT6376 PMIC power/reset helper
 *
 * Matches Xiaomi connv3_core.c + btmtk_proj_sp.c + f1_pmic.c exact cold-boot order:
 *   1. wifi ("xring,f1-wifi") & bt ("mediatek,bt") probe early, leaving WF_RST/BT_RST=0,
 *      pulsing PowerOffBLE wake (GPIO_084), and setting UART3_4 pins to init (pull-down).
 *   2. After dwuart3 probes (device_initcall_sync), connv3 ("xring,f1-connv3") runs:
 *      a) pre_power_on BEFORE PMIC_EN=1:
 *         - UART3_4 TXD/CTS/RTS -> UART3_4 (keep RXD pull-down for MT6639 boot strapping!)
 *         - BT_RST (GPIO_114) = HIGH, WF_RST (GPIO_113) = HIGH
 *      b) MT6376 PMIC_EN=1:
 *         - UART1_4 pre-high -> 30ms -> PMIC_EN (GPIO_115) = HIGH -> 20ms
 *         - FAULTB enable, UART1_4 default
 *      c) Post-PMIC:
 *         - 100ms delay -> UART3_4 RXD -> UART3_4 (pull-up)
 *         - Enable XR_CLK_32K_O2 (PMIC SPMI 0x1001 bit 0)
 */

#define pr_fmt(fmt) "xring-mt6639-pwr: " fmt

#include <linux/atomic.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <soc/xring/xr_mt6639_pwr.h>
#include <soc/xring/xr_spmi.h>

#define XR_PERI_IOM_PHYS	0xec130000ULL
#define XR_PERIR_IOC_PHYS	0xec139000ULL
#define XR_PCTRL_UART3_DBG_PHYS	0xec0030c0ULL
#define XR_PMIC_32K_REG		0x1001U

static atomic_t xr_mt6639_pmic_on = ATOMIC_INIT(0);
static atomic_t xr_mt6639_wifi_on = ATOMIC_INIT(0);

static struct device *xr_wifi_dev;
static struct pinctrl *xr_wifi_pct;
static struct device *xr_bt_dev;
static struct pinctrl *xr_bt_pct;

bool xring_mt6639_pmic_ready(void)
{
	return atomic_read(&xr_mt6639_pmic_on) != 0;
}
EXPORT_SYMBOL_GPL(xring_mt6639_pmic_ready);

bool xring_mt6639_wifi_ready(void)
{
	return atomic_read(&xr_mt6639_wifi_on) != 0;
}
EXPORT_SYMBOL_GPL(xring_mt6639_wifi_ready);

static int xr_select_pinctrl(struct device *dev, struct pinctrl *pct, const char *name)
{
	struct pinctrl_state *st;
	int ret;

	st = pinctrl_lookup_state(pct, name);
	if (IS_ERR(st)) {
		dev_warn(dev, "pinctrl state %s not found (%ld)\n", name, PTR_ERR(st));
		return PTR_ERR(st);
	}
	ret = pinctrl_select_state(pct, st);
	if (ret)
		dev_err(dev, "pinctrl select %s failed: %d\n", name, ret);
	return ret;
}

static void xr_dump_uart3_hw(struct device *dev, const char *tag)
{
	void __iomem *iom, *ioc, *pctrl;
	u8 pmic_32k = 0xff;
	int e32k;

	iom = ioremap(XR_PERI_IOM_PHYS, 0x1000);
	ioc = ioremap(XR_PERIR_IOC_PHYS, 0x1000);
	pctrl = ioremap(XR_PCTRL_UART3_DBG_PHYS, 0x10);
	e32k = xr_spmi_read_pmic_byte(XR_PMIC_32K_REG, &pmic_32k);

	if (iom && ioc && pctrl) {
		dev_info(dev, "%s: UART3_4 mux=[%08x %08x %08x %08x] cfg=[%08x %08x %08x %08x] pctrl_u3=%08x pmic_32k=0x%02x(e=%d)\n",
			 tag,
			 readl(iom + 264), readl(iom + 268),
			 readl(iom + 272), readl(iom + 276),
			 readl(ioc + 156), readl(ioc + 160),
			 readl(ioc + 164), readl(ioc + 168),
			 readl(pctrl), pmic_32k, e32k);
	}
	if (pctrl)
		iounmap(pctrl);
	if (ioc)
		iounmap(ioc);
	if (iom)
		iounmap(iom);
}

/* ---------------- 1. wifi (MT6639 WF_RST = GPIO_113) ---------------- */

struct xr_wifi_pwr_priv {
	struct pinctrl *pct;
	int rst_state;
};

static ssize_t wf_rst_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct xr_wifi_pwr_priv *priv = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", priv->rst_state);
}

static ssize_t wf_rst_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct xr_wifi_pwr_priv *priv = dev_get_drvdata(dev);
	unsigned long val;
	int ret;

	ret = kstrtoul(buf, 0, &val);
	if (ret)
		return ret;

	ret = xr_select_pinctrl(dev, priv->pct, val ? "wf_rst_on" : "wf_rst_off");
	if (ret)
		return ret;
	priv->rst_state = !!val;
	dev_info(dev, "wf_rst -> %d\n", priv->rst_state);
	return count;
}
static DEVICE_ATTR_RW(wf_rst);

static int xr_wifi_pwr_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct xr_wifi_pwr_priv *priv;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->pct = devm_pinctrl_get(dev);
	if (IS_ERR(priv->pct))
		return dev_err_probe(dev, PTR_ERR(priv->pct), "devm_pinctrl_get failed\n");

	xr_select_pinctrl(dev, priv->pct, "wf_rst_off");
	priv->rst_state = 0;

	platform_set_drvdata(pdev, priv);
	device_create_file(dev, &dev_attr_wf_rst);

	xr_wifi_dev = dev;
	xr_wifi_pct = priv->pct;
	dev_info(dev, "MT6639 Wi-Fi pinctrl ready (waiting for connv3 pre_power_on)\n");
	return 0;
}

static const struct of_device_id xr_wifi_pwr_of_match[] = {
	{ .compatible = "xring,f1-wifi" },
	{ }
};

static struct platform_driver xr_wifi_pwr_driver = {
	.probe = xr_wifi_pwr_probe,
	.driver = {
		.name = "xring-wifi-pwr",
		.of_match_table = xr_wifi_pwr_of_match,
	},
};

/* ---------------- 2. bt (MT6639 BT_RST = GPIO_114 + UART3_4 pinmux) ---------------- */

struct xr_bt_pwr_priv {
	struct pinctrl *pct;
	int rst_state;
};

static ssize_t bt_rst_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct xr_bt_pwr_priv *priv = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", priv->rst_state);
}

static int xr_bt_pre_power_on(struct device *dev, struct pinctrl *pct)
{
	int ret;

	xr_select_pinctrl(dev, pct, "uart3_4_txd_default");
	xr_select_pinctrl(dev, pct, "uart3_4_cts_default");
	xr_select_pinctrl(dev, pct, "uart3_4_rts_default");
	ret = xr_select_pinctrl(dev, pct, "bt_rst_on");
	return ret;
}

static int xr_bt_power_on_seq(struct device *dev, struct xr_bt_pwr_priv *priv)
{
	int ret;

	xr_select_pinctrl(dev, priv->pct, "bt_rst_off");
	msleep(50);
	xr_select_pinctrl(dev, priv->pct, "uart3_4_txd_init");
	xr_select_pinctrl(dev, priv->pct, "uart3_4_rxd_init");
	xr_select_pinctrl(dev, priv->pct, "uart3_4_cts_init");
	xr_select_pinctrl(dev, priv->pct, "uart3_4_rts_init");
	msleep(20);

	ret = xr_bt_pre_power_on(dev, priv->pct);
	if (ret)
		return ret;
	msleep(100);

	xr_select_pinctrl(dev, priv->pct, "uart3_4_rxd_default");
	priv->rst_state = 1;
	xr_dump_uart3_hw(dev, "bt_rst_seq");
	return 0;
}

static ssize_t bt_rst_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct xr_bt_pwr_priv *priv = dev_get_drvdata(dev);
	unsigned long val;
	int ret;

	ret = kstrtoul(buf, 0, &val);
	if (ret)
		return ret;

	if (val == 2) {
		ret = xr_bt_power_on_seq(dev, priv);
		if (ret)
			return ret;
		dev_info(dev, "bt_rst -> full power-on sequence done\n");
		return count;
	}

	ret = xr_select_pinctrl(dev, priv->pct, val ? "bt_rst_on" : "bt_rst_off");
	if (ret)
		return ret;
	priv->rst_state = !!val;
	dev_info(dev, "bt_rst -> %d\n", priv->rst_state);
	return count;
}
static DEVICE_ATTR_RW(bt_rst);

static int xr_bt_pwr_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct xr_bt_pwr_priv *priv;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->pct = devm_pinctrl_get(dev);
	if (IS_ERR(priv->pct))
		return dev_err_probe(dev, PTR_ERR(priv->pct), "devm_pinctrl_get failed\n");

	/* Match btmtk_proj_sp.c probe init: leave PowerOffBLE, set GPIO init/PD */
	xr_select_pinctrl(dev, priv->pct, "bt-find-my-phone-high");
	usleep_range(5000, 5200);
	xr_select_pinctrl(dev, priv->pct, "bt-find-my-phone-low");

	xr_select_pinctrl(dev, priv->pct, "bt_rst_off");
	msleep(20);
	xr_select_pinctrl(dev, priv->pct, "uart3_4_txd_init");
	xr_select_pinctrl(dev, priv->pct, "uart3_4_rxd_init");
	xr_select_pinctrl(dev, priv->pct, "uart3_4_cts_init");
	xr_select_pinctrl(dev, priv->pct, "uart3_4_rts_init");
	priv->rst_state = 0;

	platform_set_drvdata(pdev, priv);
	device_create_file(dev, &dev_attr_bt_rst);

	xr_bt_dev = dev;
	xr_bt_pct = priv->pct;
	dev_info(dev, "MT6639 Bluetooth pinctrl initialized (waiting for connv3 pre_power_on)\n");
	return 0;
}

static const struct of_device_id xr_bt_pwr_of_match[] = {
	{ .compatible = "mediatek,bt" },
	{ }
};

static struct platform_driver xr_bt_pwr_driver = {
	.probe = xr_bt_pwr_probe,
	.driver = {
		.name = "xring-bt-pwr",
		.of_match_table = xr_bt_pwr_of_match,
	},
};

/* ---------------- 3. connv3 (MT6376 WCN PMIC + 32K_O2) ---------------- */

struct xr_connv3_priv {
	struct clk *clk_32k;
	struct pinctrl *pct;
	struct gpio_desc *faultb;
};

static int xr_connv3_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct xr_connv3_priv *priv;
	struct xr_wifi_pwr_priv *wpriv;
	struct xr_bt_pwr_priv *bpriv;
	u8 reg_before = 0xff, reg_after = 0xff;
	int ret, faultb_val = -1;

	if (!xr_wifi_pct || !xr_bt_pct)
		return -EPROBE_DEFER;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->clk_32k = devm_clk_get(dev, "clk_32k_o2");
	if (IS_ERR(priv->clk_32k))
		return dev_err_probe(dev, PTR_ERR(priv->clk_32k), "get clk_32k_o2 failed\n");

	priv->pct = devm_pinctrl_get(dev);
	if (IS_ERR(priv->pct))
		return dev_err_probe(dev, PTR_ERR(priv->pct), "devm_pinctrl_get failed\n");

	/* Match connv3_core.c opfunc_power_on_internal() cold-boot order:
	 * Step 1: Ensure PMIC_EN=0 and FAULTB=default initially.
	 */
	xr_select_pinctrl(dev, priv->pct, "connsys-pin-pmic-faultb-default");
	xr_select_pinctrl(dev, priv->pct, "connsys-pin-pmic-en-default");
	msleep(20);

	/* Step 2: Subdriver pre_power_on BEFORE PMIC_EN rises (BT_RST=1, WF_RST=1,
	 *         UART3_4 TXD/CTS/RTS=UART3_4, RXD kept pull-down for boot strap!)
	 */
	ret = xr_bt_pre_power_on(xr_bt_dev, xr_bt_pct);
	if (ret)
		return ret;
	ret = xr_select_pinctrl(xr_wifi_dev, xr_wifi_pct, "wf_rst_on");
	if (ret)
		return ret;
	bpriv = dev_get_drvdata(xr_bt_dev);
	if (bpriv)
		bpriv->rst_state = 1;
	wpriv = dev_get_drvdata(xr_wifi_dev);
	if (wpriv)
		wpriv->rst_state = 1;

	/* Step 3: f1_pmic.c PMIC_EN rising edge (UART1_4 pre -> 30ms -> PMIC_EN=1 -> 20ms) */
	xr_select_pinctrl(dev, priv->pct, "connsys-pin-uart-txd-pre");
	xr_select_pinctrl(dev, priv->pct, "connsys-pin-uart-rxd-pre");
	msleep(30);

	ret = xr_select_pinctrl(dev, priv->pct, "connsys-pin-pmic-en-set");
	if (ret)
		return ret;
	msleep(20);

	xr_select_pinctrl(dev, priv->pct, "connsys-pin-pmic-faultb-enable");
	xr_select_pinctrl(dev, priv->pct, "connsys-pin-uart-txd-default");
	xr_select_pinctrl(dev, priv->pct, "connsys-pin-uart-rxd-default");

	/* Step 4: btmtk_sp_pre_open: wait 100ms after PMIC_EN, then RXD -> UART3_4 + 32K_O2 ON */
	msleep(100);
	xr_select_pinctrl(xr_bt_dev, xr_bt_pct, "uart3_4_rxd_default");

	xr_spmi_read_pmic_byte(XR_PMIC_32K_REG, &reg_before);
	ret = clk_prepare_enable(priv->clk_32k);
	if (ret)
		return dev_err_probe(dev, ret, "enable clk_32k_o2 failed\n");
	xr_spmi_read_pmic_byte(XR_PMIC_32K_REG, &reg_after);

	priv->faultb = devm_gpiod_get_index_optional(dev, "pmic", 0, GPIOD_IN);
	if (!IS_ERR_OR_NULL(priv->faultb))
		faultb_val = gpiod_get_value_cansleep(priv->faultb);

	platform_set_drvdata(pdev, priv);
	atomic_set(&xr_mt6639_pmic_on, 1);
	atomic_set(&xr_mt6639_wifi_on, 1);

	dev_info(dev, "MT6376+MT6639 cold-boot ON (BT_RST/WF_RST pre-on -> PMIC_EN=1 -> RXD aux -> 32k_o2 0x%02x->0x%02x, faultb=%d)\n",
		 reg_before, reg_after, faultb_val);
	xr_dump_uart3_hw(dev, "cold_boot");
	return 0;
}

static const struct of_device_id xr_connv3_of_match[] = {
	{ .compatible = "xring,f1-connv3" },
	{ }
};

static struct platform_driver xr_connv3_driver = {
	.probe = xr_connv3_probe,
	.driver = {
		.name = "xring-connv3-pwr",
		.of_match_table = xr_connv3_of_match,
	},
};

static int __init xr_mt6639_subdrv_init(void)
{
	int ret;

	ret = platform_driver_register(&xr_wifi_pwr_driver);
	if (ret)
		return ret;
	return platform_driver_register(&xr_bt_pwr_driver);
}
subsys_initcall_sync(xr_mt6639_subdrv_init);

static int __init xr_mt6639_connv3_init(void)
{
	return platform_driver_register(&xr_connv3_driver);
}
device_initcall_sync(xr_mt6639_connv3_init);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Xiaomi XRING O1 MT6639/MT6376 WCN power and pinmux helper");
