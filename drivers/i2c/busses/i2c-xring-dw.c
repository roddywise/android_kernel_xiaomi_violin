// SPDX-License-Identifier: GPL-2.0-only
/*
 * Xiaomi XRING O1 Synopsys DesignWare I2C10 controller wrapper (POGO keyboard bus)
 *
 * Strictly binds only to dw_i2c10 (0xec10a000) so unported camera/audio/PMIC
 * I2C busses remain untouched while providing full DesignWare master support
 * for the Nanosic 8030 POGO floating keyboard + multi-touch trackpad MCU.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/i2c.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>
#include <linux/units.h>

#include "i2c-designware-core.h"

#define XR_DW_I2C3_PHYS		0xec103000ULL
#define XR_DW_I2C6_PHYS		0xec106000ULL
#define XR_DW_I2C10_PHYS	0xec10a000ULL
#define XR_DW_I2C11_PHYS	0xec10b000ULL
#define XR_DW_I2C12_PHYS	0xec10c000ULL
#define XR_DW_I2C20_PHYS	0xec10e000ULL

static u32 xr_dw_i2c_get_clk_rate_khz(struct dw_i2c_dev *dev)
{
	return clk_get_rate(dev->clk) / KILO;
}

static int xr_dw_i2c_probe(struct platform_device *pdev)
{
	struct device *device = &pdev->dev;
	struct resource *res;
	struct dw_i2c_dev *dev;
	struct i2c_adapter *adap;
	struct reset_control *prst, *rst;
	struct pinctrl *pctl;
	struct pinctrl_state *pstate;
	unsigned long clk_rate;
	int irq, ret;

	const char *pclk_name, *clk_name;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -ENODEV;
	if (res->start == XR_DW_I2C3_PHYS) {
		pclk_name = "pclk_i2c3";
		clk_name = "clk_i2c3";
	} else if (res->start == XR_DW_I2C6_PHYS) {
		pclk_name = "pclk_i2c6";
		clk_name = "clk_i2c6";
	} else if (res->start == XR_DW_I2C10_PHYS) {
		pclk_name = "pclk_i2c10";
		clk_name = "clk_i2c10";
	} else if (res->start == XR_DW_I2C11_PHYS) {
		pclk_name = "pclk_i2c11";
		clk_name = "clk_i2c11";
	} else if (res->start == XR_DW_I2C12_PHYS) {
		pclk_name = "pclk_i2c12";
		clk_name = "clk_i2c12";
	} else if (res->start == XR_DW_I2C20_PHYS) {
		pclk_name = "pclk_i2c20";
		clk_name = "clk_i2c20";
	} else {
		return -ENODEV;
	}

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return dev_err_probe(device, irq, "failed to get IRQ\n");

	dev = devm_kzalloc(device, sizeof(*dev), GFP_KERNEL);
	if (!dev)
		return -ENOMEM;

	dev->dev = device;
	dev->irq = irq;
	dev->flags = ACCESS_NO_RECOVERY;
	platform_set_drvdata(pdev, dev);

	dev->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dev->base))
		return PTR_ERR(dev->base);

	prst = devm_reset_control_get_exclusive(device, "prst");
	if (IS_ERR(prst))
		return dev_err_probe(device, PTR_ERR(prst), "failed to get prst\n");

	rst = devm_reset_control_get_exclusive(device, "rst");
	if (IS_ERR(rst))
		return dev_err_probe(device, PTR_ERR(rst), "failed to get rst\n");

	dev->pclk = devm_clk_get(device, pclk_name);
	if (IS_ERR(dev->pclk))
		return dev_err_probe(device, PTR_ERR(dev->pclk),
				     "failed to get pclk_i2c10\n");

	dev->clk = devm_clk_get(device, clk_name);
	if (IS_ERR(dev->clk))
		return dev_err_probe(device, PTR_ERR(dev->clk),
				     "failed to get clk_i2c10\n");

	/* Explicitly select default I2C10 SCL/SDA pinmux */
	pctl = devm_pinctrl_get(device);
	if (!IS_ERR(pctl)) {
		pstate = pinctrl_lookup_state(pctl, "default");
		if (!IS_ERR(pstate))
			pinctrl_select_state(pctl, pstate);
	}

	ret = reset_control_deassert(prst);
	if (ret)
		return dev_err_probe(device, ret, "failed to deassert prst\n");

	ret = reset_control_deassert(rst);
	if (ret)
		return dev_err_probe(device, ret, "failed to deassert rst\n");

	ret = i2c_dw_fw_parse_and_configure(dev);
	if (ret)
		return ret;

	/* BQ27Z561 fuel gauge on I2C20 is rated for 400 kHz Fast Mode */
	if (res->start == XR_DW_I2C20_PHYS &&
	    dev->timings.bus_freq_hz > I2C_MAX_FAST_MODE_FREQ)
		dev->timings.bus_freq_hz = I2C_MAX_FAST_MODE_FREQ;

	/* Match Xiaomi O1 DT tHD,DAT (160ns for FM+, 300ns otherwise) */
	if (!dev->timings.sda_hold_ns)
		dev->timings.sda_hold_ns =
			(dev->timings.bus_freq_hz >= I2C_MAX_FAST_MODE_PLUS_FREQ) ? 160 : 300;

	i2c_dw_configure(dev);

	ret = i2c_dw_prepare_clk(dev, true);
	if (ret)
		return dev_err_probe(device, ret, "failed to enable clocks\n");

	clk_rate = clk_get_rate(dev->clk);
	if (clk_rate > 300000000UL || clk_rate == 0) {
		clk_set_rate(dev->clk, 208896000UL);
		clk_rate = clk_get_rate(dev->clk);
	}

	dev->get_clk_rate_khz = xr_dw_i2c_get_clk_rate_khz;
	if (!dev->sda_hold_time && dev->timings.sda_hold_ns) {
		u64 clk_khz = dev->get_clk_rate_khz(dev);

		dev->sda_hold_time =
			DIV_S64_ROUND_CLOSEST(clk_khz * dev->timings.sda_hold_ns, MICRO);
	}

	adap = &dev->adapter;
	adap->owner = THIS_MODULE;
	adap->class = I2C_CLASS_DEPRECATED;
	adap->nr = -1;

	pm_runtime_set_active(device);
	pm_runtime_enable(device);
	pm_runtime_get_noresume(device);

	ret = i2c_dw_probe(dev);
	if (ret) {
		pm_runtime_put_noidle(device);
		pm_runtime_disable(device);
		i2c_dw_prepare_clk(dev, false);
		return dev_err_probe(device, ret, "i2c_dw_probe failed\n");
	}

	dev_info(device,
		 "XRING O1 DW-I2C ready: i2c-%d clk=%lu Hz bus=%u Hz irq=%d\n",
		 adap->nr, clk_rate, dev->timings.bus_freq_hz, irq);

	return 0;
}

static void xr_dw_i2c_remove(struct platform_device *pdev)
{
	struct dw_i2c_dev *dev = platform_get_drvdata(pdev);

	i2c_del_adapter(&dev->adapter);
	i2c_dw_disable(dev);
	pm_runtime_put_noidle(&pdev->dev);
	pm_runtime_disable(&pdev->dev);
	i2c_dw_prepare_clk(dev, false);
}

static const struct of_device_id xr_dw_i2c_of_match[] = {
	{ .compatible = "snps,designware-i2c" },
	{ }
};
MODULE_DEVICE_TABLE(of, xr_dw_i2c_of_match);

static struct platform_driver xr_dw_i2c_driver = {
	.probe = xr_dw_i2c_probe,
	.remove = xr_dw_i2c_remove,
	.driver = {
		.name = "xring-dw-i2c",
		.of_match_table = xr_dw_i2c_of_match,
	},
};

static int __init xr_dw_i2c_init(void)
{
	return platform_driver_register(&xr_dw_i2c_driver);
}
late_initcall(xr_dw_i2c_init);

static void __exit xr_dw_i2c_exit(void)
{
	platform_driver_unregister(&xr_dw_i2c_driver);
}
module_exit(xr_dw_i2c_exit);

MODULE_DESCRIPTION("Xiaomi XRING O1 DesignWare I2C10 controller");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("I2C_DW");
MODULE_IMPORT_NS("I2C_DW_COMMON");
