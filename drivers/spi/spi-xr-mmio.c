// SPDX-License-Identifier: GPL-2.0-only
/*
 * Xiaomi XRING O1 DesignWare APB SSI (SPI_DMAC / dw_spi9) host driver
 * Uses mainline spi-dw-core in deterministic PIO polling mode.
 */

#include <linux/clk.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/reset.h>
#include <linux/spi/spi.h>
#include <soc/xring/xsp_ffa.h>

#include "spi-dw.h"

#define XR_SPI_DMAC_PHYS	0xe1507000ULL

struct xr_spi_mmio {
	struct dw_spi dws;
	struct clk *clk;
	struct clk *pclk;
	struct clk *clk_div;
	struct reset_control *rstc;
	struct reset_control *prstc;
};

static int xr_spi_mmio_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct xr_spi_mmio *xsm;
	struct dw_spi *dws;
	struct resource *mem;
	struct pinctrl *pinctrl;
	struct pinctrl_state *st;
	u32 num_cs = 1;
	int ret;

	mem = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!mem || mem->start != XR_SPI_DMAC_PHYS)
		return -ENODEV;

	if (!xrsp_ffa_is_ready())
		return -EPROBE_DEFER;

	xsm = devm_kzalloc(dev, sizeof(*xsm), GFP_KERNEL);
	if (!xsm)
		return -ENOMEM;

	dws = &xsm->dws;
	dws->regs = devm_ioremap_resource(dev, mem);
	if (IS_ERR(dws->regs))
		return PTR_ERR(dws->regs);

	dws->paddr = mem->start;
	/* Use mainline dw_spi polling mode for rock-solid wrapper-independent SPI9 I/O */
	dws->irq = IRQ_NOTCONNECTED;

	pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(pinctrl)) {
		ret = PTR_ERR(pinctrl);
		if (ret == -EPROBE_DEFER)
			return ret;
		dev_warn(dev, "pinctrl unavailable (%d), continuing\n", ret);
	} else {
		st = pinctrl_lookup_state(pinctrl, "default");
		if (!IS_ERR(st))
			pinctrl_select_state(pinctrl, st);
	}

	xsm->clk_div = devm_clk_get(dev, "clk_div");
	if (IS_ERR(xsm->clk_div))
		return dev_err_probe(dev, PTR_ERR(xsm->clk_div), "failed to get clk_div\n");

	xsm->clk = devm_clk_get(dev, "clk");
	if (IS_ERR(xsm->clk))
		return dev_err_probe(dev, PTR_ERR(xsm->clk), "failed to get clk\n");

	xsm->pclk = devm_clk_get(dev, "pclk");
	if (IS_ERR(xsm->pclk))
		return dev_err_probe(dev, PTR_ERR(xsm->pclk), "failed to get pclk\n");

	xsm->rstc = devm_reset_control_get_exclusive(dev, "rst");
	if (IS_ERR(xsm->rstc))
		return dev_err_probe(dev, PTR_ERR(xsm->rstc), "failed to get rst\n");

	xsm->prstc = devm_reset_control_get_exclusive(dev, "prst");
	if (IS_ERR(xsm->prstc))
		return dev_err_probe(dev, PTR_ERR(xsm->prstc), "failed to get prst\n");

	/* Set SPI_DMAC base clock = 491.52 MHz / 5 = 98.304 MHz (within crg-div 5..64) */
	ret = clk_set_rate(xsm->clk_div, 98304000);
	if (ret)
		dev_warn(dev, "clk_div set_rate failed (%d), using current rate\n", ret);

	ret = clk_prepare_enable(xsm->pclk);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable pclk\n");

	ret = clk_prepare_enable(xsm->clk);
	if (ret) {
		clk_disable_unprepare(xsm->pclk);
		return dev_err_probe(dev, ret, "failed to enable clk\n");
	}

	ret = reset_control_deassert(xsm->prstc);
	if (ret)
		dev_warn(dev, "prst deassert failed (%d)\n", ret);

	ret = reset_control_deassert(xsm->rstc);
	if (ret)
		dev_warn(dev, "rst deassert failed (%d)\n", ret);

	dws->bus_num = pdev->id;
	dws->max_freq = clk_get_rate(xsm->clk_div);
	if (!dws->max_freq)
		dws->max_freq = 98304000;

	if (device_property_read_u32(dev, "reg-io-width", &dws->reg_io_width))
		dws->reg_io_width = 4;

	if (device_property_read_u32(dev, "num-cs", &num_cs))
		num_cs = 1;
	dws->num_cs = num_cs;

	platform_set_drvdata(pdev, xsm);
	pm_runtime_set_active(dev);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		dev_warn(dev, "pm_runtime_enable failed (%d)\n", ret);
	ret = dw_spi_add_controller(dev, dws);
	if (ret) {
		clk_disable_unprepare(xsm->clk);
		clk_disable_unprepare(xsm->pclk);
		return dev_err_probe(dev, ret, "dw_spi_add_controller failed\n");
	}

	dev_info(dev, "XRING O1 SPI_DMAC ready at %pa (max_freq=%u Hz, PIO mode)\n",
		 &mem->start, dws->max_freq);
	return 0;
}

static void xr_spi_mmio_remove(struct platform_device *pdev)
{
	struct xr_spi_mmio *xsm = platform_get_drvdata(pdev);

	dw_spi_remove_controller(&xsm->dws);
	clk_disable_unprepare(xsm->clk);
	clk_disable_unprepare(xsm->pclk);
}

static const struct of_device_id xr_spi_mmio_of_match[] = {
	{ .compatible = "xring,dw-apb-ssi" },
	{ }
};
MODULE_DEVICE_TABLE(of, xr_spi_mmio_of_match);

static struct platform_driver xr_spi_mmio_driver = {
	.probe = xr_spi_mmio_probe,
	.remove = xr_spi_mmio_remove,
	.driver = {
		.name = "xring-dw-spi",
		.of_match_table = xr_spi_mmio_of_match,
	},
};
module_platform_driver(xr_spi_mmio_driver);

MODULE_DESCRIPTION("Xiaomi XRING O1 DesignWare SPI_DMAC Driver");
MODULE_LICENSE("GPL");
