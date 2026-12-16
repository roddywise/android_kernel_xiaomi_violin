// SPDX-License-Identifier: GPL-2.0-only
/*
 * Xiaomi XRING O1 PMIC Hardware Keys (Power / Vol+ / Vol-) & RTC Driver
 *
 * Uses the SPMI PMIC transport exported by xr_reboot_mode.c and the shared
 * SPMI controller GIC interrupt (spmi@E0001000) to provide:
 *   - Hardware Power, Volume Up, and Volume Down input events
 *   - Hardware persistent RTC (/dev/rtc0) backed by PMIC 32-bit counter
 */

#define pr_fmt(fmt) "xr-pmic-keys-rtc: " fmt

#include <linux/delay.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/rtc.h>
#include <soc/xring/xr_spmi.h>

/* PMIC RTC registers (slave 0x0f) */
#define PMIC_RTC_TIME_0			0x0228U
#define PMIC_SW_RELOAD_RTC_EN		0x0230U
#define PMIC_SW_RELOAD_RTC_CFG_0	0x0239U
#define PMIC_SW_RTC_CNT_EN		0x0244U
#define PMIC_RTC_CNT_EN_BIT		BIT(0)
#define PMIC_RTC_RELOAD_EN_BIT		BIT(0)

/* PMIC Level-1 & Level-2 interrupt registers (slave 0x0f) */
#define PMIC_LVL2_O1_RAW		0x1400U /* Power key */
#define PMIC_LVL2_O1_MASK		0x1402U
#define PMIC_LVL2_O1_STATUS		0x1403U

#define PMIC_LVL2_O2_RAW		0x1404U /* Volume keys */
#define PMIC_LVL2_O2_MASK		0x1406U
#define PMIC_LVL2_O2_STATUS		0x1407U

#define PMIC_LVL1_1_MASK		0x1440U /* groups 0..7 */
#define PMIC_LVL1_1_STATUS		0x1441U
#define PMIC_LVL1_2_MASK		0x1442U /* groups 8..15 */
#define PMIC_LVL1_2_STATUS		0x1443U

#define PMIC_PWRKEY_REL_BIT		BIT(0)
#define PMIC_PWRKEY_PRESS_BIT		BIT(1)
#define PMIC_PWRKEY_MASK_ALLOW		(PMIC_PWRKEY_REL_BIT | PMIC_PWRKEY_PRESS_BIT)

#define PMIC_VOLUP_REL_BIT		BIT(0)
#define PMIC_VOLUP_PRESS_BIT		BIT(1)
#define PMIC_VOLDOWN_REL_BIT		BIT(3)
#define PMIC_VOLDOWN_PRESS_BIT		BIT(4)
#define PMIC_VOLKEY_MASK_ALLOW		(PMIC_VOLUP_REL_BIT | PMIC_VOLUP_PRESS_BIT | \
					 PMIC_VOLDOWN_REL_BIT | PMIC_VOLDOWN_PRESS_BIT)

struct xr_pmic_ctx {
	struct device *dev;
	struct input_dev *input;
	struct rtc_device *rtc;
	struct mutex rtc_lock;
	int irq;
};

static int xr_pmic_read_u32(u16 base_reg, u32 *out)
{
	u8 b[4];
	int i, ret;

	for (i = 0; i < 4; i++) {
		ret = xr_spmi_read_pmic_byte(base_reg + i, &b[i]);
		if (ret)
			return ret;
	}
	*out = ((u32)b[0]) | ((u32)b[1] << 8) |
	       ((u32)b[2] << 16) | ((u32)b[3] << 24);
	return 0;
}

static int xr_pmic_write_u32(u16 base_reg, u32 val)
{
	int i, ret;

	for (i = 0; i < 4; i++) {
		ret = xr_spmi_write_pmic_byte(base_reg + i, (u8)((val >> (i * 8)) & 0xffU));
		if (ret)
			return ret;
	}
	return 0;
}

static int xr_pmic_rtc_read_time(struct device *dev, struct rtc_time *tm)
{
	struct xr_pmic_ctx *ctx = dev_get_drvdata(dev);
	u32 secs1 = 0, secs2 = 0;
	int tries = 3, ret;

	mutex_lock(&ctx->rtc_lock);
	do {
		ret = xr_pmic_read_u32(PMIC_RTC_TIME_0, &secs1);
		if (ret)
			break;
		ret = xr_pmic_read_u32(PMIC_RTC_TIME_0, &secs2);
		if (ret)
			break;
	} while (secs1 != secs2 && --tries > 0);
	mutex_unlock(&ctx->rtc_lock);

	if (ret)
		return ret;

	rtc_time64_to_tm(secs2, tm);
	return 0;
}

static int xr_pmic_rtc_set_time(struct device *dev, struct rtc_time *tm)
{
	struct xr_pmic_ctx *ctx = dev_get_drvdata(dev);
	time64_t t = rtc_tm_to_time64(tm);
	u32 secs;
	int ret;

	if (t < 0 || t > U32_MAX)
		return -EINVAL;
	secs = (u32)t;

	mutex_lock(&ctx->rtc_lock);
	ret = xr_pmic_write_u32(PMIC_SW_RELOAD_RTC_CFG_0, secs);
	if (!ret)
		ret = xr_spmi_write_pmic_byte(PMIC_SW_RELOAD_RTC_EN,
					      PMIC_RTC_RELOAD_EN_BIT);
	if (!ret)
		udelay(40);
	mutex_unlock(&ctx->rtc_lock);

	return ret;
}

static const struct rtc_class_ops xr_pmic_rtc_ops = {
	.read_time = xr_pmic_rtc_read_time,
	.set_time = xr_pmic_rtc_set_time,
};

static irqreturn_t xr_pmic_irq_thread(int irq, void *data)
{
	struct xr_pmic_ctx *ctx = data;
	u8 l1_1 = 0, l1_2 = 0, st = 0, dummy = 0;
	int loops = 8;
	bool handled = false;

	while (loops-- > 0) {
		if (xr_spmi_read_pmic_byte(PMIC_LVL1_1_STATUS, &l1_1))
			break;
		if (xr_spmi_read_pmic_byte(PMIC_LVL1_2_STATUS, &l1_2))
			l1_2 = 0;

		if (!l1_1 && !l1_2)
			break;

		/* Group 0: Power key */
		if (l1_1 & BIT(0)) {
			if (!xr_spmi_read_pmic_byte(PMIC_LVL2_O1_STATUS, &st) && st) {
				xr_spmi_write_pmic_byte(PMIC_LVL2_O1_RAW, st);
				xr_spmi_read_pmic_byte(PMIC_LVL2_O1_RAW, &dummy);

				/* Match stock priority quirk when both edges latch */
				if ((st & PMIC_PWRKEY_MASK_ALLOW) == PMIC_PWRKEY_MASK_ALLOW)
					st &= ~PMIC_PWRKEY_REL_BIT;

				if (st & PMIC_PWRKEY_PRESS_BIT) {
					pm_wakeup_event(ctx->dev, 1000);
					input_report_key(ctx->input, KEY_POWER, 1);
					input_sync(ctx->input);
					dev_dbg(ctx->dev, "KEY_POWER press\n");
				}
				if (st & PMIC_PWRKEY_REL_BIT) {
					pm_wakeup_event(ctx->dev, 1000);
					input_report_key(ctx->input, KEY_POWER, 0);
					input_sync(ctx->input);
					dev_dbg(ctx->dev, "KEY_POWER release\n");
				}
				handled = true;
			}
			l1_1 &= ~BIT(0);
		}

		/* Group 1: Volume Up / Volume Down */
		if (l1_1 & BIT(1)) {
			if (!xr_spmi_read_pmic_byte(PMIC_LVL2_O2_STATUS, &st) && st) {
				xr_spmi_write_pmic_byte(PMIC_LVL2_O2_RAW, st);
				xr_spmi_read_pmic_byte(PMIC_LVL2_O1_RAW, &dummy);

				if (st & PMIC_VOLUP_PRESS_BIT) {
					pm_wakeup_event(ctx->dev, 1000);
					input_report_key(ctx->input, KEY_VOLUMEUP, 1);
					dev_dbg(ctx->dev, "KEY_VOLUMEUP press\n");
				}
				if (st & PMIC_VOLUP_REL_BIT) {
					pm_wakeup_event(ctx->dev, 1000);
					input_report_key(ctx->input, KEY_VOLUMEUP, 0);
					dev_dbg(ctx->dev, "KEY_VOLUMEUP release\n");
				}
				if (st & PMIC_VOLDOWN_PRESS_BIT) {
					pm_wakeup_event(ctx->dev, 1000);
					input_report_key(ctx->input, KEY_VOLUMEDOWN, 1);
					dev_dbg(ctx->dev, "KEY_VOLUMEDOWN press\n");
				}
				if (st & PMIC_VOLDOWN_REL_BIT) {
					pm_wakeup_event(ctx->dev, 1000);
					input_report_key(ctx->input, KEY_VOLUMEDOWN, 0);
					dev_dbg(ctx->dev, "KEY_VOLUMEDOWN release\n");
				}
				input_sync(ctx->input);
				handled = true;
			}
			l1_1 &= ~BIT(1);
		}

		/* Mask any unexpected stray PMIC interrupt sources to prevent storms */
		if (l1_1) {
			u8 mask = 0xff;
			xr_spmi_read_pmic_byte(PMIC_LVL1_1_MASK, &mask);
			xr_spmi_write_pmic_byte(PMIC_LVL1_1_MASK, mask | l1_1);
			dev_warn_once(ctx->dev, "masked unexpected LVL1_1 IRQ bits 0x%02x\n", l1_1);
			handled = true;
		}
		if (l1_2) {
			u8 mask = 0xff;
			xr_spmi_read_pmic_byte(PMIC_LVL1_2_MASK, &mask);
			xr_spmi_write_pmic_byte(PMIC_LVL1_2_MASK, mask | l1_2);
			dev_warn_once(ctx->dev, "masked unexpected LVL1_2 IRQ bits 0x%02x\n", l1_2);
			handled = true;
		}
	}

	return handled ? IRQ_HANDLED : IRQ_NONE;
}

static int xr_pmic_keys_rtc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *spmi_np;
	struct xr_pmic_ctx *ctx;
	u8 cnt_en = 0, l1_m1 = 0, l1_m2 = 0;
	u32 rtc_secs = 0;
	int ret;

	spmi_np = of_find_compatible_node(NULL, NULL, "xring,spmi-controller");
	if (!spmi_np)
		return -ENODEV;

	ctx = devm_kzalloc(dev, sizeof(*ctx), GFP_KERNEL);
	if (!ctx) {
		of_node_put(spmi_np);
		return -ENOMEM;
	}
	ctx->dev = dev;
	mutex_init(&ctx->rtc_lock);
	platform_set_drvdata(pdev, ctx);

	/* 1. Enable & register PMIC Hardware RTC */
	ret = xr_spmi_read_pmic_byte(PMIC_SW_RTC_CNT_EN, &cnt_en);
	if (ret) {
		of_node_put(spmi_np);
		dev_err(dev, "SPMI PMIC read failed: %d\n", ret);
		return ret;
	}
	if (!(cnt_en & PMIC_RTC_CNT_EN_BIT)) {
		cnt_en |= PMIC_RTC_CNT_EN_BIT;
		xr_spmi_write_pmic_byte(PMIC_SW_RTC_CNT_EN, cnt_en);
	}
	xr_pmic_read_u32(PMIC_RTC_TIME_0, &rtc_secs);

	ctx->rtc = devm_rtc_allocate_device(dev);
	if (!IS_ERR(ctx->rtc)) {
		ctx->rtc->ops = &xr_pmic_rtc_ops;
		ctx->rtc->range_min = 0;
		ctx->rtc->range_max = U32_MAX;
		ret = devm_rtc_register_device(ctx->rtc);
		if (ret)
			dev_warn(dev, "RTC register failed: %d\n", ret);
		else
			dev_info(dev, "PMIC hardware RTC ready (secs=%u)\n", rtc_secs);
	}

	/* 2. Register input device for Power / Volume Up / Volume Down */
	ctx->input = devm_input_allocate_device(dev);
	if (!ctx->input) {
		of_node_put(spmi_np);
		return -ENOMEM;
	}
	ctx->input->name = "Xiaomi Pad 7S Pro PMIC Keys";
	ctx->input->phys = "spmi/pmic-keys";
	ctx->input->id.bustype = BUS_HOST;
	input_set_capability(ctx->input, EV_KEY, KEY_POWER);
	input_set_capability(ctx->input, EV_KEY, KEY_VOLUMEUP);
	input_set_capability(ctx->input, EV_KEY, KEY_VOLUMEDOWN);

	ret = input_register_device(ctx->input);
	if (ret) {
		of_node_put(spmi_np);
		dev_err(dev, "input_register_device failed: %d\n", ret);
		return ret;
	}

	/* 3. Mask everything except Power & Volume keys, clear pending, bind GIC IRQ */
	ctx->irq = of_irq_get(spmi_np, 0);
	of_node_put(spmi_np);
	if (ctx->irq <= 0) {
		dev_err(dev, "failed to get SPMI GIC IRQ: %d\n", ctx->irq);
		return ctx->irq ? ctx->irq : -ENODEV;
	}

	xr_spmi_read_pmic_byte(PMIC_LVL1_1_MASK, &l1_m1);
	xr_spmi_read_pmic_byte(PMIC_LVL1_2_MASK, &l1_m2);

	/* Mask all Level-1 sources while configuring Level-2 */
	xr_spmi_write_pmic_byte(PMIC_LVL1_1_MASK, 0xff);
	xr_spmi_write_pmic_byte(PMIC_LVL1_2_MASK, 0xff);

	/* Unmask only press+release for Power (O1) and Vol+/Vol- (O2) */
	xr_spmi_write_pmic_byte(PMIC_LVL2_O1_MASK, (u8)~PMIC_PWRKEY_MASK_ALLOW);
	xr_spmi_write_pmic_byte(PMIC_LVL2_O2_MASK, (u8)~PMIC_VOLKEY_MASK_ALLOW);

	/* Clear any stale latched key IRQs */
	xr_spmi_write_pmic_byte(PMIC_LVL2_O1_RAW, 0x0f);
	xr_spmi_write_pmic_byte(PMIC_LVL2_O2_RAW, 0x3f);

	device_init_wakeup(dev, true);

	ret = devm_request_threaded_irq(dev, ctx->irq, NULL, xr_pmic_irq_thread,
					IRQF_ONESHOT, "xr-pmic-keys", ctx);
	if (ret) {
		dev_err(dev, "request_threaded_irq(%d) failed: %d\n", ctx->irq, ret);
		return ret;
	}

	/* Unmask ONLY Level-1 groups 0 (Power) & 1 (Volume) */
	xr_spmi_write_pmic_byte(PMIC_LVL1_1_MASK, 0xfc);

	dev_info(dev,
		 "PMIC keys ready (KEY_POWER/VOLUMEUP/VOLUMEDOWN, irq=%d, prev_l1_mask=0x%02x/0x%02x)\n",
		 ctx->irq, l1_m1, l1_m2);
	return 0;
}

static struct platform_driver xr_pmic_keys_rtc_driver = {
	.probe = xr_pmic_keys_rtc_probe,
	.driver = {
		.name = "xr-pmic-keys-rtc",
	},
};

static struct platform_device *xr_pmic_pdev;

static int __init xr_pmic_keys_rtc_init(void)
{
	struct device_node *np;
	int ret;

	np = of_find_compatible_node(NULL, NULL, "xring,spmi-controller");
	if (!np)
		return 0;
	of_node_put(np);

	ret = platform_driver_register(&xr_pmic_keys_rtc_driver);
	if (ret)
		return ret;

	xr_pmic_pdev = platform_device_register_simple("xr-pmic-keys-rtc", -1, NULL, 0);
	if (IS_ERR(xr_pmic_pdev)) {
		ret = PTR_ERR(xr_pmic_pdev);
		xr_pmic_pdev = NULL;
		platform_driver_unregister(&xr_pmic_keys_rtc_driver);
		return ret;
	}
	return 0;
}
device_initcall(xr_pmic_keys_rtc_init);

MODULE_DESCRIPTION("Xiaomi XRING O1 PMIC Hardware Keys and RTC Driver");
MODULE_LICENSE("GPL");
