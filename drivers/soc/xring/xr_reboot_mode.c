// SPDX-License-Identifier: GPL-2.0-only
/*
 * Xiaomi XRING O1 PMIC SPMI reboot-mode / panic-to-fastboot helper
 *
 * Writes bootloader / recovery / normal reboot reason directly to PMIC
 * register 0x1501 over the always-on LPIS SPMI controller (0xe0001000)
 * right before PSCI SYSTEM_RESET executes.
 */

#define pr_fmt(fmt) "xring-reboot-mode: " fmt

#include <linux/atomic.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/panic_notifier.h>
#include <linux/reboot.h>
#include <linux/string.h>

#define SPMI_CHANNEL_OFFSET		0x20
#define SPMI_APB_BURST0_DATA0		0x0180
#define SPMI_APB_BURST0_ENTRY		0x0190

#define SPMI_APB_CMD_EN			BIT(31)
#define SPMI_APB_TRANS_FAIL		BIT(30)
#define SPMI_APB_TRANS_DONE		BIT(29)
#define SPMI_APB_SLAVEID_SHIFT		24
#define SPMI_APB_SLAVE_ADDR_SHIFT	8

#define SPMI_CMD_EXT_WRITEL		0x30U
#define XRING_PMIC_SLAVE_ID		0x0fU
#define XRING_PMIC_REBOOT_REASON_REG	0x1501U

#define XRING_REBOOT_BOOTLOADER		0x01U
#define XRING_REBOOT_RECOVERY		0x02U
#define XRING_REBOOT_ADB		0x04U

static void __iomem *xr_spmi_base;
static u32 xr_spmi_channel = 1;
static atomic_t xr_in_panic = ATOMIC_INIT(0);

static int xr_spmi_write_pmic_byte(u16 addr, u8 val)
{
	u32 chnl_ofst = SPMI_CHANNEL_OFFSET * xr_spmi_channel;
	u32 cmd;
	u32 status;
	int timeout = 200;

	if (!xr_spmi_base)
		return -ENODEV;

	writel((u32)val, xr_spmi_base + chnl_ofst + SPMI_APB_BURST0_DATA0);

	cmd = SPMI_APB_CMD_EN |
	      ((XRING_PMIC_SLAVE_ID & 0xfU) << SPMI_APB_SLAVEID_SHIFT) |
	      ((addr & 0xffffU) << SPMI_APB_SLAVE_ADDR_SHIFT) |
	      SPMI_CMD_EXT_WRITEL;
	writel(cmd, xr_spmi_base + chnl_ofst + SPMI_APB_BURST0_ENTRY);

	do {
		status = readl(xr_spmi_base + chnl_ofst + SPMI_APB_BURST0_ENTRY);
		if (!(status & SPMI_APB_TRANS_FAIL) && !(status & SPMI_APB_TRANS_DONE)) {
			udelay(5);
		} else if (!(status & SPMI_APB_TRANS_FAIL) && (status & SPMI_APB_TRANS_DONE)) {
			status = readl(xr_spmi_base + chnl_ofst + SPMI_APB_BURST0_ENTRY);
			if (!(status & SPMI_APB_TRANS_FAIL) && !(status & SPMI_APB_TRANS_DONE))
				return 0;
			return -EIO;
		} else {
			return -EIO;
		}
	} while (--timeout);

	return -ETIMEDOUT;
}

static int xr_reboot_restart_handler(struct notifier_block *nb,
				     unsigned long mode, void *cmd)
{
	const char *reason = cmd;
	u8 val = XRING_REBOOT_ADB;
	int ret;

	if (atomic_read(&xr_in_panic)) {
		val = XRING_REBOOT_BOOTLOADER;
	} else if (reason) {
		if (!strncmp(reason, "bootloader", 10) ||
		    !strncmp(reason, "fastboot", 8))
			val = XRING_REBOOT_BOOTLOADER;
		else if (!strncmp(reason, "recovery", 8))
			val = XRING_REBOOT_RECOVERY;
	}

	ret = xr_spmi_write_pmic_byte(XRING_PMIC_REBOOT_REASON_REG, val);
	pr_emerg("set PMIC reboot reason 0x%02x (cmd=%s, panic=%d, ret=%d)\n",
		 val, reason ? reason : "NULL", atomic_read(&xr_in_panic), ret);

	return NOTIFY_DONE;
}

static int xr_reboot_panic_handler(struct notifier_block *nb,
				   unsigned long event, void *ptr)
{
	atomic_set(&xr_in_panic, 1);
	xr_spmi_write_pmic_byte(XRING_PMIC_REBOOT_REASON_REG,
				XRING_REBOOT_BOOTLOADER);
	return NOTIFY_DONE;
}

static struct notifier_block xr_reboot_restart_nb = {
	.notifier_call = xr_reboot_restart_handler,
	.priority = 150, /* run right before PSCI system reset (129) */
};

static struct notifier_block xr_reboot_panic_nb = {
	.notifier_call = xr_reboot_panic_handler,
	.priority = 150,
};

static int __init xr_reboot_mode_init(void)
{
	struct device_node *np;

	np = of_find_compatible_node(NULL, NULL, "xring,spmi-controller");
	if (!np)
		return 0;

	xr_spmi_base = of_iomap(np, 0);
	if (!xr_spmi_base) {
		of_node_put(np);
		pr_err("failed to map SPMI controller registers\n");
		return -ENOMEM;
	}

	of_property_read_u32(np, "spmi-channel", &xr_spmi_channel);
	of_node_put(np);

	register_restart_handler(&xr_reboot_restart_nb);
	atomic_notifier_chain_register(&panic_notifier_list, &xr_reboot_panic_nb);

	pr_info("armed SPMI PMIC reboot-mode on channel %u (panic->fastboot)\n",
		xr_spmi_channel);
	return 0;
}
postcore_initcall(xr_reboot_mode_init);
