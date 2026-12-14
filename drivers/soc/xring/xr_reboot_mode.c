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
#include <linux/export.h>
#include <linux/spinlock.h>
#include <soc/xring/xr_spmi.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/panic_notifier.h>
#include <linux/platform_device.h>
#include <linux/pstore_ram.h>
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
#define SPMI_CMD_EXT_READL		0x38U
#define XRING_PMIC_SLAVE_ID		0x0fU
#define XRING_PMIC_REBOOT_REASON_REG	0x1501U
#define XRING_PMIC_REBOOT_SUBREASON_REG	0x1502U
#define XRING_PMIC_BOOTUP_KEYPOINT_REG	0x1503U
#define XRING_STAGE_ANDROID_BOOT_OK	250U

#define XR_PERI_CRG_PHYS		0xec001000ULL
#define XR_PCTRL_WDT_DEBUG_PHYS		0xec003004ULL
#define XR_DW_WDT0_PHYS			0xec00c000ULL
#define XR_DW_WDT0_CLK_MASK		0x03000000U
#define XR_DW_WDT0_RST_MASK		0x02800000U

#define XRING_REBOOT_BOOTLOADER		0x01U
#define XRING_REBOOT_RECOVERY		0x02U
#define XRING_REBOOT_ADB		0x04U

static void __iomem *xr_spmi_base;
static u32 xr_spmi_channel = 1;
static atomic_t xr_in_panic = ATOMIC_INIT(0);
static DEFINE_RAW_SPINLOCK(xr_spmi_lock);

int xr_spmi_write_pmic_byte(u16 addr, u8 val)
{
	unsigned long flags = 0;
	bool locked = false;
	int ret = -ETIMEDOUT;
	u32 chnl_ofst = SPMI_CHANNEL_OFFSET * xr_spmi_channel;
	u32 cmd;
	u32 status;
	int timeout = 200;

	if (!xr_spmi_base)
		return -ENODEV;

	if (!oops_in_progress && !atomic_read(&xr_in_panic)) {
		raw_spin_lock_irqsave(&xr_spmi_lock, flags);
		locked = true;
	}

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
				ret = 0;
			else
				ret = -EIO;
			break;
		} else {
			ret = -EIO;
			break;
		}
	} while (--timeout);

	if (locked)
		raw_spin_unlock_irqrestore(&xr_spmi_lock, flags);

	return ret;
}
EXPORT_SYMBOL_GPL(xr_spmi_write_pmic_byte);

int xr_spmi_read_pmic_byte(u16 addr, u8 *val)
{
	unsigned long flags = 0;
	bool locked = false;
	int ret = -ETIMEDOUT;
	u32 chnl_ofst = SPMI_CHANNEL_OFFSET * xr_spmi_channel;
	u32 cmd, status;
	int timeout = 200;

	if (!xr_spmi_base || !val)
		return -ENODEV;

	if (!oops_in_progress && !atomic_read(&xr_in_panic)) {
		raw_spin_lock_irqsave(&xr_spmi_lock, flags);
		locked = true;
	}

	cmd = SPMI_APB_CMD_EN |
	      ((XRING_PMIC_SLAVE_ID & 0xfU) << SPMI_APB_SLAVEID_SHIFT) |
	      ((addr & 0xffffU) << SPMI_APB_SLAVE_ADDR_SHIFT) |
	      SPMI_CMD_EXT_READL;
	writel(cmd, xr_spmi_base + chnl_ofst + SPMI_APB_BURST0_ENTRY);

	do {
		status = readl(xr_spmi_base + chnl_ofst + SPMI_APB_BURST0_ENTRY);
		if (!(status & SPMI_APB_TRANS_FAIL) && !(status & SPMI_APB_TRANS_DONE)) {
			udelay(5);
		} else if (!(status & SPMI_APB_TRANS_FAIL) && (status & SPMI_APB_TRANS_DONE)) {
			status = readl(xr_spmi_base + chnl_ofst + SPMI_APB_BURST0_ENTRY);
			if (!(status & SPMI_APB_TRANS_FAIL) && !(status & SPMI_APB_TRANS_DONE)) {
				*val = (u8)(readl(xr_spmi_base + chnl_ofst + SPMI_APB_BURST0_DATA0) & 0xffU);
				ret = 0;
			} else {
				ret = -EIO;
			}
			break;
		} else {
			ret = -EIO;
			break;
		}
	} while (--timeout);

	if (locked)
		raw_spin_unlock_irqrestore(&xr_spmi_lock, flags);

	return ret;
}

EXPORT_SYMBOL_GPL(xr_spmi_read_pmic_byte);

static void __init xr_disarm_boot_wdt(void)
{
	void __iomem *peri, *pctrl, *wdt;
	u32 clk_ro, rst_ro;

	peri = ioremap(XR_PERI_CRG_PHYS, 0x200);
	pctrl = ioremap(XR_PCTRL_WDT_DEBUG_PHYS, 0x4);
	wdt = ioremap(XR_DW_WDT0_PHYS, 0x20);
	if (!peri || !pctrl || !wdt) {
		pr_warn("dw_wdt disarm: ioremap failed\n");
		goto out;
	}

	clk_ro = readl(peri + 0x08);
	rst_ro = readl(peri + 0x108);
	if ((clk_ro & XR_DW_WDT0_CLK_MASK) == XR_DW_WDT0_CLK_MASK &&
	    (rst_ro & XR_DW_WDT0_RST_MASK) == XR_DW_WDT0_RST_MASK) {
		u32 cr = readl(wdt + 0x00);
		u32 torr = readl(wdt + 0x04);
		u32 ccvr = readl(wdt + 0x08);
		u32 stat = readl(wdt + 0x10);
		pr_info("AP dw_wdt@ec00c000 WAS RUNNING: CR=0x%x TORR=0x%x CCVR=0x%x STAT=0x%x -> disarming!\n",
			cr, torr, ccvr, stat);
	} else {
		pr_info("AP dw_wdt@ec00c000 state: clk_ro=0x%x rst_ro=0x%x -> ensuring disarmed\n",
			clk_ro, rst_ro);
	}

	/* Pause counter, assert reset, and gate clocks for PERI WDT0 */
	writel(0xffff0001U, pctrl);
	writel(XR_DW_WDT0_RST_MASK, peri + 0x104);
	writel(XR_DW_WDT0_CLK_MASK, peri + 0x04);
	pr_info("AP dw_wdt@ec00c000 disarmed (post clk_ro=0x%x rst_ro=0x%x)\n",
		readl(peri + 0x08), readl(peri + 0x108));

out:
	if (wdt)
		iounmap(wdt);
	if (pctrl)
		iounmap(pctrl);
	if (peri)
		iounmap(peri);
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

	{
		u8 r_reason = 0xff, r_sub = 0xff, r_kp = 0xff;
		int e1 = xr_spmi_read_pmic_byte(XRING_PMIC_REBOOT_REASON_REG, &r_reason);
		int e2 = xr_spmi_read_pmic_byte(XRING_PMIC_REBOOT_SUBREASON_REG, &r_sub);
		int e3 = xr_spmi_read_pmic_byte(XRING_PMIC_BOOTUP_KEYPOINT_REG, &r_kp);
		pr_info("PMIC last boot regs: reason=0x%02x(e=%d) sub=0x%02x(e=%d) keypoint=%u(e=%d)\n",
			r_reason, e1, r_sub, e2, r_kp, e3);
		/* Mark OS bootup complete so UEFI/LPMCU never treats Linux as bootup failure */
		xr_spmi_write_pmic_byte(XRING_PMIC_BOOTUP_KEYPOINT_REG, XRING_STAGE_ANDROID_BOOT_OK);
		xr_spmi_write_pmic_byte(XRING_PMIC_REBOOT_REASON_REG, 0x00);
	}
	xr_disarm_boot_wdt();

	pr_info("armed SPMI PMIC reboot-mode on channel %u (panic->fastboot, boot-wdt disarmed)\n",
		xr_spmi_channel);
	return 0;
}
postcore_initcall(xr_reboot_mode_init);

static int __init xr_ramoops_init(void)
{
	static struct ramoops_platform_data pdata = {
		.mem_address = 0xa0000000ULL,
		.mem_size = 0x100000UL,
		.record_size = 0x40000UL,
		.console_size = 0x40000UL,
		.pmsg_size = 0x20000UL,
		.max_reason = KMSG_DUMP_OOPS,
	};
	struct device_node *np;
	struct platform_device *pdev;

	np = of_find_node_by_path("/reserved-memory/rsv_mem_pstore@a0000000");
	if (!np)
		return 0;
	of_node_put(np);

	pdev = platform_device_register_data(NULL, "ramoops", -1,
					     &pdata, sizeof(pdata));
	if (IS_ERR(pdev))
		pr_warn("failed to register ramoops at 0xa0000000: %ld\n",
			PTR_ERR(pdev));
	else
		pr_info("registered ramoops pstore at 0xa0000000 (1 MiB)\n");

	return 0;
}
subsys_initcall(xr_ramoops_init);
