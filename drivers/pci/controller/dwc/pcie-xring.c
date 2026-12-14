// SPDX-License-Identifier: GPL-2.0-only
/*
 * Xiaomi XRING O1 Synopsys DesignWare PCIe Root Complex driver
 * Mainline Linux 7.3 port for Xiaomi Pad 7S Pro (violin / O81A) PCIe1 -> MT6639 Wi-Fi 7.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irqchip/chained_irq.h>
#include <linux/irqdomain.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_pci.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/pci.h>
#include <linux/pci_regs.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#include <dt-bindings/xring/platform-specific/hss2_crg.h>
#include <dt-bindings/xring/platform-specific/hss2_top.h>
#include <dt-bindings/xring/platform-specific/pcie_ctrl.h>
#include <dt-bindings/xring/platform-specific/pcie_phy.h>
#include <dt-bindings/xring/platform-specific/pctrl.h>
#include <soc/xring/xr_mt6639_pwr.h>

#include "pcie-designware.h"
#include "dwc_c20pcie4_phy_x2_ns_pcs_raw_ref_100m_ext_rom.h"

#define to_xring_pcie(x)	dev_get_drvdata((x)->dev)

#define DFT_AUX_CLK_RATE	19670000U
#define DFT_FW_CLK_RATE		208896000U
#define RESET_INTERVAL_MS	100U

#define PCIE_PCTRL_BASE		0xec002000ULL
#define PCIE_PCTRL_SIZE		0x2000U

#define PHY_WAIT_MAX_RETRIES	1000
#define PHY_WAIT_USLEEP_MIN	900
#define PHY_WAIT_USLEEP_MAX	1000

#define XRING_LINK_WAIT_MAX_RETRIES	100000
#define XRING_LINK_WAIT_USLEEP_MIN	10
#define XRING_LINK_WAIT_USLEEP_MAX	20

/* Synopsys Port Logic registers */
#define PF0_PORT_LOGIC				0x700
#define LANE_SKEW_OFF				(PF0_PORT_LOGIC + 0x14)
#define  ELASTIC_BUFFER_MODE			BIT(26)
#define AMBA_ERROR_RESPONSE_DEFAULT_OFF		(PF0_PORT_LOGIC + 0x1d0)
#define  AMBA_ERROR_RESPONSE_CRS_BIT		3
#define  AMBA_ERROR_RESPONSE_CRS_MASK		GENMASK(4, 3)
#define  AMBA_ERROR_RESPONSE_CRS_OKAY_FFFF0001	2
#define  CFG_MSTER_AWCACHE_MODE_MASK		GENMASK(14, 11)
#define AUX_CLK_FREQ_OFF			(PF0_PORT_LOGIC + 0x440)
#define  AUX_CLK_FREQ_MASK			GENMASK(9, 0)
#define  AUX_CLK_FREQ				20

#define ASPM_CAP_L1_SS_PCIPM	(PCI_L1SS_CAP_PCIPM_L1_2 | \
				 PCI_L1SS_CAP_PCIPM_L1_1 | \
				 PCI_L1SS_CAP_L1_PM_SS)
#define ASPM_CAP_L1_SS		(PCI_L1SS_CAP_ASPM_L1_2 | PCI_L1SS_CAP_ASPM_L1_1)

#define SYS_INT_SET_NUM		4
#define SYS_INT_BLOCK_SIZE	0x10
#define MSI_ROUTE_BLOCK_SIZE	0x4

/* SMMU bypass Q-channel masks */
#define SC_SMMU_TCU_QREQN_CG_SET	0x10100U
#define SC_SMMU_TCU_QREQN_PD		BIT(0)
#define SC_SMMU_TCU_QACCEPTN_CG_ST	BIT(7)
#define SC_SMMU_TCU_QACCEPTN_PD		BIT(2)

/* HSS2 CRG reset masks */
#define HSS2_CRG_RST0_PCIE	(HSS2_CRG_RST0_RO_IP_RST_PLL_LOGIC_N_MASK | \
				 HSS2_CRG_RST0_RO_IP_RST_SSMOD_N_MASK | \
				 HSS2_CRG_RST0_RO_IP_ARST_HSS2_TCU_N_MASK | \
				 HSS2_CRG_RST0_RO_IP_RST_HSS2_BUS_DATA_N_MASK | \
				 HSS2_CRG_RST0_RO_IP_RST_TCU_TPC_N_MASK)
#define HSS2_CRG_RST0_PCIE0	(HSS2_CRG_RST0_RO_IP_PRST_PCIE0_DBI_N_MASK | \
				 HSS2_CRG_RST0_RO_IP_RST_PCIE0_AUX_N_MASK | \
				 HSS2_CRG_RST0_RO_IP_PRST_PCIE0_N_MASK | \
				 HSS2_CRG_RST0_RO_IP_ARST_HSS2_TBU0_N_MASK | \
				 HSS2_CRG_RST0_RO_IP_RST_PCIE0_TPC_N_MASK)
#define HSS2_CRG_RST0_PCIE1	(HSS2_CRG_RST0_RO_IP_PRST_PCIE1_DBI_N_MASK | \
				 HSS2_CRG_RST0_RO_IP_RST_PCIE1_AUX_N_MASK | \
				 HSS2_CRG_RST0_RO_IP_PRST_PCIE1_N_MASK | \
				 HSS2_CRG_RST0_RO_IP_ARST_HSS2_TBU1_N_MASK | \
				 HSS2_CRG_RST0_RO_IP_RST_PCIE1_TPC_N_MASK)

static DEFINE_MUTEX(xring_tcu_mutex);

struct xring_pcie_clk {
	struct clk *pclk_hss2_tcu_slv;
	struct clk *aclk_hss2_tcu;
	struct clk *clk_tcu_tpc;
	struct clk *pclk_pcie_apb;
	struct clk *aclk_pcie_axi_slv;
	struct clk *aclk_hss2_tbu;
	struct clk *aclk_pcie_axi_mst;
	struct clk *clk_pcie_aux;
	struct clk *clk_pcie_tpc;
	struct clk *clk_pcie_pll;
	struct clk *clk_pcie_fw;
	u32 aux_clk_rate;
	u32 fw_clk_rate;
};

struct xring_pcie {
	struct dw_pcie *pci;
	struct xring_pcie_clk clk;
	struct regmap *regmap_hss2_crg;
	struct regmap *regmap_hss2_top;
	void __iomem *pci_ctrl;
	void __iomem *pcie_phy;
	void __iomem *pcie_phy_apb0;
	struct gpio_desc *perstn;
	u32 rst_intrvl;
	u32 device_vendor_id;
	u32 sys_int_mask[SYS_INT_SET_NUM];
	int port_num;
	int sys_intr;
	bool clk_enabled;
	bool is_fpga;
};

static u32 xring_pcie_read_apb32_to_dbi(struct dw_pcie *pci, void __iomem *base,
					u32 reg, size_t size)
{
	void __iomem *addr = base + reg;
	void __iomem *aligned_addr = PTR_ALIGN_DOWN(addr, 0x4);
	u32 val = readl(aligned_addr);
	unsigned int offset = (unsigned long)addr & 0x3;

	if (!IS_ALIGNED((uintptr_t)addr, size)) {
		dev_err(pci->dev, "unaligned DBI read addr=%p size=%zu\n", addr, size);
		return 0;
	}

	if (size == 4)
		return val;

	return (val >> (8 * offset)) & ((1U << (size * 8)) - 1);
}

static void xring_pcie_write_apb32_to_dbi(struct dw_pcie *pci, void __iomem *base,
					  u32 reg, size_t size, u32 val)
{
	void __iomem *addr = base + reg;
	void __iomem *aligned_addr = PTR_ALIGN_DOWN(addr, 0x4);
	unsigned int offset = (unsigned long)addr & 0x3;
	u32 mask, cur;

	if (!IS_ALIGNED((uintptr_t)addr, size)) {
		dev_err(pci->dev, "unaligned DBI write addr=%p size=%zu\n", addr, size);
		return;
	}

	if (size == 4) {
		writel(val, addr);
		return;
	}

	mask = ~(((1U << (size * 8)) - 1) << (offset * 8));
	cur = readl(aligned_addr) & mask;
	cur |= val << (offset * 8);
	writel(cur, aligned_addr);
}

static int xring_pcie_rd_own_conf(struct pci_bus *bus, unsigned int devfn,
				  int where, int size, u32 *val)
{
	struct dw_pcie_rp *pp = bus->sysdata;
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);

	if (PCI_SLOT(devfn))
		return PCIBIOS_DEVICE_NOT_FOUND;

	*val = dw_pcie_read_dbi(pci, where, size);
	return PCIBIOS_SUCCESSFUL;
}

static int xring_pcie_wr_own_conf(struct pci_bus *bus, unsigned int devfn,
				  int where, int size, u32 val)
{
	struct dw_pcie_rp *pp = bus->sysdata;
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);

	if (PCI_SLOT(devfn))
		return PCIBIOS_DEVICE_NOT_FOUND;

	dw_pcie_write_dbi(pci, where, size, val);
	return PCIBIOS_SUCCESSFUL;
}

static struct pci_ops xring_pcie_ops = {
	.map_bus = dw_pcie_own_conf_map_bus,
	.read = xring_pcie_rd_own_conf,
	.write = xring_pcie_wr_own_conf,
};

static void xring_pcie_diffbuf_shutdown(struct xring_pcie *xring_pcie, bool state)
{
	u32 reg = readl(xring_pcie->pcie_phy + PCIE_PHY_PCIE_SYS_TOP_CFG);

	if (state)
		reg |= BIT(PCIE_PHY_PCIE_SYS_TOP_CFG_SW_PULL_DOWN_SHIFT);
	else
		reg &= ~PCIE_PHY_PCIE_SYS_TOP_CFG_SW_PULL_DOWN_MASK;

	writel(reg, xring_pcie->pcie_phy + PCIE_PHY_PCIE_SYS_TOP_CFG);
}

static void xring_pcie_rc_rst_assert(struct xring_pcie *xring_pcie)
{
	u32 reg = readl(xring_pcie->pci_ctrl + PCIE_CTRL_PERST_N_OVERRIDE);

	reg &= ~PCIE_CTRL_PERST_N_OVERRIDE_PERST_N_SRC_OVER_MASK;
	writel(reg, xring_pcie->pci_ctrl + PCIE_CTRL_PERST_N_OVERRIDE);
}

static void xring_pcie_rc_rst_deassert(struct xring_pcie *xring_pcie)
{
	u32 reg;

	msleep(xring_pcie->rst_intrvl);
	reg = readl(xring_pcie->pci_ctrl + PCIE_CTRL_PERST_N_OVERRIDE);
	reg |= PCIE_CTRL_PERST_N_OVERRIDE_PERST_N_SRC_OVER_MASK;
	writel(reg, xring_pcie->pci_ctrl + PCIE_CTRL_PERST_N_OVERRIDE);
}

static void xring_pcie_dev_rst_assert(struct xring_pcie *xring_pcie)
{
	/* perstn-gpios is GPIO_ACTIVE_LOW: logical 1 -> physical LOW (asserted) */
	if (xring_pcie->perstn)
		gpiod_set_value_cansleep(xring_pcie->perstn, 1);
}

static void xring_pcie_dev_rst_deassert(struct xring_pcie *xring_pcie)
{
	msleep(xring_pcie->rst_intrvl);
	/* perstn-gpios is GPIO_ACTIVE_LOW: logical 0 -> physical HIGH (released) */
	if (xring_pcie->perstn)
		gpiod_set_value_cansleep(xring_pcie->perstn, 0);
}

static void xring_pcie_dis_l1ss_cap(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	u16 offset = dw_pcie_find_ext_capability(pci, PCI_EXT_CAP_ID_L1SS);
	u32 val;

	if (!offset)
		return;

	val = dw_pcie_readl_dbi(pci, offset + PCI_L1SS_CTL1);
	val &= ~(PCI_L1SS_CTL1_ASPM_L1_1 | PCI_L1SS_CTL1_ASPM_L1_2);
	dw_pcie_writel_dbi(pci, offset + PCI_L1SS_CTL1, val);

	val = dw_pcie_readl_dbi(pci, offset + PCI_L1SS_CAP);
	val &= ~(ASPM_CAP_L1_SS_PCIPM | ASPM_CAP_L1_SS);
	dw_pcie_writel_dbi(pci, offset + PCI_L1SS_CAP, val);
}

static void xring_pcie_dis_aspm_cap(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	u8 offset = dw_pcie_find_capability(pci, PCI_CAP_ID_EXP);
	u32 val;

	xring_pcie_dis_l1ss_cap(pp);
	if (!offset)
		return;

	val = dw_pcie_readl_dbi(pci, offset + PCI_EXP_LNKCAP);
	val &= ~PCI_EXP_LNKCAP_ASPMS;
	dw_pcie_writel_dbi(pci, offset + PCI_EXP_LNKCAP, val);
}

static void xring_pcie_sram_boot_mode(struct xring_pcie *xring_pcie)
{
	u32 reg = readl(xring_pcie->pcie_phy + PCIE_PHY_PHY_MISC_CFG);

	reg &= ~PCIE_PHY_PHY_MISC_CFG_PHY0_SRAM_BYPASS_MODE_MASK;
	reg &= ~PCIE_PHY_PHY_MISC_CFG_PHY0_SRAM_BOOTLOAD_BYPASS_MODE_MASK;
	reg |= 0x3U << PCIE_PHY_PHY_MISC_CFG_PHY0_SRAM_BOOTLOAD_BYPASS_MODE_SHIFT;
	writel(reg, xring_pcie->pcie_phy + PCIE_PHY_PHY_MISC_CFG);
}

static void xring_pcie_sram_load_done(struct xring_pcie *xring_pcie, bool state)
{
	writel(!!state, xring_pcie->pcie_phy + PCIE_PHY_PHY_MISC_CFG2);
}

static int xring_pcie_phy_firmware_upd(struct xring_pcie *xring_pcie)
{
	struct device *dev = xring_pcie->pci->dev;
	u32 reg;
	int i;

	for (i = 0; i < 100; i++) {
		reg = readl(xring_pcie->pcie_phy + PCIE_PHY_PHY_MISC_RPT);
		reg &= PCIE_PHY_PHY_MISC_RPT_PHY0_SRAM_INIT_DONE_MASK;
		reg >>= PCIE_PHY_PHY_MISC_RPT_PHY0_SRAM_INIT_DONE_SHIFT;
		if (reg == 0x1)
			break;
		usleep_range(100, 200);
	}
	if (i == 100) {
		dev_err(dev, "PHY SRAM init done timeout (misc_rpt=0x%08x)\n",
			readl(xring_pcie->pcie_phy + PCIE_PHY_PHY_MISC_RPT));
		return -ETIMEDOUT;
	}

	for (i = 0; i < ARRAY_SIZE(xring_pcie_phy_firmware); i++)
		writel_relaxed(xring_pcie_phy_firmware[i],
			       xring_pcie->pcie_phy_apb0 + ((0x8000 + i) << 2));
	wmb();

	xring_pcie_sram_load_done(xring_pcie, true);
	dev_info(dev, "C20 PCIe PHY SRAM firmware loaded (%zu words)\n",
		 ARRAY_SIZE(xring_pcie_phy_firmware));
	return 0;
}

static void xring_pcie_phy_init(struct xring_pcie *xring_pcie)
{
	struct device_node *np = xring_pcie->pci->dev->of_node;
	u32 de_emp, reg;

	/* Set refclk common mode on RX0/RX1 */
	reg = readl(xring_pcie->pcie_phy + PCIE_PHY_PIPE_RX0_CFG);
	reg |= PCIE_PHY_PIPE_RX0_CFG_PIPE_RX0_ES0_CMN_REFCLK_MODE_MASK;
	writel(reg, xring_pcie->pcie_phy + PCIE_PHY_PIPE_RX0_CFG);

	reg = readl(xring_pcie->pcie_phy + PCIE_PHY_PIPE_RX1_CFG);
	reg |= PCIE_PHY_PIPE_RX1_CFG_PIPE_RX1_ES0_CMN_REFCLK_MODE_MASK;
	writel(reg, xring_pcie->pcie_phy + PCIE_PHY_PIPE_RX1_CFG);

	/* Set diffbuf DE_EMP */
	reg = readl(xring_pcie->pcie_phy + PCIE_PHY_PCIE_SYS_TOP_CFG);
	reg &= ~PCIE_PHY_PCIE_SYS_TOP_CFG_SW_DE_EMP_MASK;
	if (!of_property_read_u32(np, "de_emp", &de_emp))
		reg |= de_emp << PCIE_PHY_PCIE_SYS_TOP_CFG_SW_DE_EMP_SHIFT;
	writel(reg, xring_pcie->pcie_phy + PCIE_PHY_PCIE_SYS_TOP_CFG);

	/* Enable PHY PG mode */
	reg = readl(xring_pcie->pcie_phy + PCIE_PHY_PHY_MISC_CFG);
	reg |= BIT(PCIE_PHY_PHY_MISC_CFG_PG_MODE_EN_SHIFT);
	writel(reg, xring_pcie->pcie_phy + PCIE_PHY_PHY_MISC_CFG);
}

static void xring_pcie_clear_sys_int(struct xring_pcie *xring_pcie)
{
	int i;

	for (i = 0; i < SYS_INT_SET_NUM; i++)
		writel(0xffffffffU, xring_pcie->pci_ctrl +
		       PCIE_CTRL_SYS_INT0_IRQ_INT_RAW + i * SYS_INT_BLOCK_SIZE);
}

static void xring_pcie_unmask_sys_int(struct xring_pcie *xring_pcie)
{
	struct device_node *np = xring_pcie->pci->dev->of_node;
	int ret, i;

	ret = of_property_read_variable_u32_array(np, "sys-int-mask",
						  xring_pcie->sys_int_mask,
						  SYS_INT_SET_NUM,
						  SYS_INT_SET_NUM);
	if (ret < 0)
		return;

	for (i = 0; i < SYS_INT_SET_NUM; i++)
		writel(xring_pcie->sys_int_mask[i], xring_pcie->pci_ctrl +
		       PCIE_CTRL_SYS_INT0_IRQ_INT_MASK + i * SYS_INT_BLOCK_SIZE);
}

static irqreturn_t xring_pcie_sys_irq_handler(int irq, void *arg)
{
	struct xring_pcie *xring_pcie = arg;
	u32 reg;
	int i;

	for (i = 0; i < SYS_INT_SET_NUM; i++) {
		reg = readl(xring_pcie->pci_ctrl +
			    PCIE_CTRL_SYS_INT0_IRQ_INT_STATUS +
			    i * SYS_INT_BLOCK_SIZE);
		if (reg) {
			dev_warn_ratelimited(xring_pcie->pci->dev,
					     "sys_int set%d=0x%08x\n", i, reg);
			writel(reg, xring_pcie->pci_ctrl +
			       PCIE_CTRL_SYS_INT0_IRQ_INT_RAW +
			       i * SYS_INT_BLOCK_SIZE);
		}
	}

	return IRQ_HANDLED;
}

static int xring_pcie_wait_smmu_bit(struct xring_pcie *xring_pcie, int offset, u32 val)
{
	int retries;
	u32 reg = 0;

	for (retries = 0; retries < XRING_LINK_WAIT_MAX_RETRIES; retries++) {
		regmap_read(xring_pcie->regmap_hss2_top, offset, &reg);
		if (reg & val)
			return 0;
		usleep_range(XRING_LINK_WAIT_USLEEP_MIN, XRING_LINK_WAIT_USLEEP_MAX);
	}

	dev_err(xring_pcie->pci->dev, "SMMU bypass timeout offset=0x%x reg=0x%x\n",
		offset, reg);
	return -ETIMEDOUT;
}

static void xring_pcie_bypass_smmu(struct xring_pcie *xring_pcie)
{
	struct device *dev = xring_pcie->pci->dev;
	u32 reg = 0;

	mutex_lock(&xring_tcu_mutex);
	regmap_read(xring_pcie->regmap_hss2_top, HSS2_TOP_SMMU_TCU_QCH_PD_STATE, &reg);
	if ((reg & SC_SMMU_TCU_QACCEPTN_PD) != SC_SMMU_TCU_QACCEPTN_PD) {
		regmap_write(xring_pcie->regmap_hss2_top,
			     HSS2_TOP_SMMU_TCU_QCH_CG_CTRL, SC_SMMU_TCU_QREQN_CG_SET);
		if (xring_pcie_wait_smmu_bit(xring_pcie,
					     HSS2_TOP_SMMU_TCU_QCH_CG_STATE,
					     SC_SMMU_TCU_QACCEPTN_CG_ST)) {
			mutex_unlock(&xring_tcu_mutex);
			return;
		}
		regmap_write(xring_pcie->regmap_hss2_top,
			     HSS2_TOP_SMMU_TCU_QCH_PD_CTRL, SC_SMMU_TCU_QREQN_PD);
		if (xring_pcie_wait_smmu_bit(xring_pcie,
					     HSS2_TOP_SMMU_TCU_QCH_PD_STATE,
					     SC_SMMU_TCU_QACCEPTN_PD)) {
			mutex_unlock(&xring_tcu_mutex);
			return;
		}
	}
	mutex_unlock(&xring_tcu_mutex);

	if (xring_pcie->port_num == 0) {
		regmap_read(xring_pcie->regmap_hss2_top, HSS2_TOP_SMMU_TBU0_QCH_PD_STATE, &reg);
		if ((reg & SC_SMMU_TCU_QACCEPTN_PD) != SC_SMMU_TCU_QACCEPTN_PD) {
			regmap_write(xring_pcie->regmap_hss2_top,
				     HSS2_TOP_SMMU_TBU0_QCH_CG_CTRL, SC_SMMU_TCU_QREQN_CG_SET);
			if (xring_pcie_wait_smmu_bit(xring_pcie,
						     HSS2_TOP_SMMU_TBU0_QCH_CG_STATE,
						     SC_SMMU_TCU_QACCEPTN_CG_ST))
				return;
			regmap_write(xring_pcie->regmap_hss2_top,
				     HSS2_TOP_SMMU_TBU0_QCH_PD_CTRL, SC_SMMU_TCU_QREQN_PD);
			if (xring_pcie_wait_smmu_bit(xring_pcie,
						     HSS2_TOP_SMMU_TBU0_QCH_PD_STATE,
						     SC_SMMU_TCU_QACCEPTN_PD))
				return;
		}
	} else if (xring_pcie->port_num == 1) {
		regmap_read(xring_pcie->regmap_hss2_top, HSS2_TOP_SMMU_TBU1_QCH_PD_STATE, &reg);
		if ((reg & SC_SMMU_TCU_QACCEPTN_PD) != SC_SMMU_TCU_QACCEPTN_PD) {
			regmap_write(xring_pcie->regmap_hss2_top,
				     HSS2_TOP_SMMU_TBU1_QCH_CG_CTRL, SC_SMMU_TCU_QREQN_CG_SET);
			if (xring_pcie_wait_smmu_bit(xring_pcie,
						     HSS2_TOP_SMMU_TBU1_QCH_CG_STATE,
						     SC_SMMU_TCU_QACCEPTN_CG_ST))
				return;
			regmap_write(xring_pcie->regmap_hss2_top,
				     HSS2_TOP_SMMU_TBU1_QCH_PD_CTRL, SC_SMMU_TCU_QREQN_PD);
			if (xring_pcie_wait_smmu_bit(xring_pcie,
						     HSS2_TOP_SMMU_TBU1_QCH_PD_STATE,
						     SC_SMMU_TCU_QACCEPTN_PD))
				return;
		}
	}

	dev_info(dev, "HSS2 SMMU TCU+TBU%d bypassed\n", xring_pcie->port_num);
}

static int xring_pcie_crg_init(struct xring_pcie *xring_pcie)
{
	u32 val = 0;

	regmap_read(xring_pcie->regmap_hss2_crg, HSS2_CRG_RST0_RO, &val);
	val = (~val) & HSS2_CRG_RST0_PCIE;
	if (val)
		regmap_write(xring_pcie->regmap_hss2_crg, HSS2_CRG_RST0_W1S, val);

	if (xring_pcie->port_num == 0) {
		regmap_read(xring_pcie->regmap_hss2_crg, HSS2_CRG_RST0_RO, &val);
		val = (~val) & HSS2_CRG_RST0_PCIE0;
		if (val)
			regmap_write(xring_pcie->regmap_hss2_crg, HSS2_CRG_RST0_W1S, val);
	} else if (xring_pcie->port_num == 1) {
		regmap_read(xring_pcie->regmap_hss2_crg, HSS2_CRG_RST0_RO, &val);
		val = (~val) & HSS2_CRG_RST0_PCIE1;
		if (val)
			regmap_write(xring_pcie->regmap_hss2_crg, HSS2_CRG_RST0_W1S, val);
	} else {
		return -EINVAL;
	}

	return 0;
}

static int xring_pcie_mem_shutdown_exit(struct xring_pcie *xring_pcie)
{
	struct device *dev = xring_pcie->pci->dev;
	void __iomem *pctrl;
	u32 val;

	pctrl = ioremap(PCIE_PCTRL_BASE, PCIE_PCTRL_SIZE);
	if (!pctrl)
		return -ENOMEM;

	if (xring_pcie->port_num == 0) {
		val = (PCTRL_MEM_LGROUP0_SC_PCIE0_MEM_SD_MASK << 16) &
		      (~PCTRL_MEM_LGROUP0_SC_PCIE0_MEM_SD_MASK);
		writel(val, pctrl + PCTRL_MEM_LGROUP0);
		if (readl(pctrl + PCTRL_MEM_LPSTATUS0) &
		    PCTRL_MEM_LPSTATUS0_PCIE0_MEM_SD_ACK_MASK) {
			dev_err(dev, "pcie0 mem_sd exit failed\n");
			iounmap(pctrl);
			return -EINVAL;
		}
	} else if (xring_pcie->port_num == 1) {
		val = (PCTRL_MEM_LGROUP1_SC_PCIE1_MEM_SD_MASK << 16) &
		      (~PCTRL_MEM_LGROUP1_SC_PCIE1_MEM_SD_MASK);
		writel(val, pctrl + PCTRL_MEM_LGROUP1);
		if (readl(pctrl + PCTRL_MEM_LPSTATUS1) &
		    PCTRL_MEM_LPSTATUS1_PCIE1_MEM_SD_ACK_MASK) {
			dev_err(dev, "pcie1 mem_sd exit failed\n");
			iounmap(pctrl);
			return -EINVAL;
		}
	}

	iounmap(pctrl);
	return 0;
}

static int xring_pcie_powerup_rst_deassert(struct xring_pcie *xring_pcie)
{
	if (xring_pcie->port_num == 0)
		regmap_write(xring_pcie->regmap_hss2_crg, HSS2_CRG_RST0_W1S,
			     HSS2_CRG_RST0_RO_IP_RST_PCIE0_POWER_UP_N_MASK);
	else if (xring_pcie->port_num == 1)
		regmap_write(xring_pcie->regmap_hss2_crg, HSS2_CRG_RST0_W1S,
			     HSS2_CRG_RST0_RO_IP_RST_PCIE1_POWER_UP_N_MASK);
	else
		return -EINVAL;
	return 0;
}

static void xring_pcie_powerup_rst_assert(struct xring_pcie *xring_pcie)
{
	if (xring_pcie->port_num == 0)
		regmap_write(xring_pcie->regmap_hss2_crg, HSS2_CRG_RST0_W1C,
			     HSS2_CRG_RST0_RO_IP_RST_PCIE0_POWER_UP_N_MASK);
	else if (xring_pcie->port_num == 1)
		regmap_write(xring_pcie->regmap_hss2_crg, HSS2_CRG_RST0_W1C,
			     HSS2_CRG_RST0_RO_IP_RST_PCIE1_POWER_UP_N_MASK);
}

static int xring_pcie_wait_for_phystatus(struct xring_pcie *xring_pcie)
{
	int retries;
	u32 reg;

	for (retries = 0; retries < PHY_WAIT_MAX_RETRIES; retries++) {
		reg = readl(xring_pcie->pci_ctrl + PCIE_CTRL_PHY_STATUS);
		reg &= BIT(PCIE_CTRL_PHY_STATUS_PHY_MAC_PHYSTATUS_SHIFT);
		if (reg == PCIE_CTRL_PHY_STATUS_PHY_MAC_PHYSTATUS_MASK) {
			dev_info(xring_pcie->pci->dev, "PCIe PHY status ready\n");
			return 0;
		}
		usleep_range(PHY_WAIT_USLEEP_MIN, PHY_WAIT_USLEEP_MAX);
	}

	dev_err(xring_pcie->pci->dev, "PCIe PHY status timeout (phy_status=0x%08x)\n",
		readl(xring_pcie->pci_ctrl + PCIE_CTRL_PHY_STATUS));
	return -ETIMEDOUT;
}

static bool xring_pcie_link_up(struct dw_pcie *pci)
{
	struct xring_pcie *xring_pcie = to_xring_pcie(pci);
	u32 debug_info_0, link_statu;

	debug_info_0 = readl(xring_pcie->pci_ctrl + PCIE_CTRL_SII_DEBUG_INFO_0);
	link_statu = readl(xring_pcie->pci_ctrl + PCIE_CTRL_SII_LINK_RST_OR_STATU);

	return (debug_info_0 & PCIE_CTRL_SII_DEBUG_INFO_0_RDLH_LINK_UP_MASK) &&
	       (link_statu & PCIE_CTRL_SII_LINK_RST_OR_STATU_SMLH_LINK_UP_MASK);
}

static int xring_pcie_start_link(struct dw_pcie *pci)
{
	struct xring_pcie *xring_pcie = to_xring_pcie(pci);
	struct device *dev = pci->dev;
	u32 reg;
	int retries, ret;

	ret = xring_pcie_wait_for_phystatus(xring_pcie);
	if (ret)
		return ret;

	reg = readl(xring_pcie->pci_ctrl + PCIE_CTRL_SII_GENERAL_CORE_CTRL);
	reg |= PCIE_CTRL_SII_GENERAL_CORE_CTRL_APP_LTSSM_ENABLE_MASK;
	writel(reg, xring_pcie->pci_ctrl + PCIE_CTRL_SII_GENERAL_CORE_CTRL);

	for (retries = 0; retries < XRING_LINK_WAIT_MAX_RETRIES; retries++) {
		if (xring_pcie_link_up(pci)) {
			u32 ltssm = readl(xring_pcie->pci_ctrl + PCIE_CTRL_SMLH_LTSSM_STATE);

			dev_info(dev, "PCIe%d link UP! (LTSSM=0x%x)\n",
				 xring_pcie->port_num, ltssm);
			return 0;
		}
		usleep_range(XRING_LINK_WAIT_USLEEP_MIN, XRING_LINK_WAIT_USLEEP_MAX);
	}

	dev_err(dev, "PCIe%d link timeout (LTSSM=0x%08x dbg0=0x%08x stat=0x%08x)\n",
		xring_pcie->port_num,
		readl(xring_pcie->pci_ctrl + PCIE_CTRL_SMLH_LTSSM_STATE),
		readl(xring_pcie->pci_ctrl + PCIE_CTRL_SII_DEBUG_INFO_0),
		readl(xring_pcie->pci_ctrl + PCIE_CTRL_SII_LINK_RST_OR_STATU));
	return -ETIMEDOUT;
}

static void xring_pcie_stop_link(struct dw_pcie *pci)
{
	struct xring_pcie *xring_pcie = to_xring_pcie(pci);
	u32 reg;

	xring_pcie_dev_rst_assert(xring_pcie);
	reg = readl(xring_pcie->pci_ctrl + PCIE_CTRL_SII_GENERAL_CORE_CTRL);
	reg &= ~PCIE_CTRL_SII_GENERAL_CORE_CTRL_APP_LTSSM_ENABLE_MASK;
	writel(reg, xring_pcie->pci_ctrl + PCIE_CTRL_SII_GENERAL_CORE_CTRL);
}

static const struct dw_pcie_ops xring_dw_pcie_ops = {
	.read_dbi = xring_pcie_read_apb32_to_dbi,
	.write_dbi = xring_pcie_write_apb32_to_dbi,
	.start_link = xring_pcie_start_link,
	.stop_link = xring_pcie_stop_link,
	.link_up = xring_pcie_link_up,
};

static int xring_pcie_rc_init(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct xring_pcie *xring_pcie = to_xring_pcie(pci);
	struct device *dev = pci->dev;
	struct device_node *np = dev->of_node;
	u32 reg;
	u8 pm;
	int i;

	xring_pcie_clear_sys_int(xring_pcie);

	/* Ensure 32-bit aligned APB DBI config ops on root bus */
	pp->bridge->ops = &xring_pcie_ops;

	xring_pcie_rc_rst_assert(xring_pcie);
	xring_pcie_rc_rst_deassert(xring_pcie);

	/* Set elastic buffer half-full mode */
	reg = dw_pcie_readl_dbi(pci, LANE_SKEW_OFF);
	reg &= ~ELASTIC_BUFFER_MODE;
	dw_pcie_writel_dbi(pci, LANE_SKEW_OFF, reg);

	dw_pcie_dbi_ro_wr_en(pci);

	if (!of_property_read_u32(np, "device-vendor-id", &xring_pcie->device_vendor_id))
		dw_pcie_writel_dbi(pci, PCI_VENDOR_ID, xring_pcie->device_vendor_id);

	reg = dw_pcie_readl_dbi(pci, COHERENCY_CONTROL_3_OFF);
	reg |= CFG_MSTER_AWCACHE_MODE_MASK;
	dw_pcie_writel_dbi(pci, COHERENCY_CONTROL_3_OFF, reg);

	pm = dw_pcie_find_capability(pci, PCI_CAP_ID_PM);
	if (pm) {
		reg = dw_pcie_readw_dbi(pci, pm + PCI_PM_PMC);
		reg &= ~PCI_PM_CAP_PME_MASK;
		dw_pcie_writew_dbi(pci, pm + PCI_PM_PMC, reg);
	}

	reg = dw_pcie_readl_dbi(pci, AUX_CLK_FREQ_OFF);
	reg &= ~AUX_CLK_FREQ_MASK;
	reg |= AUX_CLK_FREQ;
	dw_pcie_writel_dbi(pci, AUX_CLK_FREQ_OFF, reg);

	reg = dw_pcie_readl_dbi(pci, AMBA_ERROR_RESPONSE_DEFAULT_OFF);
	reg &= ~AMBA_ERROR_RESPONSE_CRS_MASK;
	reg |= (AMBA_ERROR_RESPONSE_CRS_OKAY_FFFF0001 << AMBA_ERROR_RESPONSE_CRS_BIT);
	dw_pcie_writel_dbi(pci, AMBA_ERROR_RESPONSE_DEFAULT_OFF, reg);

	/* Disable L1SS (MT6639/MT7927 requires ASPM L1 off for reliable WFDMA) */
	if (of_property_read_bool(np, "aspm-disable"))
		xring_pcie_dis_aspm_cap(pp);
	else
		xring_pcie_dis_l1ss_cap(pp);

	dw_pcie_dbi_ro_wr_dis(pci);

	/* Ensure all 256 MSIs route to ACPU */
	for (i = 0; i < 8; i++) {
		u32 r = readl(xring_pcie->pci_ctrl + PCIE_CTRL_ACPU_MSI_ROUTE_0 +
			      i * MSI_ROUTE_BLOCK_SIZE);
		if (i == 0)
			dev_info(dev, "ACPU_MSI_ROUTE_0 default=0x%08x\n", r);
		if (r != 0xffffffffU)
			writel(0xffffffffU, xring_pcie->pci_ctrl +
			       PCIE_CTRL_ACPU_MSI_ROUTE_0 + i * MSI_ROUTE_BLOCK_SIZE);
	}

	xring_pcie_unmask_sys_int(xring_pcie);
	return 0;
}

static void xring_pcie_rc_deinit(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct xring_pcie *xring_pcie = to_xring_pcie(pci);

	xring_pcie_rc_rst_assert(xring_pcie);
}

static const struct dw_pcie_host_ops xring_pcie_host_ops = {
	.init = xring_pcie_rc_init,
	.deinit = xring_pcie_rc_deinit,
};

static int xring_pcie_parse_clks(struct xring_pcie *xring_pcie)
{
	struct device *dev = xring_pcie->pci->dev;
	struct device_node *np = dev->of_node;
	struct xring_pcie_clk *c = &xring_pcie->clk;

	c->pclk_hss2_tcu_slv = devm_clk_get(dev, "pclk_hss2_tcu_slv");
	if (IS_ERR(c->pclk_hss2_tcu_slv))
		return dev_err_probe(dev, PTR_ERR(c->pclk_hss2_tcu_slv), "pclk_hss2_tcu_slv\n");

	c->aclk_hss2_tcu = devm_clk_get(dev, "aclk_hss2_tcu");
	if (IS_ERR(c->aclk_hss2_tcu))
		return dev_err_probe(dev, PTR_ERR(c->aclk_hss2_tcu), "aclk_hss2_tcu\n");

	c->clk_tcu_tpc = devm_clk_get(dev, "clk_tcu_tpc");
	if (IS_ERR(c->clk_tcu_tpc))
		return dev_err_probe(dev, PTR_ERR(c->clk_tcu_tpc), "clk_tcu_tpc\n");

	c->pclk_pcie_apb = devm_clk_get(dev, "pclk_pcie_apb");
	if (IS_ERR(c->pclk_pcie_apb))
		return dev_err_probe(dev, PTR_ERR(c->pclk_pcie_apb), "pclk_pcie_apb\n");

	c->aclk_pcie_axi_slv = devm_clk_get(dev, "aclk_pcie_axi_slv");
	if (IS_ERR(c->aclk_pcie_axi_slv))
		return dev_err_probe(dev, PTR_ERR(c->aclk_pcie_axi_slv), "aclk_pcie_axi_slv\n");

	c->aclk_hss2_tbu = devm_clk_get(dev, "aclk_hss2_tbu");
	if (IS_ERR(c->aclk_hss2_tbu))
		return dev_err_probe(dev, PTR_ERR(c->aclk_hss2_tbu), "aclk_hss2_tbu\n");

	c->aclk_pcie_axi_mst = devm_clk_get(dev, "aclk_pcie_axi_mst");
	if (IS_ERR(c->aclk_pcie_axi_mst))
		return dev_err_probe(dev, PTR_ERR(c->aclk_pcie_axi_mst), "aclk_pcie_axi_mst\n");

	c->clk_pcie_aux = devm_clk_get(dev, "clk_pcie_aux");
	if (IS_ERR(c->clk_pcie_aux))
		return dev_err_probe(dev, PTR_ERR(c->clk_pcie_aux), "clk_pcie_aux\n");

	c->clk_pcie_tpc = devm_clk_get(dev, "clk_pcie_tpc");
	if (IS_ERR(c->clk_pcie_tpc))
		return dev_err_probe(dev, PTR_ERR(c->clk_pcie_tpc), "clk_pcie_tpc\n");

	c->clk_pcie_pll = devm_clk_get(dev, "clk_pcie_pll");
	if (IS_ERR(c->clk_pcie_pll))
		return dev_err_probe(dev, PTR_ERR(c->clk_pcie_pll), "clk_pcie_pll\n");

	c->clk_pcie_fw = devm_clk_get(dev, "clk_pcie_fw");
	if (IS_ERR(c->clk_pcie_fw))
		return dev_err_probe(dev, PTR_ERR(c->clk_pcie_fw), "clk_pcie_fw\n");

	if (of_property_read_u32(np, "aux-clk-rate", &c->aux_clk_rate))
		c->aux_clk_rate = DFT_AUX_CLK_RATE;
	if (of_property_read_u32(np, "fw-clk-rate", &c->fw_clk_rate))
		c->fw_clk_rate = DFT_FW_CLK_RATE;

	return 0;
}

static int xring_pcie_clks_enable(struct xring_pcie *xring_pcie)
{
	struct xring_pcie_clk *c = &xring_pcie->clk;
	struct clk *list[] = {
		c->pclk_hss2_tcu_slv, c->aclk_hss2_tcu, c->clk_tcu_tpc,
		c->pclk_pcie_apb, c->aclk_pcie_axi_slv, c->aclk_hss2_tbu,
		c->aclk_pcie_axi_mst, c->clk_pcie_aux, c->clk_pcie_tpc,
		c->clk_pcie_fw,
	};
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(list); i++) {
		ret = clk_prepare_enable(list[i]);
		if (ret) {
			while (--i >= 0)
				clk_disable_unprepare(list[i]);
			return ret;
		}
	}
	xring_pcie->clk_enabled = true;
	return 0;
}

static void xring_pcie_clks_disable(struct xring_pcie *xring_pcie)
{
	struct xring_pcie_clk *c = &xring_pcie->clk;
	struct clk *list[] = {
		c->pclk_hss2_tcu_slv, c->aclk_hss2_tcu, c->clk_tcu_tpc,
		c->pclk_pcie_apb, c->aclk_pcie_axi_slv, c->aclk_hss2_tbu,
		c->aclk_pcie_axi_mst, c->clk_pcie_aux, c->clk_pcie_tpc,
		c->clk_pcie_fw,
	};
	int i;

	if (!xring_pcie->clk_enabled)
		return;
	for (i = ARRAY_SIZE(list) - 1; i >= 0; i--)
		clk_disable_unprepare(list[i]);
	xring_pcie->clk_enabled = false;
}

static int xring_pcie_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct xring_pcie *xring_pcie;
	struct dw_pcie *pci;
	struct dw_pcie_rp *pp;
	u32 val;
	int ret;

	/* Wait for MT6376 WCN PMIC + WF_RST before training PCIe1 */
	if (of_property_read_bool(np, "fw-upd-workaround") &&
	    !xring_mt6639_wifi_ready())
		return -EPROBE_DEFER;

	xring_pcie = devm_kzalloc(dev, sizeof(*xring_pcie), GFP_KERNEL);
	if (!xring_pcie)
		return -ENOMEM;

	pci = devm_kzalloc(dev, sizeof(*pci), GFP_KERNEL);
	if (!pci)
		return -ENOMEM;

	pci->dev = dev;
	pci->ops = &xring_dw_pcie_ops;
	xring_pcie->pci = pci;
	xring_pcie->is_fpga = of_property_read_bool(np, "fpga");
	xring_pcie->port_num = of_get_pci_domain_nr(np);
	if (xring_pcie->port_num < 0)
		xring_pcie->port_num = 1;

	platform_set_drvdata(pdev, xring_pcie);

	xring_pcie->regmap_hss2_crg = syscon_regmap_lookup_by_phandle(np, "hss2-crg-syscon");
	if (IS_ERR(xring_pcie->regmap_hss2_crg))
		return dev_err_probe(dev, PTR_ERR(xring_pcie->regmap_hss2_crg),
				     "hss2-crg-syscon lookup failed\n");

	xring_pcie->regmap_hss2_top = syscon_regmap_lookup_by_phandle(np, "hss2-top-syscon");
	if (IS_ERR(xring_pcie->regmap_hss2_top))
		return dev_err_probe(dev, PTR_ERR(xring_pcie->regmap_hss2_top),
				     "hss2-top-syscon lookup failed\n");

	xring_pcie->pcie_phy = devm_platform_ioremap_resource_byname(pdev, "pcie_phy");
	if (IS_ERR(xring_pcie->pcie_phy))
		return PTR_ERR(xring_pcie->pcie_phy);

	xring_pcie->pci_ctrl = devm_platform_ioremap_resource_byname(pdev, "pci_ctrl");
	if (IS_ERR(xring_pcie->pci_ctrl))
		return PTR_ERR(xring_pcie->pci_ctrl);

	xring_pcie->pcie_phy_apb0 = devm_platform_ioremap_resource_byname(pdev, "pcie_phy_apb0");
	if (IS_ERR(xring_pcie->pcie_phy_apb0))
		return PTR_ERR(xring_pcie->pcie_phy_apb0);

	if (device_property_read_u32(dev, "reset-assert-ms", &xring_pcie->rst_intrvl))
		xring_pcie->rst_intrvl = RESET_INTERVAL_MS;

	ret = xring_pcie_parse_clks(xring_pcie);
	if (ret)
		return ret;

	ret = xring_pcie_clks_enable(xring_pcie);
	if (ret)
		return ret;

	ret = clk_set_rate(xring_pcie->clk.clk_pcie_aux, xring_pcie->clk.aux_clk_rate);
	if (ret)
		dev_warn(dev, "clk_pcie_aux set_rate(%u) ret=%d (actual=%lu)\n",
			 xring_pcie->clk.aux_clk_rate, ret,
			 clk_get_rate(xring_pcie->clk.clk_pcie_aux));

	ret = clk_set_rate(xring_pcie->clk.clk_pcie_fw, xring_pcie->clk.fw_clk_rate);
	if (ret)
		dev_warn(dev, "clk_pcie_fw set_rate(%u) ret=%d (actual=%lu)\n",
			 xring_pcie->clk.fw_clk_rate, ret,
			 clk_get_rate(xring_pcie->clk.clk_pcie_fw));

	ret = xring_pcie_crg_init(xring_pcie);
	if (ret)
		goto err_clks;

	xring_pcie_diffbuf_shutdown(xring_pcie, false);

	ret = clk_prepare_enable(xring_pcie->clk.clk_pcie_pll);
	if (ret) {
		dev_err(dev, "failed to enable clk_pcie_pll: %d\n", ret);
		goto err_clks;
	}

	/* Assert then deassert EP PERST# (GPIO_ACTIVE_LOW: 1=assert/LOW, 0=deassert/HIGH) */
	xring_pcie->perstn = devm_gpiod_get(dev, "perstn", GPIOD_OUT_HIGH);
	if (IS_ERR(xring_pcie->perstn)) {
		ret = dev_err_probe(dev, PTR_ERR(xring_pcie->perstn), "perstn-gpios\n");
		goto err_pll;
	}
	xring_pcie_dev_rst_deassert(xring_pcie);
	dev_info(dev, "PCIe%d PERST# deasserted (raw=%d aux=%lu fw=%lu)\n",
		 xring_pcie->port_num, gpiod_get_raw_value_cansleep(xring_pcie->perstn),
		 clk_get_rate(xring_pcie->clk.clk_pcie_aux),
		 clk_get_rate(xring_pcie->clk.clk_pcie_fw));

	if (!xring_pcie->is_fpga)
		xring_pcie_phy_init(xring_pcie);

	if (of_property_read_bool(np, "l12-doze-unmask"))
		writel(0, xring_pcie->pci_ctrl + PCIE_CTRL_MASK_L12_DOZE);

	/* APP_XFER_PENDING = 0 (allow L1 substate handshake) */
	val = readl(xring_pcie->pci_ctrl + PCIE_CTRL_SII_POWER_MANAGEMENT_0);
	val &= ~BIT(PCIE_CTRL_SII_POWER_MANAGEMENT_0_APP_XFER_PENDING_SHIFT);
	writel(val, xring_pcie->pci_ctrl + PCIE_CTRL_SII_POWER_MANAGEMENT_0);

	if (!xring_pcie->is_fpga && of_property_read_bool(np, "phy_firmware_upd"))
		xring_pcie_sram_boot_mode(xring_pcie);

	ret = xring_pcie_mem_shutdown_exit(xring_pcie);
	if (ret)
		goto err_pll;

	usleep_range(90, 100);
	ret = xring_pcie_powerup_rst_deassert(xring_pcie);
	if (ret)
		goto err_pll;

	/* Bypass HSS2 SMMU BEFORE dw_pcie_host_init probes endpoint drivers! */
	if (of_property_read_bool(np, "bypass-smmu"))
		xring_pcie_bypass_smmu(xring_pcie);

	if (!xring_pcie->is_fpga && of_property_read_bool(np, "phy_firmware_upd")) {
		ret = xring_pcie_phy_firmware_upd(xring_pcie);
		if (ret)
			goto err_pwr_rst;
	}

	xring_pcie->sys_intr = platform_get_irq_byname(pdev, "sys_intr");
	if (xring_pcie->sys_intr >= 0) {
		ret = devm_request_irq(dev, xring_pcie->sys_intr,
				       xring_pcie_sys_irq_handler,
				       IRQF_SHARED, "xring-pcie-sys", xring_pcie);
		if (ret)
			dev_warn(dev, "request sys_intr failed: %d\n", ret);
	}

	pp = &pci->pp;
	pp->num_vectors = MAX_MSI_IRQS;
	pp->ops = &xring_pcie_host_ops;

	ret = dw_pcie_host_init(pp);
	if (ret) {
		dev_err(dev, "dw_pcie_host_init failed: %d\n", ret);
		goto err_pwr_rst;
	}

	dev_info(dev, "XRING O1 PCIe%d Root Complex ready\n", xring_pcie->port_num);
	return 0;

err_pwr_rst:
	xring_pcie_powerup_rst_assert(xring_pcie);
	xring_pcie_sram_load_done(xring_pcie, false);
err_pll:
	clk_disable_unprepare(xring_pcie->clk.clk_pcie_pll);
err_clks:
	xring_pcie_clks_disable(xring_pcie);
	return ret;
}

static const struct of_device_id xring_pcie_of_match[] = {
	{ .compatible = "xring,dw-pcie0" },
	{ .compatible = "xring,dw-pcie1" },
	{ }
};
MODULE_DEVICE_TABLE(of, xring_pcie_of_match);

static struct platform_driver xring_pcie_driver = {
	.probe = xring_pcie_probe,
	.driver = {
		.name = "xring-pcie",
		.of_match_table = xring_pcie_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(xring_pcie_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Xiaomi XRING O1 DesignWare PCIe Root Complex driver");
