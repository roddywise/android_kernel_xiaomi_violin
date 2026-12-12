#ifndef __UFS_XRING_FPGA_H__
#define __UFS_XRING_FPGA_H__
#include <ufs/ufshcd.h>
static inline int ufs_xring_fpga_ioremap(struct ufs_hba *hba) { return 0; }
static inline int ufs_xring_mphy_clk_cfg_fpga(struct ufs_hba *hba) { return 0; }
static inline void ufs_xring_mphy_init_fpga(struct ufs_hba *hba) {}
static inline int ufs_xring_setup_mphy_pro_calibration(struct ufs_hba *hba) { return 0; }
static inline int ufs_xring_setup_mphy_pwr_up_seq(struct ufs_hba *hba) { return 0; }
static inline int ufs_xring_mphy_pro_calibration(struct ufs_hba *hba) { return 0; }
static inline void ufs_xring_fpga_reset_device(struct ufs_hba *hba) {}
static inline int ufs_xring_fpga_set_refclk(struct ufs_hba *hba) { return 0; }
static inline void ufs_xring_fpga_enable_dev_ref_clk(struct ufs_hba *hba, bool en) {}
#endif
