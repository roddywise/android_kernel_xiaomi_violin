#ifndef __UFS_XRING_DEBUG_H__
#define __UFS_XRING_DEBUG_H__
#include <ufs/ufshcd.h>
static inline int ufs_xring_dbg_register(struct ufs_hba *hba) { return 0; }
static inline int ufs_xring_dbg_unregister(void) { return 0; }
static inline void ufs_xring_dbg_add_sysfs_attr(struct ufs_hba *hba) {}
#endif
