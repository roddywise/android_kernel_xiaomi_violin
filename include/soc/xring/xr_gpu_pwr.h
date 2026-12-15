/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SOC_XRING_GPU_PWR_H
#define __SOC_XRING_GPU_PWR_H

#include <linux/errno.h>
#include <linux/types.h>

#ifdef CONFIG_XRING_GPU_PWR
int xr_gpu_config_memory_repair(void __iomem *gpu_iomem, u64 shader_present);
bool xr_gpu_dvfs_ready(void);
int xr_gpu_dvfs_set_rate(unsigned long freq_hz);
unsigned long xr_gpu_dvfs_get_rate(void);
#else
static inline int xr_gpu_config_memory_repair(void __iomem *gpu_iomem,
					      u64 shader_present)
{
	return 0;
}
static inline bool xr_gpu_dvfs_ready(void) { return false; }
static inline int xr_gpu_dvfs_set_rate(unsigned long freq_hz) { return -ENODEV; }
static inline unsigned long xr_gpu_dvfs_get_rate(void) { return 0; }
#endif

#endif /* __SOC_XRING_GPU_PWR_H */
