/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SOC_XRING_GPU_PWR_H
#define __SOC_XRING_GPU_PWR_H

#include <linux/types.h>

#ifdef CONFIG_XRING_GPU_PWR
int xr_gpu_config_memory_repair(void __iomem *gpu_iomem, u64 shader_present);
#else
static inline int xr_gpu_config_memory_repair(void __iomem *gpu_iomem,
					      u64 shader_present)
{
	return 0;
}
#endif

#endif /* __SOC_XRING_GPU_PWR_H */
