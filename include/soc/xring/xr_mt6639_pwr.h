/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SOC_XRING_MT6639_PWR_H__
#define __SOC_XRING_MT6639_PWR_H__

#include <linux/types.h>

#if IS_ENABLED(CONFIG_XRING_MT6639_PWR)
bool xring_mt6639_pmic_ready(void);
bool xring_mt6639_wifi_ready(void);
#else
static inline bool xring_mt6639_pmic_ready(void) { return true; }
static inline bool xring_mt6639_wifi_ready(void) { return true; }
#endif

#endif /* __SOC_XRING_MT6639_PWR_H__ */
