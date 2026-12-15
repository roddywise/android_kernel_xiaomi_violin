/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_POWER_SC6601A_CHARGER_H__
#define __LINUX_POWER_SC6601A_CHARGER_H__

#if IS_ENABLED(CONFIG_CHARGER_SC6601A)
void sc6601a_notify_pd_contract(int vbus_mv, int max_ma);
#else
static inline void sc6601a_notify_pd_contract(int vbus_mv, int max_ma) {}
#endif

#endif
