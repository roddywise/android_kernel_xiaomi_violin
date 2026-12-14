/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SOC_XRING_SPMI_H__
#define __SOC_XRING_SPMI_H__

#include <linux/types.h>

int xr_spmi_write_pmic_byte(u16 addr, u8 val);
int xr_spmi_read_pmic_byte(u16 addr, u8 *val);

#endif /* __SOC_XRING_SPMI_H__ */
