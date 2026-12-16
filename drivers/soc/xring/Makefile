# SPDX-License-Identifier: GPL-2.0-only
ccflags-y += -I$(srctree)/drivers/soc/xring

obj-$(CONFIG_XRING_TIMESTAMP)	+= xr_timestamp.o
obj-$(CONFIG_XRING_RSP)		+= xrsp_ffa.o
obj-$(CONFIG_XRING_VOTE_MNG)	+= xr_vote_mng.o
xr_vote_mng-y			:= vote_mng.o vote_mng_hal.o
obj-$(CONFIG_XRING_PM_COMM)	+= pm_comm.o
obj-$(CONFIG_XRING_DOZE)	+= doze.o
obj-$(CONFIG_XRING_REBOOT_MODE)	+= xr_reboot_mode.o
obj-$(CONFIG_XRING_MT6639_PWR)	+= xr_mt6639_pwr.o
obj-$(CONFIG_XRING_GPU_PWR)	+= xr_gpu_pwr.o
obj-$(CONFIG_XRING_PMIC_KEYS_RTC)	+= xr_pmic_keys_rtc.o
