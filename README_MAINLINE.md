# Mainline Linux 7.3 Bring-up for Xiaomi Pad 7S Pro 12.5 (`violin` / XRING O1)

Pure upstream **Linux `v7.3`** port targeting native **Fedora ARM64** dual-boot (Slot B) on **Xiaomi Pad 7S Pro 12.5** (`violin` / `O81A`, SoC: **Xiaomi XRING O1** / internal codename `franklin1`), leaving Slot A HyperOS untouched.

## What Is Ported (Milestone 1 + Core SoC Foundation)

- **Platform & Device Tree (`arch/arm64/boot/dts/xring/`)**:
  - `ARCH_XRING` platform support (`arch/arm64/Kconfig.platforms`)
  - `xring-o1.dtsi` & `xring-o1-violin.dts`:
    - 10-core Armv9.2 CPU topology (`2x A520 + 6x A725 + 2x X925`), PSCI 1.0, GICv3 + ITS, ARMv8 Arch Timer, PMUv3, DSU PMU
    - Complete `OS4.0.6.0` `reserved-memory` map (preserving all secure firmware `no-map` regions)
    - `simple-framebuffer@24200000` (`3200x2136` x8r8g8b8 continuous video-mode LCD for `simpledrm`)
    - `ramoops@a0000000` (`pstore` console + dmesg + pmsg for zero-soldering debugging)
    - Standard Synopsys UART (`dwuart6`), I2C, SPI, and Mali-G925-Immortalis (`arm,mali-valhall-csf` / `drm/panthor`) nodes
- **Forward-ported XRING O1 Core Platform Drivers (Linux 7.3 APIs)**:
  - `drivers/hwspinlock/xring_hwspinlock.c` (`CONFIG_HWSPINLOCK_XRING`)
  - `drivers/soc/xring/xr_timestamp.c` (`CONFIG_XRING_TIMESTAMP`)
  - `drivers/soc/xring/xrsp_ffa.c` (`CONFIG_XRING_RSP` on mainline `CONFIG_ARM_FFA_TRANSPORT`)
  - `drivers/soc/xring/xr_vote_mng.o`, `pm_comm.c`, `doze.c`
  - `drivers/reset/xring/` (`CONFIG_RESET_XRING_O1`: PERI, LPIS, LMS domains)
  - `drivers/pinctrl/xring/` (`CONFIG_PINCTRL_XRING_O1`: Pinmux + 8 GPIO banks)
- **Fedora ARM64 Mainline Defconfig**:
  - `arch/arm64/configs/xring_violin_fedora_defconfig` (`simpledrm` + `FONT_TER16x32`, `drm/panthor`, `pstore/ramoops`, `systemd`, `btrfs`/`ext4`/`overlayfs`, `USB_DWC3`, USB Gadget NCM/RNDIS)

## Building

```bash
export ARCH=arm64 LLVM=-20 LLVM_IAS=1
make O=out xring_violin_fedora_defconfig
make O=out -j"$(nproc)" Image xring/xring-o1-violin.dtb modules
```

## Roadmap

- **M1 (Done)**: Mainline `v7.3` + XRING O1 DTS + core SoC drivers + `simpledrm` + `ramoops` + Slot B boot images
- **M2 (Next)**: Forward-port `xring-clk` + `xring-usb-phy` -> mainline `snps,dwc3` (USB-C Host + Gadget SSH + Fedora USB SSD boot)
- **M3**: `nt36532` touch, POGO keyboard, `spmi-pmic` battery, optional `ufs-xring` internal storage
- **M4**: Wire Mali-G925 clocks/regulators/OPPs to mainline `drm/panthor` + Fedora Mesa
