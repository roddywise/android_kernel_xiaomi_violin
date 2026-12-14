# Mainline Linux 7.3 Bring-up for Xiaomi Pad 7S Pro 12.5 (`violin` / XRING O1)

Pure upstream **Linux `v7.3`** port targeting native **Fedora 45 Workstation ARM64** (GNOME Wayland) on **Xiaomi Pad 7S Pro 12.5** (`violin` / `O81A`, SoC: **Xiaomi XRING O1** / `franklin1`).

## Hardware Verified on `0501082180941540`

- **CPU & Core Platform**: 10-core Armv9.2 (`2x X925 + 6x A725 + 2x A520`), PSCI, GICv3/ITS, FF-A (`xrsp_ffa`), hwspinlock, resets, pinctrl + 8 GPIO banks, SPMI PMIC reboot-mode + AP watchdog disarm + `ramoops` pstore (`xr_reboot_mode.c`).
- **GPU & Display**:
  - **Arm Immortalis-G925 (16-core Krake, `arch13.8`, `id 0xd830`)** via upstream **`drm/panthor`** + XRING O1 two-stage power driver (`xr_gpu_pwr.c`: `vdd_gpu` via `vote_mng` -> `xctrl_cpu` + `gpu_subsys` GPC/Q-channel + Krake SRAM memory repair) and built-in `arm/mali/arch13.8/mali_csffw.bin`.
  - Hardware-accelerated **GNOME 51 Wayland** (`simpledrm` `3200x2136` scanout + `panthor` `/dev/dri/renderD128` PRIME), Mesa 26.2 **OpenGL 3.1 / OpenGL ES 3.1** (`Panfrost`) & **Vulkan 1.4** (`PanVK`).
- **Storage**: XRING O1 HSS1 UFS 4.0 host controller (`ufs-xring`), booting Fedora rootfs directly from internal `userdata`.
- **Input**:
  - Novatek NT36536 SPI touchscreen (`spi9`).
  - Official Xiaomi POGO Floating Keyboard & Multi-Touch Clickpad over XRING DW-I2C (`i2c-xring-dw.c` + `hid-nanosic-violin.c`).
- **USB-C**: XRING O1 DWC3 USB 2.0 High-Speed gadget (`dwc3-xring.c`, `/dev/ttyGS0`).
- **Wi-Fi 7 (MediaTek MT6639 / MT7927)**:
  - XRING O1 HSS2 PCIe1 Gen.3 x1 Root Complex (`pcie-xring.c`) + HSS2/PERI/PMIC clocks (`clk-o1-core.c`) + MT6376/MT6639 cold-boot power sequencer (`xr_mt6639_pwr.c`).
  - Mainline `mt7925e` driver with rootfs-mount retry (`drivers/net/wireless/mediatek/mt76/mt7925/init.c`) using upstream `mediatek/mt7927/WIFI_MT6639_*_2_1*.xz` firmware.
- **Bluetooth 5.4 (MediaTek MT6639)**:
  - XRING O1 DW-UART3 (`/dev/ttyS0`, `8250_dw.c` + fractional `DLF` carry fix in `8250_dwlib.c` for accurate 3 Mbps baudrate) + `xr_mt6639_pwr.c` cold-boot bootstrap (`BT_RST`/`UART3_4` staging + `PMIC_EN` + `clk_32k_o2`).
  - Userspace firmware loader & BlueZ H4 systemd service in `tools/xring/mt6639-bt/` (`mt6639-bt-init` + `mt6639-bt.service`), loading matching upstream `mediatek/mt7927/BT_RAM_CODE_MT6639_2_1_hdr.bin` at 3 Mbps with hardware CTS/RTS flow control.

## Building

Always compile with LLVM/Clang (`CONFIG_RELR=y`):

```bash
export ARCH=arm64 LLVM=1
make O=out xring_violin_fedora_defconfig
make O=out -j"$(nproc)" Image
```

## Installing Bluetooth Auto-Start Service (Fedora rootfs)

```bash
install -Dm755 tools/xring/mt6639-bt/mt6639-bt-init /usr/local/bin/mt6639-bt-init
install -Dm644 tools/xring/mt6639-bt/mt6639-bt.service /etc/systemd/system/mt6639-bt.service
# Place matching linux-firmware mediatek/mt7927/BT_RAM_CODE_MT6639_2_1_hdr.bin in /lib/firmware/mediatek/mt7927/
systemctl daemon-reload && systemctl enable --now mt6639-bt.service
```
