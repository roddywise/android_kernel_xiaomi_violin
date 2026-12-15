# Mainline Linux 7.3 Bring-up for Xiaomi Pad 7S Pro 12.5 (`violin` / XRING O1)

Pure upstream **Linux `v7.3`** port targeting native **Fedora 45 Workstation ARM64** (GNOME Wayland) on **Xiaomi Pad 7S Pro 12.5** (`violin` / `O81A`, SoC: **Xiaomi XRING O1** / `franklin1`).

## Hardware Verified on `0501082180941540`

- **CPU & Core Platform**: 10-core Armv9.2 (`2x X925 + 6x A725 + 2x A520`), PSCI, GICv3/ITS, FF-A (`xrsp_ffa`), hwspinlock, resets, pinctrl + 8 GPIO banks, SPMI PMIC reboot-mode + AP watchdog disarm + `ramoops` pstore (`xr_reboot_mode.c`).
- **GPU (Arm Immortalis-G925, 16-core Krake, `arch13.8`, `id 0xd830`)**:
  - Upstream **`drm/panthor`** + XRING O1 two-stage power driver (`xr_gpu_pwr.c`: `vdd_gpu` via `vote_mng` -> `xctrl_cpu` + `gpu_subsys` GPC/Q-channel + Krake SRAM memory repair) and built-in `arm/mali/arch13.8/mali_csffw.bin`.
  - XRING O1 `GPU_SHADER_CONFIG (0xF04) |= BIT(1)|BIT(17)` erratum fix on every L2 power-on (`panthor_gpu.c`) and full 11-OPP `simple_ondemand` DVFS (`208.9 MHz – 1.392 GHz`) via `xring,gpufreq` `vote_mng`.
  - Hardware-accelerated **GNOME 51 Wayland** (`panthor` `/dev/dri/renderD128` PRIME), Mesa 26.2 **OpenGL 3.1 / OpenGL ES 3.1** (`Panfrost`) & **Vulkan 1.4** (`PanVK`).
- **Display (Zero-Copy Native `144 / 120 / 90 / 60 Hz` Dual-DSI KMS)**:
  - Custom continuous-display KMS driver (`drivers/gpu/drm/sysfb/xring_drm.c`) replacing `simpledrm` with **zero-copy `DRM_GEM_DMA` direct `RCH[9]` scanout** backed by the 256 MiB `xring_heap_cpa` CMA pool (verified **143.4 FPS** synchronized to `144.3 Hz`, `0 underflow`).
  - Live Dual-DSI HS DCS + `TMG0`/`TMG1` + `scene_ctl0` dynamic refresh-rate switching (`144 / 120 / 90 / 60 Hz`), hardware-verified `SC_BOTH_CFG_RDY` VSync flip completion, DPU Profile 2 (`750 mV / 557 MHz / 725 MHz`) at `>=120 Hz`, stock RT `ARQoS` (`0x1100a864`), and LPDDR5X hardware `vote_mng` bandwidth floor voting (DPU channel 5, `8533 Mbps`).
- **Power, Battery & USB-C PD 3.0 Fast Charging**:
  - XRING O1 I2C6 (`0xec106000`) and I2C20 (`0xec10e000`, 400 kHz) clocks & DW-I2C bring-up.
  - **Southchip SC660x USB-C PD 3.0 TCPCI** (`drivers/usb/typec/tcpm/tcpci_sc660x.c`, Sink PDOs `5V/3A`, `9V/3A`, `12V/2.5A`), verified live at **USB-PD 3.0 `12V/2.5A`** (~20.8 W input, `IBAT = 3502 mA`).
  - **Southchip SC6601A Buck Charger + SC8585 Front-End OVPGATE** (`drivers/power/supply/sc6601a_charger.c`) with automatic hot-plug OVPGATE closure (`14V OVP`), USB-PD contract application, and BC1.2/QC2.0 fallback.
  - **TI BQ27Z561 Battery Fuel Gauge** (`bq27xxx_battery_i2c.c`) exposing live SoC, voltage, net current, temperature, and charging status.
- **Storage**: XRING O1 HSS1 UFS 4.0 host controller (`ufs-xring`), booting Fedora rootfs directly from internal `userdata`.
- **Input**:
  - **Novatek NT36536 SPI Touchscreen** (`spi-xr-mmio.c` @ `16.384 MHz` + `nvt_nt36536_violin.c` with `SCHED_FIFO` IRQ, full XM-HTC 16-bit payload checksum verification, 2D cluster + 2-frame debounce, and automatic TDDI baseline recalibration across refresh-rate changes — verified `0 bad_crc` at native `120 / 144 Hz`).
  - **Official Xiaomi POGO Floating Keyboard & Multi-Touch Clickpad** over XRING DW-I2C (`i2c-xring-dw.c` + `hid-nanosic-violin.c`).
- **USB-C Gadget**: XRING O1 DWC3 USB 2.0 High-Speed gadget (`dwc3-xring.c`, `/dev/ttyGS0`).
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
