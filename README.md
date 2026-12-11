# Linux 6.18.21 Kernel for Xiaomi Pad 7S Pro 12.5 (`violin`)

Android 17 GKI (`android17-6.18`, KMI generation `5`) kernel source for **Xiaomi Pad 7S Pro 12.5** (`violin` / `O81A`, **Xiaomi XRING O1** / internal SoC codename `franklin1`), verified booting HyperOS 4 (`OS4.0.6.0.XOTCNXM`) with **100.00% (6,238 / 6,238)** stock vendor module KMI CRC compatibility.

> Upstream Android Common Kernel submission guidelines have been preserved at [Documentation/ANDROID_COMMON_KERNEL_README.md](Documentation/ANDROID_COMMON_KERNEL_README.md).

## Device & Target Info

| Item | Value |
| :--- | :--- |
| Device | Xiaomi Pad 7S Pro 12.5 (`25053RP5CC`) |
| Device / Project Codename | `violin` / `O81A` |
| SoC / Internal Codename | Xiaomi XRING O1 (`O1_asic`) / `franklin1` |
| Target ROM | HyperOS `OS4.0.6.0.XOTCNXM` (Android 17, API 37) |
| Kernel Base | `android17-6.18-2026-06` (`8093bc0dc5a6`, Linux `6.18.21`, KMI gen `5`) |
| Defconfig | `arch/arm64/configs/violin_defconfig` |

## Key Changes over Upstream ACK

1. **C port of Android 17 `ashmem` (`drivers/staging/android/ashmem_c.c`)**:
   - Removes the `&& RUST` Kconfig dependency on `CONFIG_ASHMEM` so `/dev/ashmem` can be built cleanly with a standard LLVM/Clang C toolchain (no Rust 1.91.1 + bindgen toolchain required).
   - Updated for Linux 6.18 APIs (`shrinker_alloc` / `shrinker_register`, `mm_get_unmapped_area`).
   - Implements `ashmem_memfd_ioctl` (invoked by `mm/shmem.c`), all 4 KMI-exported symbols in `ashmem_exports.c` (`is_ashmem_file`, `ashmem_area_name`, `ashmem_area_size`, `ashmem_area_vmfile`), 32-bit `CONFIG_COMPAT` ioctls, and the 3 Android 17 toggle misc devices (`ashmem_unpinning_enable`, `ashmem_ignore_unset_prot_read`, `ashmem_ignore_unset_prot_exec`).
2. **Device defconfig (`arch/arm64/configs/violin_defconfig`)**:
   - Derived from stock `OS4.0.6.0.XOTCNXM` `/proc/config.gz` (`CONFIG_ASHMEM=y`, KMI gen `5`, 4K pages).

## Build Requirements

- **Clang / LLD / LLVM** 20+ (`LLVM=-20 LLVM_IAS=1` or Android Clang 22)
- **`pahole` >= 1.30** (Linux 6.18 BTF exceeds 4096 per-CPU variables; distro `pahole 1.25` will fail BTF generation)
- Standard kernel build dependencies (`bc`, `bison`, `flex`, `libssl-dev`, `libelf-dev`, `libdw-dev`, `python3`)

## Building

```bash
export ARCH=arm64
export LLVM=-20
export LLVM_IAS=1
export PAHOLE=/usr/local/bin/pahole

make O=out violin_defconfig
make O=out \
  KBUILD_GENDWARFKSYMS_STABLE=1 \
  LOCALVERSION="" \
  KCFLAGS="-D__ANDROID_COMMON_KERNEL__" \
  -j"$(nproc)" Image modules
```

> **Important**: `KBUILD_GENDWARFKSYMS_STABLE=1` is required to match the stock `OS4.0.6.0` GKI symbol CRCs (6,238 / 6,238 exact match across all 139 `vendor_boot` modules).

## Repacking & Flashing (`boot.img` v4)

Stock `boot.img` on `OS4.0.6.0.XOTCNXM` is an uncompressed Android Boot Image v4 (`ramdisk_size = 0`). Replace the kernel payload with `out/arch/arm64/boot/Image` while preserving the stock v4 header (`os_version`, `cmdline`, `reserved`), then flash only the active boot slot:

```bash
# Always back up your stock boot.img first!
fastboot flash boot_a boot-6.18.21-violin.img
fastboot reboot
```

## Verification Status (`OS4.0.6.0.XOTCNXM`)

- Boots to HyperOS 4 desktop (`sys.boot_completed=1`, 0 crash logs)
- Display & GPU: ARM Mali-G925-Immortalis (OpenGL ES 3.2), 3200x2136 @ 120Hz (30–144Hz + HDR)
- Wi-Fi, Bluetooth (Xiaomi Focus Pen Pro), Touch, Keyboard, Audio, Battery/Charging, and 6 Camera devices verified working
