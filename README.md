# Linux 6.12 Mainline Kernel for Samsung Galaxy Note 3 LTE (`hlte` / `SM-N9005`)

Mainline **Linux 6.12.y LTS** kernel tree and automated CI builds for the **Samsung Galaxy Note 3 LTE (`SM-N9005` / `hlte`, Qualcomm Snapdragon 800 MSM8974)** running **LineageOS 18.1 (uncompressed EROFS)** with **`lk2nd`** (`extlinux`).

## Branches

| Branch | Description |
| :--- | :--- |
| **`hlte-6.12.121`** | Clean mainline `Linux 6.12.121` kernel + `hlte` DTS/drivers + stripped recovery fragment (`hlte_recovery.fragment`), **vanilla (no root)**. |
| **`hlte-6.12.121-ksu`** | `hlte-6.12.121` + 1 isolated commit integrating patched ARM32 **KernelSU** (`backslashxx/KernelSU @ cbc0b49`, manager version `v32716`). |

> **Bootloader source:** patched `lk2nd` sources (`extlinux` recovery boot, `PON_SOFT_RB_SPARE` reboot-mode, `androidboot.mode=charger` filter, 48 MiB boot window margin) are published in [`ZioCook/lk2nd-hlte`](https://github.com/ZioCook/lk2nd-hlte).

---

## Hardware Status

### Working
- **Display & Touch:** Samsung S6E3FA0 1080p AMOLED panel (`drm/msm` MDP5 + DSI command mode), Synaptics RMI4 touchscreen, capacitive touchkeys (`tm2-touchkey`), Wacom S-Pen (`wacom_hlte`).
- **GPU & Video:** Adreno 330 (`freedreno` / Mesa FD330, `qcom_iommu`, `devfreq`), Qualcomm Venus hardware video decode/encode.
- **Audio:** Qualcomm QDSP6 ADSP + SLIMbus + WCD9320 Taiko codec (`hlte-taiko`: speaker, earpiece, headphones, microphones).
- **Connectivity & Location:** Wi-Fi (`brcmfmac` BCM4339), Bluetooth (`hci_bcm`), Modem/MPSS & 3D GPS (`remoteproc` + `qrtr` + `rmtfs`), NFC (`bcm2079x_hlte`), IR Blaster (`ice4_ir_hlte`), USB Gadget (MTP / ADB).
- **Cameras:** Rear Sony `IMX135` (`2104x1560` RAW10P, Bayer `RGGB`) and Front Samsung `S5K6B2YX` (`1936x1090` RAW10P, Bayer `GRBG`) via mainline `qcom-camss` + `i2c-qcom-cci`.
- **Power & Sensors:** MAX77803 charger + haptic motor, MAX17040 fuel gauge + PM8941 VADC battery temperature, Samsung Sensor Hub (`ssp_hlte`, 10 IIO sensors).
- **Recovery & Reboot:** Mainline 6.12 stripped LineageOS Recovery (`5.5 MB` kernel + separate `7.9 MB` ramdisk), `/cache/extlinux/` preserved on *Format Cache*, `adb reboot recovery` / `adb reboot bootloader` and LineageOS power-menu reboots via PM8941 `PON_SOFT_RB_SPARE`.

### Known Limitations
- **Rear Camera VCM Autofocus:** Rear `IMX135` lens focus is currently fixed (VCM actuator bring-up in progress).
- **Deep Sleep (`s2idle`):** Extended multi-day idle deep sleep still needs further tuning.
- **CPU OPP Fallback:** `cpu_opp_table` fallback voltages are tuned for `speed1-pvs2-v0` silicon; slower PVS bins (`pvs0`/`pvs1`) may need slightly higher fallback voltages.

---

## Partition Layout

| Partition | Content |
| :--- | :--- |
| `boot` (`mmcblk0p14`) | `lk2nd-msm8974-hlte.img` (boots `hlte-erofs-native`; menu *Recovery* → `hlte-recovery`) |
| `recovery` (`mmcblk0p15`) | `lk2nd-msm8974-hlte-recovery.img` (`LK2ND_DEFAULT_RECOVERY=1` → `Vol Up + Home + Power` boots LineageOS Recovery 6.12) |
| `cache` (`ext4`) | `/cache/extlinux/` (`zImage_mainline_native`, `zImage_recovery_kernel`, `recovery-ramdisk.cpio.gz`, `qcom-msm8974-samsung-hlte.dtb`, `extlinux.conf`) |
| `system` (`mmcblk0p23`) | LineageOS 18.1 (**uncompressed EROFS**) |
| `userdata` | **F2FS** (formatted natively by LineageOS Recovery 6.12) |

---

## Fresh Installation (from Stock / TWRP)

> **Back up your data first.** Verify all downloaded files against `SHA256SUMS.txt`.

1. **Flash `lk2nd` to `boot` and `recovery`:**
   - **Via Odin (Windows, Download Mode `Vol Down + Home + Power`):** select `lk2nd-msm8974-hlte-odin.tar` in **AP** and click **Start** (flashes both `boot.img` and `recovery.img`).
   - **Or via Heimdall / existing `lk2nd` fastboot:**
     ```bash
     fastboot flash lk2nd lk2nd-msm8974-hlte.img
     fastboot flash recovery lk2nd-msm8974-hlte-recovery.img
     ```
2. **Boot the mainline 6.12 Recovery once via `fastboot boot`:**
   - Enter `lk2nd` Fastboot (`Vol Down` while powering on) and run:
     ```bash
     fastboot boot hlte-recovery-6.12.img
     ```
3. **Format data & sideload the ROM:**
   - In LineageOS 6.12 Recovery: **Factory Reset → Format data / factory reset** (creates native 6.12 F2FS).
   - Select **Apply Update → Apply from ADB**, then on your PC run:
     ```bash
     adb sideload lineage-18.1-hlte-mainline-6.12.121-signed.zip
     ```
   - This flashes `/system` (EROFS) and atomically installs the full `/cache/extlinux/` stack (vanilla kernel + stripped 6.12 recovery + DTB + `extlinux.conf`).
4. **Optional — Enable KernelSU (opt-in root):**
   - Select **Apply Update → Apply from ADB** again and sideload:
     ```bash
     adb sideload kernel-hlte-6.12.121-ksu-signed.zip
     ```
   - Install the compatible **KernelSU Manager** from [`backslashxx/KernelSU`](https://github.com/backslashxx/KernelSU/releases) (compatible with `v32716` / commit `cbc0b49`).
   - To return to vanilla (no root) at any time, sideload `kernel-hlte-6.12.121-vanilla-signed.zip`.
5. Select **Reboot system now**.

---

## Building from Source

Requires **LLVM/Clang 23 + LLD 23** (`apt.llvm.org` `llvm-toolchain-noble-23`):

```bash
# Mainline kernel + DTB (note: never pass KBUILD_LDFLAGS="-O3" on CLI)
make O=out ARCH=arm LLVM=-23 LLVM_IAS=1 hlte_mainline_defconfig
./scripts/config --file out/.config \
  --set-str INITRAMFS_SOURCE "/path/to/trampoline_initramfs" \
  --set-str EXTRA_FIRMWARE "qcom/a330_pm4.fw qcom/a330_pfp.fw" \
  --set-str EXTRA_FIRMWARE_DIR "/path/to/linux-firmware" \
  --disable STACKPROTECTOR_PER_TASK
make O=out ARCH=arm LLVM=-23 LLVM_IAS=1 olddefconfig
make O=out -j$(nproc) ARCH=arm LLVM=-23 LLVM_IAS=1 \
  KCFLAGS="-mcpu=krait" zImage qcom/qcom-msm8974-samsung-hlte.dtb

# Stripped recovery kernel (on hlte-6.12.121)
make O=out_rec ARCH=arm LLVM=-23 LLVM_IAS=1 hlte_mainline_defconfig
KCONFIG_CONFIG=out_rec/.config ./scripts/kconfig/merge_config.sh -m out_rec/.config arch/arm/configs/hlte_recovery.fragment
./scripts/config --file out_rec/.config \
  --set-str INITRAMFS_SOURCE "" --enable BLK_DEV_INITRD --enable RD_GZIP --enable RD_XZ \
  --disable STACKPROTECTOR_PER_TASK
make O=out_rec ARCH=arm LLVM=-23 LLVM_IAS=1 olddefconfig
make O=out_rec -j$(nproc) ARCH=arm LLVM=-23 LLVM_IAS=1 \
  KCFLAGS="-mcpu=krait" zImage
```

---

## Credits
- Linux mainline & `qcom`/`msm8974` contributors
- [`msm8916-mainline/lk2nd`](https://github.com/msm8916-mainline/lk2nd)
- LineageOS project
- [`backslashxx/KernelSU`](https://github.com/backslashxx/KernelSU)
