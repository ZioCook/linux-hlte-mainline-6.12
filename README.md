# Samsung Galaxy Note 3 LTE (`SM-N9005` / `hlte`) — Mainline Linux 6.12 + LineageOS 18.1

Mainline **Linux 6.12.121** kernel for the Samsung Galaxy Note 3 LTE (`hlte`, Snapdragon 800 MSM8974), paired with **LineageOS 18.1** (uncompressed EROFS) and a patched **`lk2nd`** bootloader ([`ZioCook/lk2nd-hlte`](https://github.com/ZioCook/lk2nd-hlte)).

## Branches
- **`hlte-6.12.121`** — clean mainline kernel (no root) + stripped recovery kernel fragment (`hlte_recovery.fragment`).
- **`hlte-6.12.121-ksu`** — same as above + 1 commit adding ARM32 **KernelSU** (`v32716`).

## What Works
- Display (1080p AMOLED), touch, capacitive keys, Wacom S-Pen
- Adreno 330 GPU (Mesa Freedreno) & Venus hardware video
- Audio (speaker, earpiece, headphones, mic via ADSP + WCD9320)
- Wi-Fi, Bluetooth, Modem & 3D GPS, NFC, IR Blaster, USB (ADB/MTP)
- Rear (`IMX135`) & Front (`S5K6B2YX`) cameras
- Sensors (SSP), battery & charging
- Mainline 6.12 LineageOS Recovery (`Format Cache` keeps `/cache/extlinux/` safe, and reboot to recovery/bootloader works from Android too)

## Known Issues
- Rear camera autofocus is currently fixed (VCM actuator not wired up yet).
- Multi-day deep sleep (`s2idle`) still needs some tuning.

## How to Install (from scratch)
Grab the files from the **[Releases](https://github.com/ZioCook/linux-hlte-mainline-6.12/releases)** page:

1. **Flash `lk2nd`** (goes on both `boot` and `recovery`):
   - **Odin (Download Mode: `Vol Down + Home + Power`):** put `lk2nd-msm8974-hlte-odin.tar` in **AP** and hit Start.
   - *(Or via fastboot if you already have `lk2nd`: `fastboot flash lk2nd lk2nd-msm8974-hlte.img` and `fastboot flash recovery lk2nd-msm8974-hlte-recovery.img`.)*
2. **Boot the 6.12 Recovery once:**
   - Hold `Vol Down` on power-on to enter `lk2nd` fastboot, then run:
     ```bash
     fastboot boot hlte-recovery-6.12.img
     ```
3. **Format data & flash the ROM:**
   - In Recovery: **Factory Reset → Format data / factory reset**.
   - Go to **Apply Update → Apply from ADB** and run:
     ```bash
     adb sideload lineage-18.1-hlte-mainline-6.12.121-signed.zip
     ```
4. **Optional — KernelSU (root):**
   - Sideload `kernel-hlte-6.12.121-ksu-signed.zip` from Recovery, then install `KernelSU-Manager-v32716-hlte.apk` (included in the Release assets).
   - To go back to vanilla (no root), just sideload `kernel-hlte-6.12.121-vanilla-signed.zip`.
5. **Reboot system now** and enjoy!

## Building the Kernel Yourself
Built with **Clang 23 + LLD 23** (`ARCH=arm LLVM=-23 LLVM_IAS=1 KCFLAGS="-mcpu=krait"`, `--disable STACKPROTECTOR_PER_TASK`). See [`.github/workflows/build-kernel.yml`](.github/workflows/build-kernel.yml) for the exact build steps.
