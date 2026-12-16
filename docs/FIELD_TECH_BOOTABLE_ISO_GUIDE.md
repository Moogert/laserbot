# Field-Technician Bootable Appliance ISO & USB Deployment Guide

This guide covers building, SHA-256 verifying, and booting the **LaserBot (`Big-Boi-Laser`) Ubuntu 24.04 LTS Field Appliance ISO** so field technicians can deploy identical, zero-configuration controller PCs across shop bays—or boot into a **RAM-only diagnostic session** without touching an existing hard drive.

---

## 1. Two Field-Ready Boot Options (`usb_boot/build_field_iso.sh`)

| Artifact | Size | How Field Techs Use It | Build Command (Ubuntu 24.04 / WSL) |
| :--- | :---: | :--- | :--- |
| **`laserbot-ubuntu2404-field-seed.iso`** (`CIDATA`) | `~8–25 MB` | Plug **any stock Ubuntu 24.04 Live USB** into USB Port 1 + this **Seed USB** (or VMware CD-ROM #2) into Port 2 → Ubuntu auto-discovers `CIDATA` and installs the full LaserBot stack offline! | `bash usb_boot/build_field_iso.sh --seed-only` |
| **`laserbot-ubuntu-24.04.1-field-amd64.iso`** (`LASERBOT_2404_RT`) | `~2.7 GB` | **Single-USB-Stick Hybrid UEFI + Legacy BIOS** appliance image with custom GRUB menu (`1. Automated Appliance Install` or `2. RAM-Only Live Bench Diagnostics`). | `bash usb_boot/build_field_iso.sh --download-ubuntu-2404` *(or `--base-iso=/path/to/ubuntu.iso`)* |

> [!IMPORTANT]
> **Hard Drive Safety Interlock Built Into `autoinstall/user-data`:**
> Even in `1. Automated Appliance Install` mode, `interactive-sections: [storage]` is explicitly enabled so the installer **always pauses on the disk-selection screen** for 1-click confirmation—preventing a technician from ever accidentally wiping a personal laptop if left plugged into USB on reboot!
> Choosing GRUB option **`2. LaserBot Live Bench Diagnostics — RAM-Only (`toram`)`** loads the OS into RAM and mounts **zero** internal drives.

---

## 2. What Every Field Appliance Pre-Configures Out of the Box

1. **Pre-Built Sandy-Bridge-Safe (`-march=sandybridge`) C++20 Binaries (`/opt/laserbot`):**
   * `operator_server` (`127.0.0.1:48220` tokenized WebGL HMI + `CALIB` 24-ring auto-lock)
   * `synthetic_pipeline_tests` (`50 / 50` automated C++20 hardware & safety assertions)
   * `ursim_controller_harness.py` (`TCP 29999 / 30002 / 30003` URSim & UR12e streaming verifier)
2. **Zero-Sudo Hardware `udev` Rules (`/etc/udev/rules.d/99-revopoint-miraco.rules`):**
   * Grants `video` + `plugdev` permissions to **Revopoint MIRACO (`VID 0x2207`)** and forces `power/control="on"` (disables Linux USB autosuspend so the `850 nm` VCSEL projector never sleeps mid-shift).
   * Binds isolated FTDI/CP210x `USB-RS485` adapters to persistent `/dev/ttyRelFar485` (`CN4.Pin2/3`).
3. **Deterministic `500 Hz` Real-Time Kernel & Scheduling (`laserbot-hmi.service`):**
   * Installs `linux-lowlatency`, pins `operator_server` to `CPUAffinity=2-7`, `CPUSchedulingPolicy=fifo` (`Priority=80`), and unlocks `LimitMEMLOCK=infinity` (`CAP_SYS_NICE`, `CAP_IPC_LOCK`).
4. **Dual-NIC Shop Network (`/etc/netplan`):**
   * Primary robot LAN (`enp*s0`): Static **`192.168.56.1/24`** (pairs directly with `UR12e` Control Box `192.168.56.101`).
   * Secondary shop LAN: `DHCP` with `ufw` blocking inbound ports except SSH (`operator_server` stays bound strictly to `127.0.0.1`).
5. **Security & Kernel Integrity (`--with-gpu-unlock` Disabled by Default):**
   * Out-of-tree GPU kernel binary patching remains **OFF** (`GPU_UNLOCK_DISABLED_SAFE_DEFAULT=1`) to preserve UEFI Secure Boot and Class-4 laser controller stability.

---

## 3. Flashing to a Field USB Stick on Windows (Rufus / BalenaEtcher)

1. Verify the ISO checksum in PowerShell before flashing:
   ```powershell
   powershell -ExecutionPolicy Bypass -File .\usb_boot\Verify-And-Stage-Field-ISO.ps1
   ```
2. Open **Rufus (`≥ 4.4`)** or **BalenaEtcher**:
   * Select `usb_boot\dist\laserbot-ubuntu-24.04.1-field-amd64.iso` (single-stick) or `laserbot-ubuntu2404-field-seed.iso`.
   * If Rufus prompts **"ISOHybrid image detected"**, select **Write in DD Image mode (Recommended)** so Ubuntu 24.04's GPT/UEFI + `/laserbot_payload` partitions remain bit-for-bit identical to the SHA-256 manifest.
3. Boot the target cell PC (`F9` on HP Z820 / `F12` on Dell IPC), select the UEFI USB stick, and run the post-boot smoke check:
   ```bash
   /opt/laserbot/robotics-rt/build_linux/synthetic_pipeline_tests --test-data /opt/laserbot/robotics-rt/test_data
   systemctl status laserbot-hmi.service
   ```
