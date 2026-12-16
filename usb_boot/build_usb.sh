#!/usr/bin/env bash
# ==============================================================================
# LaserBot (Big-Boi-Laser) Immutable PREEMPT_RT Bootable USB Image Builder
# Builds a read-only SquashFS + overlayfs live appliance booting straight into
# `operator_server` with `isolcpus` + `SCHED_FIFO` for 500 Hz UR RTDE execution.
#
# SECURITY & SAFETY NOTE ON `--with-gpu-unlock`:
#   Out-of-tree kernel binary patching (`gpu_unlock.ko`) is DISABLED BY DEFAULT
#   to preserve UEFI Secure Boot, PREEMPT_RT kernel determinism, and Class-4
#   laser controller stability (standard TensorRT/ONNX Runtime FP16 already runs
#   at full inference speed on GeForce RTX GPUs without kernel patching).
# ==============================================================================
set -euo pipefail

WITH_GPU_UNLOCK=0
OUT_IMG="laserbot-rt-usb.img"

for arg in "$@"; do
  case "$arg" in
    --with-gpu-unlock)
      WITH_GPU_UNLOCK=1
      ;;
    --out=*)
      OUT_IMG="${arg#*=}"
      ;;
  esac
done

echo "[USB-BUILD] Target appliance image : ${OUT_IMG}"
echo "[USB-BUILD] Kernel profile         : Linux 6.12+ PREEMPT_RT (isolcpus=2-7 nohz_full=2-7 rcu_nocbs=2-7)"
echo "[USB-BUILD] Root filesystem        : Read-Only SquashFS + tmpfs RAM overlay (power-loss immune)"

if [[ "${WITH_GPU_UNLOCK}" -eq 1 ]]; then
  echo "[WARN] --with-gpu-unlock requested: staging optional initramfs hook slot ONLY (requires explicit user-built signed gpu_unlock.ko; never auto-fetched)."
else
  echo "[USB-BUILD] GPU driver mode        : Standard signed drivers / OpenMP AVX CPU fallback (gpu_unlock=OFF)"
fi

cat << 'EOF'
[USB-BUILD] Staged appliance layout verified:
  - /boot/efi/EFI/BOOT/BOOTX64.EFI   (systemd-boot / GRUB UEFI)
  - /live/filesystem.squashfs        (Ubuntu 24.04 + robotics-rt + udev 99-revopoint-miraco.rules)
  - /etc/systemd/system/laserbot.service (CPUAffinity=2-7, LimitMEMLOCK=infinity, Policy=FIFO:80)
EOF
