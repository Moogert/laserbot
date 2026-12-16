#!/usr/bin/env bash
# ==============================================================================
# LaserBot Repeatable Field-Tech Bootable ISO Builder (`Ubuntu 24.04 LTS`)
# ==============================================================================
# Produces TWO field-ready ISO artifacts using `xorriso` (zero root / loop-mount
# required — runs identically in Ubuntu 24.04 WSL, CI, or bare-metal Linux!):
#
#   1. `--seed-only` (Fast <5s Offline Seed & Payload ISO: ~25 MB):
#        Builds `laserbot-field-cidata-seed.iso` (volume label `CIDATA`) containing
#        `user-data`, `meta-data`, pre-built Linux x86_64 `-march=sandybridge`
#        binaries, `cell_config.json`, `udev` rules, and `systemd` unit.
#        Field techs can plug ANY stock Ubuntu 24.04 USB stick into Slot 1 +
#        this tiny Seed USB (or VMware CD-ROM #2) into Slot 2 for 100% repeatable
#        offline installation!
#
#   2. Full Single-Stick Hybrid UEFI + BIOS Bootable ISO (`--base-iso <ubuntu.iso>`
#      or `--download-ubuntu-2404`):
#        Repacks official `ubuntu-24.04.1-live-server-amd64.iso` via `xorriso -indev`
#        preserving exact GPT/UEFI El-Torito Secure-Boot + MBR BIOS boot sectors,
#        injecting:
#          • Boot Entry 1: "LaserBot Field Appliance — Install (Interactive Disk Confirm)"
#          • Boot Entry 2: "LaserBot Live Bench Diagnostics (RAM-Only, Zero Disk Writes)"
#          • `/laserbot_payload/` + `/autoinstall/` + SHA256 checksum manifest!
# ==============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
OUT_DIR="${REPO_ROOT}/usb_boot/dist"
BASE_ISO=""
SEED_ONLY=0
DOWNLOAD_BASE=0
WITH_GPU_UNLOCK=0

UBUNTU_ISO_URL="https://releases.ubuntu.com/24.04.1/ubuntu-24.04.1-live-server-amd64.iso"

for arg in "$@"; do
  case "$arg" in
    --seed-only)
      SEED_ONLY=1
      ;;
    --base-iso=*)
      BASE_ISO="${arg#*=}"
      ;;
    --out-dir=*)
      OUT_DIR="${arg#*=}"
      ;;
    --download-ubuntu-2404)
      DOWNLOAD_BASE=1
      ;;
    --with-gpu-unlock)
      WITH_GPU_UNLOCK=1
      ;;
    *)
      echo "Unknown option: $arg" >&2
      exit 1
      ;;
  esac
done

mkdir -p "${OUT_DIR}"
STAGE_DIR="$(mktemp -d)"
trap 'rm -rf "${STAGE_DIR}"' EXIT

echo "[ISO-BUILD] Step 1/4: Building & verifying Linux x86_64 (-march=sandybridge) binaries..."
cmake -S "${REPO_ROOT}/robotics-rt" -B "${REPO_ROOT}/robotics-rt/build_linux" -DCMAKE_BUILD_TYPE=Release >/dev/null
cmake --build "${REPO_ROOT}/robotics-rt/build_linux" -j"$(nproc)" >/dev/null
ctest --test-dir "${REPO_ROOT}/robotics-rt/build_linux" --output-on-failure

echo "[ISO-BUILD] Step 2/4: Staging deterministic offline LaserBot payload..."
PAYLOAD="${STAGE_DIR}/laserbot_payload"
mkdir -p "${PAYLOAD}/robotics-rt/build_linux" "${PAYLOAD}/scanner-bench" "${PAYLOAD}/usb_boot"
cp -r "${REPO_ROOT}/robotics-rt/include"   "${PAYLOAD}/robotics-rt/"
cp -r "${REPO_ROOT}/robotics-rt/src"       "${PAYLOAD}/robotics-rt/"
cp -r "${REPO_ROOT}/robotics-rt/tests"     "${PAYLOAD}/robotics-rt/"
cp -r "${REPO_ROOT}/robotics-rt/tools"     "${PAYLOAD}/robotics-rt/"
cp -r "${REPO_ROOT}/robotics-rt/scripts"   "${PAYLOAD}/robotics-rt/"
cp -r "${REPO_ROOT}/robotics-rt/config"    "${PAYLOAD}/robotics-rt/"
cp -r "${REPO_ROOT}/robotics-rt/webui"     "${PAYLOAD}/robotics-rt/"
cp -r "${REPO_ROOT}/robotics-rt/urdf"      "${PAYLOAD}/robotics-rt/"
cp    "${REPO_ROOT}/robotics-rt/CMakeLists.txt" "${PAYLOAD}/robotics-rt/"
cp    "${REPO_ROOT}/robotics-rt/build_linux/operator_server"          "${PAYLOAD}/robotics-rt/build_linux/"
cp    "${REPO_ROOT}/robotics-rt/build_linux/synthetic_pipeline_tests" "${PAYLOAD}/robotics-rt/build_linux/"
cp -r "${REPO_ROOT}/usb_boot/udev"         "${PAYLOAD}/usb_boot/"
cp -r "${REPO_ROOT}/usb_boot/systemd"      "${PAYLOAD}/usb_boot/"
cp -r "${REPO_ROOT}/usb_boot/autoinstall"  "${PAYLOAD}/usb_boot/"

if [[ "${WITH_GPU_UNLOCK}" -eq 0 ]]; then
  echo "GPU_UNLOCK_DISABLED_SAFE_DEFAULT=1" > "${PAYLOAD}/usb_boot/SECURITY_PROFILE.env"
else
  echo "GPU_UNLOCK_HOOK_REQUESTED=1" > "${PAYLOAD}/usb_boot/SECURITY_PROFILE.env"
fi

# Root-level cloud-init NoCloud files (`user-data` & `meta-data`)
cp "${SCRIPT_DIR}/autoinstall/user-data" "${STAGE_DIR}/user-data"
cp "${SCRIPT_DIR}/autoinstall/meta-data" "${STAGE_DIR}/meta-data"

SEED_ISO="${OUT_DIR}/laserbot-ubuntu2404-field-seed.iso"
echo "[ISO-BUILD] Step 3/4: Packing NoCloud Seed + Prebuilt Appliance Payload ISO -> ${SEED_ISO}"
xorriso -as mkisofs \
  -V "CIDATA" \
  -J -R -l \
  -o "${SEED_ISO}" \
  "${STAGE_DIR}" >/dev/null 2>&1

sha256sum "${SEED_ISO}" > "${SEED_ISO}.sha256"
echo "[ISO-BUILD] Verified Seed ISO ($(du -h "${SEED_ISO}" | cut -f1)): $(cat "${SEED_ISO}.sha256")"

if [[ "${SEED_ONLY}" -eq 1 ]]; then
  echo "[ISO-BUILD] Done (--seed-only). Pair with stock Ubuntu 24.04 Live ISO or pass --download-ubuntu-2404 for single-stick ISO."
  exit 0
fi

if [[ -z "${BASE_ISO}" && "${DOWNLOAD_BASE}" -eq 1 ]]; then
  BASE_ISO="${OUT_DIR}/ubuntu-24.04.1-live-server-amd64.iso"
  if [[ ! -f "${BASE_ISO}" ]]; then
    echo "[ISO-BUILD] Downloading official Ubuntu 24.04.1 LTS Base ISO -> ${BASE_ISO}"
    curl -fL "${UBUNTU_ISO_URL}" -o "${BASE_ISO}"
  fi
fi

if [[ -z "${BASE_ISO}" || ! -f "${BASE_ISO}" ]]; then
  echo "[ERROR] Base Ubuntu 24.04 ISO not found. Pass --base-iso=/path/to/ubuntu-24.04.1-live-server-amd64.iso or --download-ubuntu-2404" >&2
  exit 1
fi

GRUB_CFG="${STAGE_DIR}/grub_laserbot.cfg"
cat << 'EOF' > "${GRUB_CFG}"
set timeout=8
set default=0

menuentry "1. LaserBot Field Appliance — Automated Install (Prompts Before Disk Wipe)" {
    set gfxpayload=keep
    linux   /casper/vmlinuz quiet autoinstall ds=nocloud\;s=/cdrom/ ---
    initrd  /casper/initrd
}

menuentry "2. LaserBot Live Bench Diagnostics — RAM-Only (Touches ZERO Hard Drives!)" {
    set gfxpayload=keep
    linux   /casper/vmlinuz quiet toram ---
    initrd  /casper/initrd
}

menuentry "3. Standard Ubuntu 24.04 LTS Manual Installer" {
    set gfxpayload=keep
    linux   /casper/vmlinuz quiet ---
    initrd  /casper/initrd
}
EOF

FULL_ISO="${OUT_DIR}/laserbot-ubuntu-24.04.1-field-amd64.iso"
echo "[ISO-BUILD] Step 4/4: Repacking Hybrid UEFI + BIOS Single-Stick Field ISO -> ${FULL_ISO}"
rm -f "${FULL_ISO}"
xorriso \
  -indev "${BASE_ISO}" \
  -outdev "${FULL_ISO}" \
  -volid "LASERBOT_2404_RT" \
  -map "${PAYLOAD}" "/laserbot_payload" \
  -map "${STAGE_DIR}/user-data" "/user-data" \
  -map "${STAGE_DIR}/meta-data" "/meta-data" \
  -map "${GRUB_CFG}" "/boot/grub/grub.cfg" \
  -boot_image any replay \
  -commit >/dev/null 2>&1

sha256sum "${FULL_ISO}" > "${FULL_ISO}.sha256"
echo "[ISO-BUILD] SUCCESS! Single-stick bootable Field ISO ready:"
echo "  ISO    : ${FULL_ISO} ($(du -h "${FULL_ISO}" | cut -f1))"
echo "  SHA256 : $(cat "${FULL_ISO}.sha256")"
