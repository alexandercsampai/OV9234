#!/usr/bin/env bash
# Fast rebuild, MOK-sign, and live hot-reload for ov9234.ko (no reboot needed
# once patched ipu-bridge.ko is already loaded and MOK key is enrolled).
set -euo pipefail

KVER="$(uname -r)"
UPDATES_DIR="/lib/modules/${KVER}/updates"
SIGN_FILE="/usr/src/kernels/${KVER}/scripts/sign-file"
MOK_KEY="/var/lib/dkms/mok.key"
MOK_CERT="/var/lib/dkms/mok.pub"

make clean
make

if mokutil --sb-state 2>/dev/null | grep -qi "SecureBoot enabled"; then
    sudo "$SIGN_FILE" sha256 "$MOK_KEY" "$MOK_CERT" ov9234.ko
fi

sudo install -m 0644 ov9234.ko "${UPDATES_DIR}/ov9234.ko"
sudo depmod -a "$KVER"

# Release PipeWire/WirePlumber handles so intel_ipu6_isys + ov9234 can reload live
systemctl --user stop wireplumber.service pipewire-pulse.socket pipewire-pulse.service pipewire.socket pipewire.service 2>/dev/null || true
sleep 0.5

sudo modprobe -r intel_ipu6_psys 2>/dev/null || true
sudo modprobe -r intel_ipu6_isys ov9234
sudo modprobe ov9234
sudo modprobe intel_ipu6_isys

systemctl --user start pipewire.socket pipewire-pulse.socket pipewire.service wireplumber.service 2>/dev/null || true

echo "=== Recent kernel messages for ov9234 / ipu6 ==="
sudo dmesg | grep -iE 'ov9234|OVTI9234|ipu6' | tail -n 20 || true
