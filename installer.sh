#!/usr/bin/env bash
# Fast rebuild, MOK-sign, and live hot-reload for ov9234.ko and lm3644_ir.ko
# (no reboot needed once patched ipu-bridge.ko & intel-ipu6-isys.ko are loaded).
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
    sudo "$SIGN_FILE" sha256 "$MOK_KEY" "$MOK_CERT" lm3644_ir.ko
fi

sudo install -m 0644 ov9234.ko "${UPDATES_DIR}/ov9234.ko"
sudo install -m 0644 lm3644_ir.ko "${UPDATES_DIR}/lm3644_ir.ko"
sudo depmod -a "$KVER"

# Only live-reload if patched ipu-bridge already created the OVTI9234 node at boot
if ! ls /sys/kernel/software_nodes/ 2>/dev/null | grep -q '^OVTI9234'; then
    echo "Installed signed ov9234.ko and lm3644_ir.ko into ${UPDATES_DIR}/."
    echo "Patched ipu-bridge is not active yet — reboot now to load all four modules cleanly."
    exit 0
fi

# Release PipeWire/WirePlumber handles so intel_ipu6_isys + ov9234 can reload live
systemctl --user stop wireplumber.service pipewire-pulse.socket pipewire-pulse.service pipewire.socket pipewire.service 2>/dev/null || true
sleep 0.5

# Use rmmod (not modprobe -r) so intel_ipu6 is never recursively unloaded
sudo rmmod lm3644_ir 2>/dev/null || true
sudo rmmod intel_ipu6_psys 2>/dev/null || true
sudo rmmod intel_ipu6_isys 2>/dev/null || true
sudo rmmod ov9234 2>/dev/null || true
sudo modprobe ov9234
sudo modprobe lm3644_ir
sudo modprobe intel_ipu6_isys

systemctl --user start pipewire.socket pipewire-pulse.socket pipewire.service wireplumber.service 2>/dev/null || true

echo "=== Recent kernel messages for ov9234 / lm3644_ir / ipu6 ==="
sudo dmesg | grep -iE 'ov9234|OVTI9234|lm3644|INT347D|ipu6' | tail -n 25 || true
echo "=== IR Illuminator LED sysfs ==="
ls -la /sys/class/leds/ov9234::ir_illuminator/ 2>/dev/null || true
cat /sys/class/leds/ov9234::ir_illuminator/trigger 2>/dev/null || true
