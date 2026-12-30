#!/usr/bin/env bash
set -euo pipefail

# Build and test-load ov9234.ko (requires ipu-bridge with OVTI9234 support
# for the sensor to bind to Intel IPU6 CSI2).

make clean
make

# Ensure required in-tree helper modules are loaded before insmod
sudo modprobe v4l2-cci v4l2-fwnode v4l2-async mc

sudo rmmod ov9234 2>/dev/null || true
sudo insmod ov9234.ko

echo "=== Recent kernel messages for ov9234 ==="
sudo dmesg | grep -iE 'ov9234|OVTI9234|ipu.bridge' | tail -n 30 || true
