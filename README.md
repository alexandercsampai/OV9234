# OV9234 IR Camera & Illuminator Driver

Out-of-tree Linux drivers and IPU6 patches for the **OmniVision OV9234** monochrome IR camera (`OVTI9234`) and **TI LM3644** IR flood illuminator (`INT347D`) found on the Lenovo ThinkPad X1 Carbon Gen 11 (Intel IPU6-v3) alongside the OV2740 RGB webcam.

Tested on Fedora 45 (`7.3.10-300.fc45.x86_64`) with libcamera, PipeWire, and Gaze face authentication. Still experimental; this project was partly built with AI.

## Requirements

- Kernel headers (`kernel-devel` on Fedora, `linux-headers-$(uname -r)` on Debian/Ubuntu)
- `make`, `gcc`, `python3`, `curl`
- Optional for testing: `libcamera-tools` (`cam`), `gstreamer1-plugins-good`, `gstreamer1-plugin-libcamera`

## Install (Secure Boot disabled)

```bash
git clone https://github.com/alexandercsampai/OV9234.git
cd OV9234
chmod +x patch-ipu6-ov9234.sh patch-ipu6-isys-1lane.sh installer.sh

./patch-ipu6-ov9234.sh
./patch-ipu6-isys-1lane.sh
./installer.sh
sudo reboot
```

The scripts build and install all four modules into `/lib/modules/$(uname -r)/updates/`. A reboot is needed on first install so the patched `ipu-bridge.ko` initializes cleanly at boot alongside the RGB camera.

## Install (Secure Boot enabled)

The scripts automatically sign all four `.ko` modules when Secure Boot is active, using the DKMS MOK keypair at `/var/lib/dkms/mok.key` and `/var/lib/dkms/mok.pub`.

1. Verify you have an enrolled MOK key (if `dkms` is installed, this keypair usually already exists):

```bash
mokutil --test-key /var/lib/dkms/mok.pub
```

If it says the key is not yet enrolled, enroll it once and reboot to complete enrollment in the blue MOK Manager screen:

```bash
sudo mokutil --import /var/lib/dkms/mok.pub
sudo reboot
```

*(If `/var/lib/dkms/mok.key` does not exist yet, generate it first with `sudo dkms generate_mok` or `openssl req -new -x509 -newkey rsa:2048 -keyout /var/lib/dkms/mok.key -outform DER -out /var/lib/dkms/mok.pub -nodes -days 36500 -subj "/CN=DKMS module signing key/"`.)*

2. Once enrolled, clone, run the install scripts, and reboot:

```bash
git clone https://github.com/alexandercsampai/OV9234.git
cd OV9234
chmod +x patch-ipu6-ov9234.sh patch-ipu6-isys-1lane.sh installer.sh

./patch-ipu6-ov9234.sh
./patch-ipu6-isys-1lane.sh
./installer.sh
sudo reboot
```

## Test

Check that the sensor and IR illuminator probed cleanly:

```bash
sudo dmesg | grep -iE 'ov9234|OVTI9234|lm3644|INT347D'
cam -l
```

You should see both cameras listed (`\_SB_.PC00.LNK0` for OV9234 IR, `\_SB_.PC00.LNK1` for OV2740 RGB).

Open a live 720p IR preview (both IR LEDs turn on automatically while streaming and turn off on close):

```bash
gst-launch-1.0 libcamerasrc camera-name='\\_SB_.PC00.LNK0' src::stream-role=raw \
  ! video/x-raw,format=GRAY8,width=1280,height=720 ! videoconvert ! autovideosink
```

## Face Authentication (Gaze)

In Gaze Settings:
- **RGB camera source**: `Primary camera` (OV2740)
- **IR camera source**: `Built-in Front Camera` (`pipewiresrc target-object=libcamera_input.__SB_.PC00.LNK0`)
- Leave `emitter_enabled = false` in `/etc/gaze/config.toml` — the kernel triggers the LM3644 IR LEDs automatically whenever the OV9234 streams.

Restart `gazed` after reloading the driver (`sudo systemctl restart gazed`).

## Kernel Updates & Uninstall

After a kernel update, boot into the new kernel, re-run the three scripts, and reboot once:

```bash
./patch-ipu6-ov9234.sh && ./patch-ipu6-isys-1lane.sh && ./installer.sh && sudo reboot
```

Once booted with the patched `ipu-bridge.ko`, `./installer.sh` hot-reloads `ov9234.ko` and `lm3644_ir.ko` live without needing a reboot.

To uninstall all override modules and revert to stock kernel modules:

```bash
sudo rm -f /lib/modules/$(uname -r)/updates/{ov9234,lm3644_ir,ipu-bridge,intel-ipu6-isys}.ko
sudo depmod -a
```

## How It Works

Four modules work together to bring up the IR camera alongside the existing OV2740 RGB sensor on Intel IPU6:

1. **`ipu-bridge.ko` (`patch-ipu6-ov9234.sh`)** — Adds `IPU_SENSOR_CONFIG("OVTI9234", 1, 180000000)` to the mainline Intel IPU bridge so ACPI/INT3472 binds the sensor's MIPI CSI-2 endpoint (1 lane, 180 MHz DDR / 360 Mbps) to IPU6 `CSI2 0` alongside `INT3474` on `CSI2 1`.
2. **`intel-ipu6-isys.ko` (`patch-ipu6-isys-1lane.sh`)** — Patches `ipu6-isys-mcd-phy.c` so 1-lane Port B (`CSI2 0`) uses `x2_port1_config_regs` instead of the broken `x1_port1_config_regs` table (`intel/ipu6-drivers#475`), allowing the IPU6 receiver to lock onto 1-lane MIPI packets.
3. **`ov9234.ko` (`ov9234.c`)** — V4L2 subdev + Media Controller driver using `v4l2-cci`. Dynamically computes the PLL multiplier from the host XVCLK (19.2 MHz -> x75 for 720 MHz VCO), initializes the `0x9734` silicon analog/VFIFO/MIPI/BLC/DPC tables, and streams 1280x720 monochrome at 30 fps (`Y8_1X8` / `GRAY8` default, `Y10_1X10` optional). Fires the `"ov9234-streaming"` Linux LED trigger on stream start/stop.
4. **`lm3644_ir.ko` (`lm3644_ir.c`)** — I2C LED driver for `INT347D` (TI LM3644 at `0x63` on the same LJCA I2C bus). Registers `/sys/class/leds/ov9234::ir_illuminator` bound to the `"ov9234-streaming"` trigger, driving both IR LED channels in torch mode only while the sensor is actively streaming and forcing standby on stop, suspend, or unload.
