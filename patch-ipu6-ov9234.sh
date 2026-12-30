#!/usr/bin/env bash
# ==============================================================================
# patch-ipu6-ov9234.sh
# Builds and installs an override mainline `ipu-bridge.ko` with OmniVision
# OV9234 (ACPI HID: OVTI9234) support, and safely reloads the Intel IPU6 stack
# alongside an existing RGB camera (e.g. OV2740 / INT3474 on ThinkPad X1C11).
#
# Usage:
#   ./patch-ipu6-ov9234.sh [/path/to/ipu-bridge.c | /path/to/kernel-src-tree]
#
# If no path is given, the script searches common local kernel source paths
# and can fetch the exact matching upstream `ipu-bridge.c` from kernel.org.
# ==============================================================================

set -euo pipefail

readonly RED='\033[0;31m'
readonly GREEN='\033[0;32m'
readonly YELLOW='\033[1;33m'
readonly BLUE='\033[0;34m'
readonly CYAN='\033[0;36m'
readonly NC='\033[0m'

log_info()    { echo -e "${BLUE}[INFO]${NC} $*"; }
log_success() { echo -e "${GREEN}[SUCCESS]${NC} $*"; }
log_warn()    { echo -e "${YELLOW}[WARN]${NC} $*"; }
log_error()   { echo -e "${RED}[ERROR]${NC} $*" >&2; }

KERNEL_VER="$(uname -r)"
KERNEL_MAJOR_MINOR="$(echo "$KERNEL_VER" | grep -oE '^[0-9]+\.[0-9]+')"
KERNEL_BASE_VER="$(echo "$KERNEL_VER" | grep -oE '^[0-9]+\.[0-9]+\.[0-9]+')"
KDIR="/lib/modules/${KERNEL_VER}/build"
UPDATES_DIR="/lib/modules/${KERNEL_VER}/updates"

REAL_USER="${SUDO_USER:-$USER}"
REAL_UID="$(id -u "$REAL_USER")"
REAL_HOME="$(getent passwd "$REAL_USER" | cut -d: -f6 || echo "$HOME")"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

SUDO=""
if [[ $EUID -ne 0 ]]; then
    if command -v sudo >/dev/null 2>&1; then
        SUDO="sudo"
    else
        log_error "Root privileges or sudo are required."
        exit 1
    fi
fi

if [[ ! -d "$KDIR" ]]; then
    log_error "Kernel headers not found at $KDIR. Install kernel-devel for ${KERNEL_VER}."
    exit 1
fi

# --- 1. Locate or fetch mainline drivers/media/pci/intel/ipu-bridge.c ---------
WORKDIR="$(mktemp -d /tmp/ipu-bridge-ov9234.XXXXXX)"
trap 'rm -rf "$WORKDIR"' EXIT

find_ipu_bridge_src() {
    local input_path="${1:-}"
    local rel="drivers/media/pci/intel/ipu-bridge.c"

    if [[ -n "$input_path" ]]; then
        if [[ -f "$input_path" ]]; then
            echo "$(cd "$(dirname "$input_path")" && pwd)/$(basename "$input_path")"
            return 0
        elif [[ -f "${input_path%/}/$rel" ]]; then
            echo "$(cd "${input_path%/}/$(dirname "$rel")" && pwd)/ipu-bridge.c"
            return 0
        fi
        log_error "Could not locate ipu-bridge.c at: $input_path"
        return 1
    fi

    local candidates=(
        "/usr/src/linux-${KERNEL_VER}/${rel}"
        "/usr/src/linux-${KERNEL_BASE_VER}/${rel}"
        "/usr/src/linux/${rel}"
        "${REAL_HOME}/rpmbuild/BUILD/kernel-${KERNEL_BASE_VER}/linux-${KERNEL_VER}/${rel}"
        "${REAL_HOME}/linux/${rel}"
    )

    for c in "${candidates[@]}"; do
        if [[ -f "$c" ]]; then
            echo "$c"
            return 0
        fi
    done

    return 1
}

SRC_FILE=""
if SRC_FILE="$(find_ipu_bridge_src "${1:-}")"; then
    log_success "Found local ipu-bridge.c: ${CYAN}${SRC_FILE}${NC}"
    cp "$SRC_FILE" "${WORKDIR}/ipu-bridge.c"
else
    log_info "No local kernel source found; fetching mainline ipu-bridge.c for v${KERNEL_BASE_VER}..."
    FETCH_OK=false
    for tag in "v${KERNEL_BASE_VER}" "v${KERNEL_MAJOR_MINOR}" "master"; do
        URL="https://git.kernel.org/pub/scm/linux/kernel/git/stable/linux.git/plain/drivers/media/pci/intel/ipu-bridge.c?h=${tag}"
        log_info "Trying ${CYAN}${URL}${NC}"
        if curl -fsSL "$URL" -o "${WORKDIR}/ipu-bridge.c"; then
            log_success "Downloaded ipu-bridge.c (${tag})."
            FETCH_OK=true
            break
        fi
    done

    if [[ "$FETCH_OK" != true ]]; then
        log_error "Could not download ipu-bridge.c. Pass a local path as argument 1, or run:"
        log_error "  dnf download --source kernel && rpm2cpio kernel-*.src.rpm | cpio -idmv"
        exit 1
    fi
fi

# --- 2. Patch ipu_supported_sensors[] idempotently ----------------------------
TARGET="${WORKDIR}/ipu-bridge.c"

if grep -qE '"OVTI9234"' "$TARGET"; then
    log_warn "OVTI9234 already present in ipu-bridge.c; skipping injection."
else
    log_info "Injecting IPU_SENSOR_CONFIG(\"OVTI9234\", 1, 180000000) into ipu_supported_sensors[]..."
    awk '
    BEGIN { in_table = 0; injected = 0 }
    /ipu_supported_sensors[[:space:]]*\[[[:space:]]*\][[:space:]]*=/ {
        in_table = 1
    }
    in_table && !injected && /IPU_SENSOR_CONFIG/ {
        print "\t/* OmniVision OV9234 (IR/Monochrome 720p, 1-lane 360 Mbps) */"
        print "\tIPU_SENSOR_CONFIG(\"OVTI9234\", 1, 180000000),"
        injected = 1
    }
    { print }
    END {
        if (!injected) exit 42
    }
    ' "$TARGET" > "${WORKDIR}/ipu-bridge.c.patched" || {
        log_error "Failed to find ipu_supported_sensors[] / IPU_SENSOR_CONFIG() anchor in ipu-bridge.c."
        exit 1
    }
    mv "${WORKDIR}/ipu-bridge.c.patched" "$TARGET"
    log_success "Patched ipu-bridge.c successfully."
fi

# --- 3. Build standalone override module ipu-bridge.ko ------------------------
cat > "${WORKDIR}/Makefile" <<'EOF'
obj-m += ipu-bridge.o
EOF

log_info "Building patched ipu-bridge.ko against ${CYAN}${KDIR}${NC}..."
make -C "$KDIR" M="$WORKDIR" modules

if [[ ! -f "${WORKDIR}/ipu-bridge.ko" ]]; then
    log_error "Build succeeded but ipu-bridge.ko was not produced!"
    exit 1
fi
log_success "Built ${WORKDIR}/ipu-bridge.ko"

# Also build ov9234.ko if present alongside this script
if [[ -f "${SCRIPT_DIR}/ov9234.c" && -f "${SCRIPT_DIR}/Makefile" ]]; then
    log_info "Building ov9234.ko in ${CYAN}${SCRIPT_DIR}${NC}..."
    make -C "$SCRIPT_DIR" clean all
fi

# --- 4. Secure Boot Auto-Signing & Install into /lib/modules/<ver>/updates/ ---
SB_ENABLED=false
if command -v mokutil >/dev/null 2>&1 && mokutil --sb-state 2>/dev/null | grep -qi "SecureBoot enabled"; then
    SB_ENABLED=true
fi

SIGN_FILE="/usr/src/kernels/${KERNEL_VER}/scripts/sign-file"
MOK_KEY=""
MOK_CERT=""

if [[ "$SB_ENABLED" == true ]]; then
    if $SUDO test -r "/var/lib/dkms/mok.key" && $SUDO test -r "/var/lib/dkms/mok.pub"; then
        MOK_KEY="/var/lib/dkms/mok.key"
        MOK_CERT="/var/lib/dkms/mok.pub"
    elif $SUDO test -r "/etc/pki/akmods/private/private_key.priv" && $SUDO test -r "/etc/pki/akmods/certs/public_key.der"; then
        MOK_KEY="/etc/pki/akmods/private/private_key.priv"
        MOK_CERT="/etc/pki/akmods/certs/public_key.der"
    fi

    if [[ -n "$MOK_KEY" && -x "$SIGN_FILE" ]]; then
        if mokutil --test-key "$MOK_CERT" 2>/dev/null | grep -qi "not enrolled"; then
            log_warn "MOK certificate ${CYAN}${MOK_CERT}${NC} is NOT yet enrolled in UEFI Secure Boot!"
            log_warn "Enroll it once with:  sudo mokutil --import ${MOK_CERT}  (then reboot & confirm at MOK Manager)."
        fi
        log_info "Secure Boot is ENABLED. Signing modules with ${CYAN}${MOK_KEY}${NC}..."
        $SUDO "$SIGN_FILE" sha256 "$MOK_KEY" "$MOK_CERT" "${WORKDIR}/ipu-bridge.ko"
        if [[ -f "${SCRIPT_DIR}/ov9234.ko" ]]; then
            $SUDO "$SIGN_FILE" sha256 "$MOK_KEY" "$MOK_CERT" "${SCRIPT_DIR}/ov9234.ko"
        fi
        log_success "Signed ipu-bridge.ko and ov9234.ko for Secure Boot."
    else
        log_error "Secure Boot is ENABLED, but no readable MOK keypair was found!"
        log_error "Refusing to install unsigned ipu-bridge.ko (it would break your existing camera on reboot)."
        log_error "Enroll/locate a MOK key (e.g. /var/lib/dkms/mok.{key,pub}) and re-run with sudo."
        exit 1
    fi
fi

log_info "Installing override ipu-bridge.ko to ${CYAN}${UPDATES_DIR}/ipu-bridge.ko${NC}..."
$SUDO mkdir -p "$UPDATES_DIR"
$SUDO install -m 0644 "${WORKDIR}/ipu-bridge.ko" "${UPDATES_DIR}/ipu-bridge.ko"

if [[ -f "${SCRIPT_DIR}/ov9234.ko" ]]; then
    log_info "Installing ov9234.ko to ${CYAN}${UPDATES_DIR}/ov9234.ko${NC}..."
    $SUDO install -m 0644 "${SCRIPT_DIR}/ov9234.ko" "${UPDATES_DIR}/ov9234.ko"
fi

log_info "Updating module dependencies (depmod -a ${KERNEL_VER})..."
$SUDO depmod -a "$KERNEL_VER"

# --- 5. Safe Dual-Camera Reload (Coexisting with Existing RGB Camera) ---------
log_info "Preparing safe IPU6 reload (releasing PipeWire/WirePlumber handles on existing camera)..."

USER_SYSTEMCTL_OK=false
if [[ -S "/run/user/${REAL_UID}/bus" ]]; then
    USER_SYSTEMCTL_OK=true
    log_info "Temporarily stopping wireplumber & pipewire for user '${REAL_USER}'..."
    sudo -u "$REAL_USER" \
        XDG_RUNTIME_DIR="/run/user/${REAL_UID}" \
        DBUS_SESSION_BUS_ADDRESS="unix:path=/run/user/${REAL_UID}/bus" \
        systemctl --user stop wireplumber.service pipewire-pulse.socket pipewire-pulse.service pipewire.socket pipewire.service 2>/dev/null || true
    sleep 1
fi

# NOTE: intel_ipu6_isys holds the V4L2-async module reference on ov2740/ov9234,
# so intel_ipu6_isys MUST be unloaded BEFORE sensor drivers (ov2740/ov9234)!
log_info "Unloading IPU6 and camera modules in strict dependency order..."
UNLOAD_FAILED=false
for mod in intel_ipu6_psys intel_ipu6_isys intel_ipu6 ipu_bridge ov9234 ov2740; do
    if lsmod | awk '{print $1}' | grep -qx "$mod"; then
        if ! $SUDO modprobe -r "$mod" 2>/dev/null; then
            log_warn "Could not unload '${mod}' right now (still in use)."
            if command -v fuser >/dev/null 2>&1; then
                $SUDO fuser -v /dev/media0 /dev/video* /dev/v4l-subdev* 2>&1 || true
            fi
            UNLOAD_FAILED=true
            break
        fi
    fi
done

if [[ "$UNLOAD_FAILED" == true ]]; then
    log_warn "Signed modules are installed in ${UPDATES_DIR}/ and will take effect cleanly on reboot."
    if [[ "$USER_SYSTEMCTL_OK" == true ]]; then
        sudo -u "$REAL_USER" \
            XDG_RUNTIME_DIR="/run/user/${REAL_UID}" \
            DBUS_SESSION_BUS_ADDRESS="unix:path=/run/user/${REAL_UID}/bus" \
            systemctl --user start pipewire.socket pipewire-pulse.socket pipewire.service wireplumber.service 2>/dev/null || true
    fi
    exit 0
fi

log_info "Loading signed ipu_bridge, intel_ipu6, ov2740, and ov9234..."
$SUDO modprobe ipu_bridge
$SUDO modprobe intel_ipu6
$SUDO modprobe ov2740 2>/dev/null || true
$SUDO modprobe ov9234

if [[ "$USER_SYSTEMCTL_OK" == true ]]; then
    log_info "Restarting pipewire & wireplumber for user '${REAL_USER}'..."
    sudo -u "$REAL_USER" \
        XDG_RUNTIME_DIR="/run/user/${REAL_UID}" \
        DBUS_SESSION_BUS_ADDRESS="unix:path=/run/user/${REAL_UID}/bus" \
        systemctl --user start pipewire.socket pipewire-pulse.socket pipewire.service wireplumber.service 2>/dev/null || true
fi

# --- 6. Verification ----------------------------------------------------------
echo ""
log_info "=== Software Nodes Created by ipu-bridge ==="
ls -1 /sys/kernel/software_nodes/ 2>/dev/null || true

echo ""
log_info "=== V4L2 Sensor Subdevices in Media Graph ==="
if command -v media-ctl >/dev/null 2>&1; then
    media-ctl -p 2>/dev/null | grep -A 5 -E 'subtype Sensor|ov9234|ov2740' || true
fi

echo ""
log_info "=== Recent dmesg for ipu-bridge / ov9234 ==="
$SUDO dmesg | grep -iE 'ipu.bridge|ov9234|OVTI9234|int3472' | tail -n 25 || true
log_success "Done! If both sensors appear above, run 'cam -l' to verify libcamera discovery."
