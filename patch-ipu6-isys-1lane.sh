#!/usr/bin/env bash
# ==============================================================================
# patch-ipu6-isys-1lane.sh
# Applies the Intel IPU6 MCD PHY 1-lane Port B fix (intel/ipu6-drivers#475:
# use x2_port1_config_regs for 1-lane Port B / CSI2 Port 0 sensors such as
# OmniVision OV9234 on ThinkPad X1 Carbon Gen 11).
#
# Builds ONLY `intel-ipu6-isys.ko`, signs it with the enrolled DKMS MOK key,
# installs it to /lib/modules/<kver>/updates/, and hot-reloads live (no reboot).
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
KERNEL_BASE_VER="$(echo "$KERNEL_VER" | grep -oE '^[0-9]+\.[0-9]+\.[0-9]+')"
KDIR="/lib/modules/${KERNEL_VER}/build"
UPDATES_DIR="/lib/modules/${KERNEL_VER}/updates"
SIGN_FILE="/usr/src/kernels/${KERNEL_VER}/scripts/sign-file"

WORKDIR="$(mktemp -d /tmp/ipu6-isys-1lane.XXXXXX)"
trap 'rm -rf "$WORKDIR"' EXIT

ISYS_SRCS=(
    ipu6-isys.c
    ipu6-isys-csi2.c
    ipu6-fw-isys.c
    ipu6-isys-video.c
    ipu6-isys-queue.c
    ipu6-isys-subdev.c
    ipu6-isys-mcd-phy.c
    ipu6-isys-jsl-phy.c
    ipu6-isys-dwc-phy.c
)

# --- 1. Fetch drivers/media/pci/intel/ipu6/ sources & headers -----------------
BASE_URL="https://git.kernel.org/pub/scm/linux/kernel/git/stable/linux.git"
TAG="v${KERNEL_BASE_VER}"

if [[ -n "${1:-}" && -d "${1%/}/drivers/media/pci/intel/ipu6" ]]; then
    SRC_DIR="${1%/}/drivers/media/pci/intel/ipu6"
    log_success "Using local IPU6 source directory: ${CYAN}${SRC_DIR}${NC}"
    cp "${SRC_DIR}"/*.c "${SRC_DIR}"/*.h "$WORKDIR/"
else
    log_info "Listing drivers/media/pci/intel/ipu6/ for ${CYAN}${TAG}${NC}..."
    TREE_HTML="$(curl -fsSL "${BASE_URL}/tree/drivers/media/pci/intel/ipu6?h=${TAG}")"
    mapfile -t HEADER_FILES < <(
        echo "$TREE_HTML" \
            | grep -oE 'ipu6[a-z0-9_-]*\.h' \
            | sort -u
    )

    if [[ ${#HEADER_FILES[@]} -eq 0 ]]; then
        log_error "Failed to list IPU6 header files from kernel.org."
        exit 1
    fi

    log_info "Downloading ${#ISYS_SRCS[@]} source files and ${#HEADER_FILES[@]} headers..."
    for f in "${ISYS_SRCS[@]}" "${HEADER_FILES[@]}"; do
        curl -fsSL "${BASE_URL}/plain/drivers/media/pci/intel/ipu6/${f}?h=${TAG}" \
            -o "${WORKDIR}/${f}"
    done
    log_success "Downloaded mainline IPU6 ISYS sources (${TAG})."
fi

# --- 2. Patch ipu6-isys-mcd-phy.c: use x2_port1_config_regs for 1-lane Port B -
PHY_FILE="${WORKDIR}/ipu6-isys-mcd-phy.c"

if ! grep -q 'x1_port1_config_regs' "$PHY_FILE" || ! grep -q 'x2_port1_config_regs' "$PHY_FILE"; then
    log_error "Expected x1_port1_config_regs / x2_port1_config_regs symbols not found in ipu6-isys-mcd-phy.c."
    exit 1
fi

log_info "Patching ipu6-isys-mcd-phy.c (x1_config_regs[1] -> x2_port1_config_regs)..."
python3 - "$PHY_FILE" <<'PYEOF'
import sys, re

path = sys.argv[1]
src = open(path, 'r').read()

# 1) Mark x1_port1_config_regs __maybe_unused so gcc -Wunused-const-variable stays silent
src_new = re.sub(
    r'(static\s+const\s+struct\s+phy_reg\s+)(x1_port1_config_regs\b)',
    r'\1__maybe_unused \2',
    src,
    count=1,
)

# 2) In x1_config_regs[], replace x1_port1_config_regs with x2_port1_config_regs
def repl_x1_array(m):
    block = m.group(0)
    if 'x1_port1_config_regs' not in block:
        raise RuntimeError("x1_port1_config_regs not found inside x1_config_regs[]")
    return block.replace('x1_port1_config_regs', 'x2_port1_config_regs', 1)

src_new, n = re.subn(
    r'static\s+const\s+struct\s+phy_reg\s+\*\s*const\s+x1_config_regs\s*\[[^\]]*\]\s*=\s*\{[^}]*\};',
    repl_x1_array,
    src_new,
    count=1,
)
if n == 0:
    # Fallback without second const
    src_new, n = re.subn(
        r'static\s+const\s+struct\s+phy_reg\s+\*\s*x1_config_regs\s*\[[^\]]*\]\s*=\s*\{[^}]*\};',
        repl_x1_array,
        src_new,
        count=1,
    )
if n == 0:
    raise RuntimeError("Could not locate x1_config_regs[] array definition")

open(path, 'w').write(src_new)
PYEOF

log_success "Patched ipu6-isys-mcd-phy.c cleanly:"
grep -n -C 3 'x1_config_regs' "$PHY_FILE"

# --- 3. Build intel-ipu6-isys.ko ----------------------------------------------
cat > "${WORKDIR}/Makefile" <<'EOF'
ccflags-y += -I$(src)
obj-m += intel-ipu6-isys.o
intel-ipu6-isys-y := \
	ipu6-isys.o \
	ipu6-isys-csi2.o \
	ipu6-fw-isys.o \
	ipu6-isys-video.o \
	ipu6-isys-queue.o \
	ipu6-isys-subdev.o \
	ipu6-isys-mcd-phy.o \
	ipu6-isys-jsl-phy.o \
	ipu6-isys-dwc-phy.o
EOF

log_info "Building patched intel-ipu6-isys.ko against ${CYAN}${KDIR}${NC}..."
make -C "$KDIR" M="$WORKDIR" -j"$(nproc)" modules

if [[ ! -f "${WORKDIR}/intel-ipu6-isys.ko" ]]; then
    log_error "Build did not produce intel-ipu6-isys.ko!"
    exit 1
fi
log_success "Built ${WORKDIR}/intel-ipu6-isys.ko"

# --- 4. Secure Boot MOK Signing & Install -------------------------------------
if command -v mokutil >/dev/null 2>&1 && mokutil --sb-state 2>/dev/null | grep -qi "SecureBoot enabled"; then
    MOK_KEY="/var/lib/dkms/mok.key"
    MOK_CERT="/var/lib/dkms/mok.pub"
    if sudo test -r "$MOK_KEY" && sudo test -r "$MOK_CERT" && [[ -x "$SIGN_FILE" ]]; then
        log_info "Signing intel-ipu6-isys.ko with ${CYAN}${MOK_KEY}${NC}..."
        sudo "$SIGN_FILE" sha256 "$MOK_KEY" "$MOK_CERT" "${WORKDIR}/intel-ipu6-isys.ko"
        log_success "Signed intel-ipu6-isys.ko for Secure Boot."
    else
        log_error "Secure Boot is ENABLED but MOK keypair was not found!"
        exit 1
    fi
fi

log_info "Installing override intel-ipu6-isys.ko to ${CYAN}${UPDATES_DIR}/intel-ipu6-isys.ko${NC}..."
sudo mkdir -p "$UPDATES_DIR"
sudo install -m 0644 "${WORKDIR}/intel-ipu6-isys.ko" "${UPDATES_DIR}/intel-ipu6-isys.ko"
sudo depmod -a "$KERNEL_VER"

# --- 5. Live Hot-Reload (only if patched ipu-bridge is already active) --------
if ! ls /sys/kernel/software_nodes/ 2>/dev/null | grep -q '^OVTI9234'; then
    log_success "Installed patched intel-ipu6-isys.ko to ${UPDATES_DIR}/intel-ipu6-isys.ko."
    log_info "Patched ipu-bridge is not active yet; reboot after running ./installer.sh to load all modules cleanly."
    exit 0
fi

log_info "Stopping PipeWire/WirePlumber temporarily for live reload..."
systemctl --user stop wireplumber.service pipewire-pulse.socket pipewire-pulse.service pipewire.socket pipewire.service 2>/dev/null || true
sleep 0.5

# Use rmmod (not modprobe -r) so intel_ipu6 is never recursively unloaded
log_info "Reloading intel_ipu6_isys and ov9234..."
sudo rmmod intel_ipu6_psys 2>/dev/null || true
sudo rmmod intel_ipu6_isys 2>/dev/null || true
sudo rmmod ov9234 2>/dev/null || true
sudo modprobe ov9234
sudo modprobe intel_ipu6_isys

log_info "Restarting PipeWire/WirePlumber..."
systemctl --user start pipewire.socket pipewire-pulse.socket pipewire.service wireplumber.service 2>/dev/null || true

log_success "Patched intel_ipu6_isys is now live!"
