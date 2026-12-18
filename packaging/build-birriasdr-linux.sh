#!/usr/bin/env bash
# Build and install libbirriasdr from source into an isolated prefix (Linux).
#
# Why: BirriaSDR (MT7921AU Wi-Fi dongle as an I/Q receiver) has no distro
# package. supertooth needs 80 Msps for the full 79-channel band, which on
# upstream's stock 32 KiB USB aggregation overruns the dongle's 0.82 ms
# capture ring every 55-70 ms. The pinned commit aggregates up to 240 KiB at
# 40/80 Msps and streams 80 Msps gap-free, and adds the Netgear A8000
# (0846:9060) to the device table. It lives on the supertooth
# maintainer's fork until upstream merges it; then point --repo back at
# https://github.com/luigifcruz/BirriaSDR.git and --ref at the merge commit.
#
# Release CI builds this before configuring supertooth
# (see .github/workflows/release.yml):
#   sudo bash packaging/build-birriasdr-linux.sh --prefix /opt/birriasdr
#   PKG_CONFIG_PATH=/opt/birriasdr/lib/pkgconfig:$PKG_CONFIG_PATH \
#     cmake -DENABLE_BIRRIASDR=ON -DCMAKE_PREFIX_PATH=/opt/birriasdr:... ...
#
# Usage:
#   sudo bash packaging/build-birriasdr-linux.sh [--repo URL] [--ref SHA] [--prefix DIR] [--jobs N]
#
# Defaults:
#   --repo     https://github.com/daltoncox/BirriaSDR.git
#   --ref      e0e48a11ad027acf0167aecbab2ef131920a6349
#              (feat(usb): qualify the Netgear A8000 (0846:9060), on top of
#               fix(mt7921): aggregate up to 240 KiB at 40 and 80 MSps)
#   --prefix   /opt/birriasdr
#   --jobs     nproc
#
# Requirements: git, cmake, cc, make, pkg-config, libusb-1.0 dev headers
#   (sudo apt install -y git cmake build-essential pkg-config libusb-1.0-0-dev)
set -euo pipefail

REPO_URL="https://github.com/daltoncox/BirriaSDR.git"
REF="e0e48a11ad027acf0167aecbab2ef131920a6349"
PREFIX="/opt/birriasdr"
JOBS="$(nproc 2>/dev/null || echo 4)"

while [[ $# -gt 0 ]]; do
    case "$1" in
        --repo) REPO_URL="$2"; shift 2 ;;
        --ref) REF="$2"; shift 2 ;;
        --prefix) PREFIX="$2"; shift 2 ;;
        --jobs) JOBS="$2"; shift 2 ;;
        -h|--help)
            sed -n '2,29p' "$0"; exit 0 ;;
        *) echo "Unknown option: $1"; exit 1 ;;
    esac
done

for tool in git cmake cc make; do
    command -v "$tool" >/dev/null || { echo "Error: missing required tool: $tool"; exit 1; }
done
if ! command -v pkg-config >/dev/null && ! command -v pkgconf >/dev/null; then
    echo "Error: missing required tool: pkg-config (install package: pkg-config)"
    exit 1
fi
if ! pkg-config --exists libusb-1.0 2>/dev/null; then
    echo "Error: libusb-1.0 development files not found (install package: libusb-1.0-0-dev)"
    exit 1
fi
if [[ -e "$PREFIX/lib/libbirriasdr.so" ]]; then
    echo "Warning: $PREFIX already contains libbirriasdr; reinstalling over it."
fi

WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT

echo "=== Fetching BirriaSDR $REF from $REPO_URL ==="
git init -q "$WORK/BirriaSDR"
git -C "$WORK/BirriaSDR" remote add origin "$REPO_URL"
git -C "$WORK/BirriaSDR" fetch -q --depth 1 origin "$REF"
git -C "$WORK/BirriaSDR" checkout -q FETCH_HEAD
echo "Checked out $(git -C "$WORK/BirriaSDR" log -1 --format='%h %s')"

echo "=== Building (prefix=$PREFIX, jobs=$JOBS) ==="
# GNUInstallDirs puts the library in lib/ (not lib/<multiarch>) outside /usr.
cmake -S "$WORK/BirriaSDR" -B "$WORK/BirriaSDR/build" \
    -DCMAKE_BUILD_TYPE=Release \
    -DBIRRIASDR_SOAPY=OFF \
    -DCMAKE_INSTALL_PREFIX="$PREFIX"
cmake --build "$WORK/BirriaSDR/build" -j"$JOBS"
cmake --install "$WORK/BirriaSDR/build"

if command -v ldconfig >/dev/null; then
    ldconfig "$PREFIX/lib" 2>/dev/null || ldconfig 2>/dev/null || true
fi

echo ""
echo "libbirriasdr installed under $PREFIX:"
ls -l "$PREFIX/lib"/libbirriasdr.so* 2>/dev/null || true
PKG_CONFIG_PATH="$PREFIX/lib/pkgconfig:${PKG_CONFIG_PATH:-}" \
    pkg-config --modversion birriasdr 2>/dev/null || true
echo "Configure supertooth with:"
echo "  PKG_CONFIG_PATH=$PREFIX/lib/pkgconfig:\$PKG_CONFIG_PATH \\"
echo "  cmake -DENABLE_BIRRIASDR=ON -DCMAKE_PREFIX_PATH=$PREFIX:... ..."
echo "For USB access without root, install packaging/60-supertooth-birria.rules"
echo "into /etc/udev/rules.d/ and make sure you are in the plugdev group."
