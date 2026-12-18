#!/usr/bin/env bash
# Build and install libbirriasdr from source into an isolated prefix (macOS).
#
# Why: BirriaSDR has no Homebrew formula, and supertooth needs the pinned
# commit's 240 KiB USB aggregation for gap-free 80 Msps and its Netgear A8000
# (0846:9060) support (see
# build-birriasdr-linux.sh). -headerpad + install_name_tool -id fixup so
# bundle-macos.sh can vendor the dylib into the .dmg. Release CI builds this
# before configuring supertooth (see .github/workflows/release.yml):
#   sudo bash packaging/build-birriasdr-macos.sh --prefix /opt/birriasdr
#
# Usage:
#   bash packaging/build-birriasdr-macos.sh [--repo URL] [--ref SHA] [--prefix DIR] [--jobs N]
#
# Defaults:
#   --repo     https://github.com/daltoncox/BirriaSDR.git
#   --ref      e0e48a11ad027acf0167aecbab2ef131920a6349
#   --prefix   /opt/birriasdr
#   --jobs     sysctl -n hw.ncpu
#
# Requirements: git, cmake, pkg-config, cc, make, libusb
#   (brew install git cmake pkg-config libusb)
set -euo pipefail

REPO_URL="https://github.com/daltoncox/BirriaSDR.git"
REF="e0e48a11ad027acf0167aecbab2ef131920a6349"
PREFIX="/opt/birriasdr"
JOBS="$(sysctl -n hw.ncpu 2>/dev/null || echo 4)"

while [[ $# -gt 0 ]]; do
    case "$1" in
        --repo) REPO_URL="$2"; shift 2 ;;
        --ref) REF="$2"; shift 2 ;;
        --prefix) PREFIX="$2"; shift 2 ;;
        --jobs) JOBS="$2"; shift 2 ;;
        -h|--help)
            sed -n '2,21p' "$0"; exit 0 ;;
        *) echo "Unknown option: $1"; exit 1 ;;
    esac
done

for tool in git cmake cc make pkg-config; do
    command -v "$tool" >/dev/null || { echo "Error: missing required tool: $tool"; exit 1; }
done
if ! pkg-config --exists libusb-1.0 2>/dev/null; then
    echo "Error: libusb-1.0 not found (brew install libusb)"
    exit 1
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
cmake -S "$WORK/BirriaSDR" -B "$WORK/BirriaSDR/build" \
    -DCMAKE_BUILD_TYPE=Release \
    -DBIRRIASDR_SOAPY=OFF \
    -DCMAKE_INSTALL_PREFIX="$PREFIX" \
    -DCMAKE_INSTALL_RPATH="$PREFIX/lib" \
    -DCMAKE_SHARED_LINKER_FLAGS="-Wl,-headerpad_max_install_names"
cmake --build "$WORK/BirriaSDR/build" -j"$JOBS"
cmake --install "$WORK/BirriaSDR/build"

for DYLIB in "$PREFIX"/lib/libbirriasdr.*.dylib; do
    [[ -f "$DYLIB" && ! -L "$DYLIB" ]] || continue
    install_name_tool -id "$DYLIB" "$DYLIB"
    codesign --force --sign - "$DYLIB" 2>/dev/null || true
done

echo ""
echo "libbirriasdr installed:"
ls -l "$PREFIX/lib"/libbirriasdr* 2>/dev/null || true
PKG_CONFIG_PATH="$PREFIX/lib/pkgconfig:${PKG_CONFIG_PATH:-}" \
    pkg-config --modversion birriasdr 2>/dev/null || true
