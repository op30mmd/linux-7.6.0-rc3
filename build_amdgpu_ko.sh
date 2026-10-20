#!/usr/bin/env bash
#
# Build amdgpu.ko only, as an external module against the installed
# headers of the kernel it will be loaded on.
#
# Run ON WSL2 (or any Linux host with the target's linux-headers
# package installed):
#   ./build_amdgpu_ko.sh [-j N] [-k KVER]
#
# Builds just drivers/gpu/drm/amd/amdgpu/amdgpu.ko -- which links in the
# pm/powerplay objects, including the SI backend (si_smumgr.o,
# si_hwmgr.o) -- instead of the whole kernel.
#
# The module MUST be built with M= against /usr/src/linux-headers-KVER
# (default: the newest 7.0.0-*-generic headers installed, override with
# -k or KVER=). That directory carries the target kernel's .config and
# Module.symvers, so the module's modversion CRCs match what the target
# exports. Building against this tree's own .config/Module.symvers (or
# a stitched-together set of per-directory symvers) yields a .ko that
# the target rejects with "disagrees about version of symbol ..." for
# every driver-core export -- see kir.log for what that looks like.
#
# WSL2 note: the kernel cannot be built directly on a /mnt/* drvfs/9p
# mount (host tools like scripts/basic/fixdep fail to exec there).
# Mirror the tree onto ext4 first and build from the mirror:
#   rsync -rtc --exclude .git /mnt/c/Users/mmd/Dev/linux-7.0.0/ ~/linux-7.0.0/
#   cd ~/linux-7.0.0 && ./build_amdgpu_ko.sh
#
set -euo pipefail

JOBS="$(nproc)"
KVER="${KVER:-}"
while [ $# -gt 0 ]; do
	case "$1" in
		-j) JOBS="$2"; shift 2 ;;
		-j*) JOBS="${1#-j}"; shift ;;
		-k) KVER="$2"; shift 2 ;;
		-k*) KVER="${1#-k}"; shift ;;
		*) echo "usage: $0 [-j N] [-k KVER]" >&2; exit 1 ;;
	esac
done

SRC="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SRC"

case "$SRC" in
	/mnt/*) echo "error: refusing to build on a drvfs mount ($SRC); rsync the tree to ext4 first" >&2; exit 1 ;;
esac

if [ -z "$KVER" ]; then
	KVER="$(ls -d /usr/src/linux-headers-7.0.0-*-generic 2>/dev/null | sed 's|.*/linux-headers-||' | sort -V | tail -1)"
	[ -n "$KVER" ] || { echo "error: no /usr/src/linux-headers-7.0.0-*-generic installed (apt install linux-headers-<target>)" >&2; exit 1; }
fi
HDR="/usr/src/linux-headers-$KVER"
[ -f "$HDR/Module.symvers" ] || { echo "error: $HDR has no Module.symvers" >&2; exit 1; }
grep -q '^CONFIG_DRM_AMDGPU=m' "$HDR/.config" \
	|| { echo "error: CONFIG_DRM_AMDGPU is not =m in $HDR/.config" >&2; exit 1; }
command -v gcc >/dev/null || { echo "error: gcc not found" >&2; exit 1; }
command -v make >/dev/null || { echo "error: make not found" >&2; exit 1; }

MDIR="$SRC/drivers/gpu/drm/amd/amdgpu"
KO="$MDIR/amdgpu.ko"

echo "== building amdgpu.ko (-j$JOBS) against $HDR"
time make -C "$HDR" M="$MDIR" -j"$JOBS" modules

echo "== result:"
ls -la "$KO"
modinfo "$KO" | grep -E '^(vermagic|filename)'
echo "== target kernel: $KVER"
