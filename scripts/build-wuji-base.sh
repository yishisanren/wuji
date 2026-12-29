#!/bin/bash
# Run from the UniXNU checkout. The unstripped native image stays in the build tree.
set -euo pipefail
device=$(cd "$(dirname "$0")/.." && pwd -P)
out="$(pwd -P)/out/wuji/macos-27.3-26C5035r/wuji_macos"
tree="$out/tree"
flags="-Wno-reserved-identifier -Wno-pre-c11-compat -Wno-missing-designated-field-initializers -Wno-suggest-override -Wno-unnecessary-virtual-specifier -Wno-suggest-destructor-override -Wno-ms-bitfield-padding"
gop_base=f39d82b40cab5a77c9f54c78585e58a6b46dc28e
gop_tree=4408451e8dcb5040321cfcf6aed75ff59e9743e5
wuji_source() {
    local name=$1 rev=$2 dir=$3
    if [[ ! -e "$dir" ]]; then
        git clone --quiet --no-checkout "https://github.com/UniXNU/$name.git" "$dir"
        git -C "$dir" checkout --quiet --detach "$rev"
    fi
    [[ $(git -C "$dir" rev-parse HEAD) == "$rev" ]] && git -C "$dir" diff --quiet HEAD -- ||
        { echo "Expected clean $name at $rev in $dir" >&2; exit 1; }
}
wuji_gop() {
    local dir=$1 pdir=${WUJI_GOP_PATCHES:-} cand p
    if [[ ! -e "$dir" ]]; then
        if [[ -z "$pdir" ]]; then
            for cand in "$device/../framework/patches/GopFramebuffer" "$device/../../framework/patches/GopFramebuffer"; do
                [[ -d "$cand" ]] && { pdir=$cand; break; }
            done
        fi
        [[ -n "$pdir" && -d "$pdir" ]] || { echo "Missing GopFramebuffer patches; set WUJI_GOP_PATCHES=<wuji-macos>/framework/patches/GopFramebuffer" >&2; exit 1; }
        pdir=$(cd "$pdir" && pwd -P)
        git clone --quiet --no-checkout "https://github.com/UniXNU/GopFramebuffer.git" "$dir"
        git -C "$dir" checkout --quiet --detach "$gop_base"
        for p in "$pdir"/*.patch; do
            [[ -f "$p" ]] || { echo "No .patch files in $pdir" >&2; exit 1; }
            git -C "$dir" -c user.name=wuji -c user.email=wuji@localhost am --quiet --3way "$p"
        done
    fi
    [[ $(git -C "$dir" rev-parse 'HEAD^{tree}') == "$gop_tree" ]] && git -C "$dir" diff --quiet HEAD -- ||
        { echo "Expected clean patched GopFramebuffer (tree $gop_tree) in $dir" >&2; exit 1; }
}
export QCA_BLUETOOTH_DIR="${QCA_BLUETOOTH_DIR:-$out/sources/QcaBluetooth-745fa87}"
if [[ -z "${WUJI_GOP_DIR:-}" && -d "$device/../GopFramebuffer/.git" && "$(git -C "$device/../GopFramebuffer" rev-parse 'HEAD^{tree}' 2>/dev/null || true)" == "$gop_tree" ]]; then
    gop=$(cd "$device/../GopFramebuffer" && pwd -P)
else
    gop="${WUJI_GOP_DIR:-$out/sources/GopFramebuffer-f39d82b-patched}"
fi
wuji_source QcaBluetooth 745fa8722f8c65e7f63bdd84e4158e7d58d7bfcd "$QCA_BLUETOOTH_DIR"
wuji_gop "$gop"
export XNU_EXTRA_CFLAGS="$flags -ffile-prefix-map=$tree/= -ffile-prefix-map=$device/= -ffile-prefix-map=$gop/= -ffile-prefix-map=$QCA_BLUETOOTH_DIR/="
./unixnu build kernel -D "$device" --os macos-27.3-26C5035r --local-module "driver:GopFramebuffer=$gop"
native="$tree/build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/mach.development.bcm2837.unstripped.noctf"
base="$out/kernel/kernel-base.macho"
xcrun strip -S -o "$base" "$native"
grep -F 'unresolved closure references: 0; stubbed functions: 0;' "$out/logs/prelink.log"
grep -E '"mapping_complete": true' "$out/kernel/kernel.json"
if LC_ALL=C grep -aFq -e "$HOME/" -e "$tree/" -e "$device/" -e "$gop/" -e "$QCA_BLUETOOTH_DIR/" "$base"; then
    echo "Local build path in kernel-base.macho. Check the compiler flags and rebuild." >&2
    exit 1
fi
shasum -a 256 "$base" "$tree/build/native-legacy-display/qca-bluetooth/src/out"/{WujiBluetooth.a,WujiSleep.a,WujiVideo.a,WujiWifi.a,wuji-gpl-source.tar.xz}
