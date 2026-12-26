#!/bin/bash
# Run from the UniXNU checkout. The unstripped native image stays in the build tree.
set -euo pipefail
device=$(cd "$(dirname "$0")/.." && pwd -P)
out="$(pwd -P)/out/wuji/macos-27.3-26C5035r/wuji_macos"
tree="$out/tree"
flags="-Wno-reserved-identifier -Wno-pre-c11-compat -Wno-missing-designated-field-initializers -Wno-suggest-override -Wno-unnecessary-virtual-specifier -Wno-suggest-destructor-override -Wno-ms-bitfield-padding"
export XNU_EXTRA_CFLAGS="$flags -ffile-prefix-map=$tree/= -ffile-prefix-map=$device/="
wuji_source() {
    local name=$1 rev=$2 dir=$3
    if [[ ! -e "$dir" ]]; then
        git clone --quiet --no-checkout "https://github.com/UniXNU/$name.git" "$dir"
        git -C "$dir" checkout --quiet --detach "$rev"
    fi
    [[ $(git -C "$dir" rev-parse HEAD) == "$rev" ]] && git -C "$dir" diff --quiet HEAD -- ||
        { echo "Expected clean $name at $rev in $dir" >&2; exit 1; }
}
export QCA_BLUETOOTH_DIR="${QCA_BLUETOOTH_DIR:-$out/sources/QcaBluetooth-745fa87}"
gop="${WUJI_GOP_DIR:-$out/sources/GopFramebuffer-f39d82b}"
wuji_source QcaBluetooth 745fa8722f8c65e7f63bdd84e4158e7d58d7bfcd "$QCA_BLUETOOTH_DIR"
wuji_source GopFramebuffer f39d82b40cab5a77c9f54c78585e58a6b46dc28e "$gop"
./unixnu build kernel -D "$device" --os macos-27.3-26C5035r --local-module "driver:GopFramebuffer=$gop"
native="$tree/build/xnu/ios-obj/DEVELOPMENT_ARM64_BCM2837/mach.development.bcm2837.unstripped.noctf"
base="$out/kernel/kernel-base.macho"
xcrun strip -S -o "$base" "$native"
grep -F 'unresolved closure references: 0; stubbed functions: 0;' "$out/logs/prelink.log"
grep -E '"mapping_complete": true' "$out/kernel/kernel.json"
if LC_ALL=C grep -aFq -e "$HOME/" -e "$tree/" -e "$device/" "$base"; then
    echo "Local build path in kernel-base.macho. Check the compiler flags and rebuild." >&2
    exit 1
fi
shasum -a 256 "$base" "$tree/build/native-legacy-display/qca-bluetooth/src/out"/{WujiBluetooth.a,WujiVideo.a,WujiWifi.a,wuji-gpl-source.tar.xz}
