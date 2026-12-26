#!/bin/bash
# Run from the UniXNU checkout. The unstripped native image stays in the build tree.
set -euo pipefail
device=$(cd "$(dirname "$0")/.." && pwd -P)
out="$(pwd -P)/out/wuji/macos-27.3-26C5035r/wuji_macos"
tree="$out/tree"
flags="-Wno-reserved-identifier -Wno-pre-c11-compat -Wno-missing-designated-field-initializers -Wno-suggest-override -Wno-unnecessary-virtual-specifier -Wno-suggest-destructor-override -Wno-ms-bitfield-padding"
export XNU_EXTRA_CFLAGS="$flags -ffile-prefix-map=$tree/= -ffile-prefix-map=$device/="
./unixnu build kernel -D "$device" --os macos-27.3-26C5035r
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
