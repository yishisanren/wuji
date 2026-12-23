#!/bin/bash
# On Linux with clang and lld: bash build.sh  ->  ./syncrace (signed ad hoc by the linker)
set -euo pipefail; cd "$(dirname "$0")"
clang -target arm64-apple-macos26.0 -O2 -Wall -Wextra -Wno-incompatible-library-redeclaration -Wno-builtin-requires-header -ffreestanding -fno-stack-protector -c syncrace.c -o syncrace.o
ld64.lld -arch arm64 -platform_version macos 26.0 26.0 -o syncrace syncrace.o libSystem.tbd
