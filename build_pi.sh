#!/bin/sh
set -eu
xml=${1:?usage: sh build_pi.sh dialect.xml [MESSAGE ...]}
shift
out=${BUILD_DIR:-build}
mkdir -p "$out"
python3 generate.py "$xml" HEARTBEAT SCALED_PRESSURE -o "$out/pi_messages.h"
python3 generate.py "$xml" "$@" --catalog -o "$out/pi_catalog.h"
# Clang supplies freestanding type headers. No Pi sysroot, startup objects or libc.
clang --target=aarch64-linux-gnu -std=c11 -Os -Wall -Wextra -Werror \
    -ffreestanding -fno-stack-protector -fno-pic -I"$out" -c pi_sender.c -o "$out/pi_sender.o"
ld.lld -static -e _start -o "$out/pi-sender" "$out/pi_sender.o"
