#!/bin/sh
set -eu
xml=${1:?usage: sh build_pi.sh path/to/common.xml}
mkdir -p build
python3 generate.py "$xml" HEARTBEAT SCALED_PRESSURE -o build/pi_messages.h
# Clang supplies freestanding type headers. No Pi sysroot, startup objects or libc.
clang --target=aarch64-linux-gnu -std=c11 -Os -Wall -Wextra -Werror \
    -ffreestanding -fno-stack-protector -fno-pic -Ibuild -c pi_sender.c -o build/pi_sender.o
ld.lld -static -e _start -o build/pi-sender build/pi_sender.o
