#!/bin/sh
set -eu
xml=${1:?usage: sh build_bare.sh path/to/common.xml}
mkdir -p build/bare
python3 generate.py "$xml" HEARTBEAT SCALED_PRESSURE -o build/bare/pi_messages.h
clang --target=aarch64-none-elf -mcpu=cortex-a53 -c bare/boot.S -o build/bare/boot.o
clang --target=aarch64-none-elf -mcpu=cortex-a53 -mstrict-align -std=c11 -Os \
    -ffreestanding -fno-stack-protector -Wall -Wextra -Werror -Ibuild/bare \
    -DSYSTEM_ID="${SYSTEM_ID:-42}" -c bare/pi3.c -o build/bare/pi3.o
ld.lld -T bare/pi3.ld build/bare/boot.o build/bare/pi3.o -o build/bare/kernel8.elf
llvm-objcopy -O binary build/bare/kernel8.elf build/bare/kernel8.img
