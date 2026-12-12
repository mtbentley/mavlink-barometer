#!/bin/sh
set -eu
xml=${1:?usage: sh k64/build.sh path/to/common.xml}
mkdir -p build/k64
python3 generate.py "$xml" HEARTBEAT SCALED_PRESSURE -o build/k64/messages.h
clang --target=arm-none-eabi -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard \
    -std=c11 -Os -Wall -Wextra -Werror -ffreestanding -fno-stack-protector -nostdlib \
    -Ibuild/k64 -fuse-ld=lld -Wl,-T,k64/flash.ld k64/sender.c -o build/k64/sender.elf
llvm-objcopy -O binary build/k64/sender.elf build/k64/sender.bin
