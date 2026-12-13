#!/bin/sh
set -eu
xml=${1:?usage: sh build_bare.sh path/to/common.xml}
SYSTEM_ID=${SYSTEM_ID-42}
COMPONENT_ID=${COMPONENT_ID-191}

check_id() {
    case "$2" in
        ''|*[!0-9]*|0*|????*) ;;
        *) if [ "$2" -le 255 ]; then return; fi ;;
    esac
    echo "$1 must be decimal 1..255 without leading zeros" >&2
    exit 1
}
check_id SYSTEM_ID "$SYSTEM_ID"
check_id COMPONENT_ID "$COMPONENT_ID"

mkdir -p build/bare
python3 generate.py "$xml" HEARTBEAT SCALED_PRESSURE -o build/bare/pi_messages.h
clang --target=aarch64-none-elf -mcpu=cortex-a53 -c bare/boot.S -o build/bare/boot.o
clang --target=aarch64-none-elf -mcpu=cortex-a53 -mstrict-align -std=c11 -Os \
    -ffreestanding -fno-stack-protector -Wall -Wextra -Werror -Ibuild/bare \
    -DSYSTEM_ID="$SYSTEM_ID" -DCOMPONENT_ID="$COMPONENT_ID" \
    -c bare/pi3.c -o build/bare/pi3.o
ld.lld -T bare/pi3.ld build/bare/boot.o build/bare/pi3.o -o build/bare/kernel8.elf
llvm-objcopy -O binary build/bare/kernel8.elf build/bare/kernel8.img
