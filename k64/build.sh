#!/bin/sh
set -eu
xml=${1:?usage: sh k64/build.sh path/to/common.xml}
SYSTEM_ID=${SYSTEM_ID-42}
COMPONENT_ID=${COMPONENT_ID-191}

check_id() {
    case $2 in
        ''|*[!0-9]*|0*|????*) ;;
        *) if [ "$2" -le 255 ]; then return 0; fi ;;
    esac
    echo "$1 must be a decimal integer from 1 to 255 without leading zeros" >&2
    exit 1
}
check_id SYSTEM_ID "$SYSTEM_ID"
check_id COMPONENT_ID "$COMPONENT_ID"

case ${K64_CC:-clang} in
    clang) out=build/k64; objcopy=llvm-objcopy; set -- clang --target=arm-none-eabi -fuse-ld=lld ;;
    arm-none-eabi-gcc) out=build/k64-gcc; objcopy=arm-none-eabi-objcopy; set -- arm-none-eabi-gcc ;;
    *) echo 'K64_CC must be clang or arm-none-eabi-gcc' >&2; exit 1 ;;
esac
mkdir -p "$out"
python3 generate.py "$xml" HEARTBEAT SCALED_PRESSURE SCALED_IMU -o "$out/messages.h"
for image in sender fxos; do
    onboard=0
    if [ "$image" = fxos ]; then onboard=1; fi
    "$@" -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard \
        -std=c11 -Os -Wall -Wextra -Werror -ffreestanding -fno-stack-protector -nostdlib \
        -I"$out" -DONBOARD="$onboard" -DSYSTEM_ID="$SYSTEM_ID" -DCOMPONENT_ID="$COMPONENT_ID" \
        -Wl,-T,k64/flash.ld k64/sender.c -o "$out/$image.elf"
    "$objcopy" -O binary "$out/$image.elf" "$out/$image.bin"
done
