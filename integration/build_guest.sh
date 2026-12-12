#!/bin/sh
# Run from the repository root. The kernel build tree is incremental.
set -eu
root=$PWD
work=${1:-build/linux-pi}
mkdir -p "$work"
cd "$work"
fetch() {
    if [ ! -f "$2" ]; then
        curl -fLSs "$1" -o "$2.part"
        mv "$2.part" "$2"
    fi
    printf '%s  %s\n' "$3" "$2" | sha256sum -c -
}
fetch https://cdn.kernel.org/pub/linux/kernel/v6.x/linux-6.12.121.tar.xz linux.tar.xz \
    7b2d2012e6ec4014dd5c4762100e110bc48ee03852ca687afde8a21e85d62608
fetch https://dl-cdn.alpinelinux.org/alpine/v3.22/main/aarch64/busybox-static-1.37.0-r21.apk busybox.apk \
    0abd6363fa000084690b08e3df5500c3ea890a641d6807666c06ad2b0fa60541
if [ ! -d linux-6.12.121 ]; then tar -xf linux.tar.xz; fi
(
    cd linux-6.12.121
    export ARCH=arm64 LLVM=1
    make -s HOSTCC=cc tinyconfig
    scripts/kconfig/merge_config.sh -m .config "$root/integration/pi.config"
    make -s HOSTCC=cc olddefconfig
    make -s HOSTCC=cc -j"${JOBS:-4}" Image broadcom/bcm2837-rpi-3-b.dtb
)
boot=linux-6.12.121/arch/arm64/boot
cp "$boot/Image" Image
cp "$boot/dts/broadcom/bcm2837-rpi-3-b.dtb" pi.dtb
# Model a breakout on the Pi's header bus, not the display or camera bus.
bus=/soc/i2c@7e804000
fdtput -t s pi.dtb "$bus" status okay
fdtput -c pi.dtb "$bus/pressure@77"
fdtput -t s pi.dtb "$bus/pressure@77" compatible infineon,dps310
fdtput -t x pi.dtb "$bus/pressure@77" reg 77
mkdir -p ramfs/bin ramfs/dev ramfs/proc ramfs/sys
tar --ignore-zeros -xzf busybox.apk -C ramfs bin/busybox.static
mv ramfs/bin/busybox.static ramfs/bin/busybox
ln -sf busybox ramfs/bin/sh
