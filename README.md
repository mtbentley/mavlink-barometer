# MAVLink barometer

**Demo only.** Built for a [programming challenge on Bluesky](https://bsky.app/profile/mightyapollo.bsky.social/post/3n4iosbvkv22j). Tested in emulation and on localhost, not on a drone. Don’t use it for flight or production telemetry.

## Bare-metal Pi 3B sender

This variant boots an AArch64 image without Linux, libc, or a network stack. It reads a DPS310 over I²C and sends binary MAVLink 2 over the PL011 UART, **not UDP**. The Linux sender below is unchanged.

```sh
# Python 3, Clang, LLD and llvm-objcopy; keep XML includes next to common.xml.
sh build_bare.sh path/to/common.xml
python3 verify_bare.py
```

The test needs `qemu-system-aarch64` with `raspi3b` and `dps310`. It boots the raw image twice, checks calibrated readings on serial and verifies that disconnecting the sensor suppresses readings. No physical Pi has been tested.

- Use a spare FAT boot partition with Pi 3 boot firmware (`bootcode.bin`, `start.elf`, `fixup.dat`, the 3B DTB and `overlays/disable-bt.dtbo`). Copy `bare/config.txt` and `build/bare/kernel8.img` to its root. The configuration sets the clocks used by the I²C and UART divisors.
- With power off, connect a 3.3 V DPS310 breakout at address `0x77` to SDA1/GPIO2 (pin 3) and SCL1/GPIO3 (pin 5), 3.3 V (pin 1) and ground (pin 6). Use 3.3 V logic only.
- Connect GPIO14/TXD0 (pin 8) to a 3.3 V USB-UART adapter's RX and join grounds. Leave the adapter power pin disconnected. Read at 115200 baud, 8N1. No console text is mixed into the stream.

The sender emits a companion heartbeat each second, plus `SCALED_PRESSURE` when a calibrated sample is available. `time_boot_ms` counts from firmware startup. This is not a flight controller.

All frames, including heartbeats during sensor failure, use system ID 42 and component ID 191 by default. To change either ID, use decimal 1–255 without leading zeros at build time and pass the same IDs to the verifier:

```sh
SYSTEM_ID=7 COMPONENT_ID=192 sh build_bare.sh path/to/common.xml
python3 verify_bare.py --system-id 7 --component-id 192
```

## Raspberry Pi sender (64-bit Linux, no libc)

For the [vehicle-side challenge](https://bsky.app/profile/mightyapollo.bsky.social/post/3n4iywt5qtk2j). Build on Linux with Python 3, Clang, LLD and a local MAVLink XML checkout. Keep `common.xml`, `standard.xml` and `minimal.xml` together. Copy only `build/pi-sender` to the Pi.

```sh
sh build_pi.sh path/to/common.xml
# On the Pi: substitute the ground station IPv4 address, vehicle system ID and IIO device.
./pi-sender 192.0.2.10 42 /sys/bus/iio/devices/iio:device0
```

The Pi reads `in_pressure_input` (kPa) and `in_temp_input` (millidegrees Celsius) once per second. Both processed [Linux IIO attributes](https://docs.kernel.org/ABI/testing/sysfs-bus-iio.html) must be readable. Invalid readings stop the sender. It sends an unsigned MAVLink 2 companion heartbeat and `SCALED_PRESSURE` (hPa, centidegrees, differential set to zero) to UDP 14550. Timestamps use Pi boot time. Component 191 must be free on that system. This is not an autopilot; it doesn't make QGC discover a standalone vehicle.

The wire carries a message ID, not a schema. At build time the generator sorts base fields by descending element width (preserving ties) and derives `CRC_EXTRA` from the message name and ordered base field types, names and array lengths. Extensions stay in declaration order and don't change `CRC_EXTRA`. Their transmitted bytes still count toward the packet CRC. `test_wire_compatibility_across_dialects` demonstrates both cases with compiled encoders.

The executable uses Linux syscalls, not bare metal. To test on another Linux host with `qemu-aarch64` and the QGC prerequisites below, run `python3 verify_qgc.py build/pi-sender`. It feeds synthetic IIO files to the ARM binary and checks QGC's forwarded output.

## Python UDP demo

Send and receive unsigned MAVLink 2 `SCALED_PRESSURE` over UDP with just the Python standard library.

```sh
python3 barometer.py listen 127.0.0.1
```

In another terminal, pipe samples into the publisher:

```sh
printf '1000 1013.25 0 21.5\n1100 999.5 -0.25 -4.32\n' | python3 barometer.py publish 127.0.0.1
```

Each line: milliseconds since boot, absolute hPa, differential hPa, °C. Invalid rows are skipped. UDP port 14550 by default; each datagram must contain complete frames.

## QGroundControl forwarding

Enable MAVLink forwarding in QGroundControl, set the destination to `127.0.0.1:14445`, and restart QGC. On the same machine run `python3 barometer.py qgc 127.0.0.1`. Use `--port` if you chose a different forwarding port. Leave QGC’s vehicle port (usually 14550) alone.

This passive listener reports forwarded heartbeats on stderr and pressure on stdout (`SCALED_PRESSURE`, `SCALED_PRESSURE2/3`, or `HIGHRES_IMU` with updated absolute pressure). A heartbeat alone contains no readings. Check QGC’s MAVLink Inspector for which messages the source sends.

**Live test (Linux):** `python3 verify_qgc.py` launches real QGroundControl 4.4.5 under Xvfb with a temporary profile and isolated loopback network. It sends synthetic MAVLink 1/2 traffic through QGC and checks both receivers. Requires Python 3.11+, Git (fetches pinned XML), a C99 compiler, `QGroundControl`, `Xvfb`, `ip`, and `unshare` with unprivileged user/network namespaces enabled. Set `TMPDIR` to an executable filesystem if `/tmp` is mounted `noexec`.

## Standalone C99 header

Use a local [MAVLink XML dialect](https://github.com/mavlink/mavlink/tree/master/message_definitions/v1.0) with its relative includes, or your own XML. Omit the message names to emit the whole dialect.

```sh
python3 generate.py path/to/common.xml SCALED_PRESSURE HIGHRES_IMU -o sensors.h
```

```c
#include "sensors.h"

int main(void) {
    uint8_t frame[267];
    m2_scaled_pressure sample = {.f_press_abs = 1013.25f, .f_temperature = 2150};
    size_t n = m2_scaled_pressure_encode(frame, sizeof frame, 0, 1, 191, &sample);
    m2_scaled_pressure decoded;
    return !m2_scaled_pressure_decode(&decoded, frame, n);
}
```

Encode returns the byte count or zero for insufficient capacity. Decode accepts one complete unsigned MAVLink 1 or 2 frame. For mixed traffic, feed bytes to a zero-initialized `m2_stream`:

```c
m2_stream stream = {0};
for (size_t i = 0; i < length; ++i) {
    size_t n = m2_feed(&stream, bytes[i]);
    if (n && m2_scaled_pressure_decode(&decoded, stream.frame, n)) {
        /* Use decoded.f_press_abs here. */
    }
}
```

Keep state across chunks of a continuous stream, but start fresh per QGC datagram to isolate truncation. `m2_feed` frames candidates; the decoder checks ID and CRC. Transport and sequence tracking are caller-owned. Use IEEE 754 floats and doubles.

Tests (Python 3.11+ and a C99 compiler): `python3 -m unittest`.

Run `python3 verify_common.py` to check all 235 common-dialect messages against the official C library. It uses Git to fetch pinned XML and C headers into a temporary directory, then compiles and runs a comparison of decoded fields and exact frame bytes for two payloads per message.
