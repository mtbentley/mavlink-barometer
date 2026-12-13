# MAVLink barometer

**Demo only.** Built for a [programming challenge on Bluesky](https://bsky.app/profile/mightyapollo.bsky.social/post/3n4iosbvkv22j). Tested on localhost, not on a drone. Don’t use it for flight or production telemetry.

## Raspberry Pi sender (64-bit Linux, no libc)

For the [vehicle-side challenge](https://bsky.app/profile/mightyapollo.bsky.social/post/3n4iywt5qtk2j). Build on Linux with Python 3, Clang, LLD and a local MAVLink XML checkout. Keep `common.xml`, `standard.xml` and `minimal.xml` together. Copy only `build/pi-sender` to the Pi.

```sh
sh build_pi.sh path/to/common.xml
# On the Pi: substitute the ground station IPv4 address, vehicle system ID and IIO device.
./pi-sender 192.0.2.10 42 /sys/bus/iio/devices/iio:device0
```

The Pi reads `in_pressure_input` (kPa) and `in_temp_input` (millidegrees Celsius) once per second. Both processed [Linux IIO attributes](https://github.com/torvalds/linux/blob/master/Documentation/ABI/testing/sysfs-bus-iio) must be readable. Invalid readings stop the sender. It sends an unsigned MAVLink 2 companion heartbeat and `SCALED_PRESSURE` (hPa, centidegrees, differential set to zero) to UDP 14550. Timestamps use Pi boot time. This is not an autopilot; it doesn't make QGC discover a standalone vehicle.

Use the vehicle's system ID and a unique component ID on that system (both 1–255). Append the component ID after the IIO directory or `-`, e.g. `./pi-sender 192.0.2.10 42 - 192`. It defaults to 191.

The wire carries a message ID, not a schema. At build time the generator sorts base fields by descending element width (preserving ties) and derives `CRC_EXTRA` from the message name and ordered base field types, names and array lengths. Extensions stay in declaration order and don't change `CRC_EXTRA`. Their transmitted bytes still count toward the packet CRC. `test_wire_compatibility_across_dialects` demonstrates both cases with compiled encoders.

### Other message types

Use `-` instead of the IIO directory to send one unsigned MAVLink 2 packet per input line. The same no-libc executable handles every message in the build dialect. For custom messages use an XML dialect that includes `common.xml`. To limit the stdin catalog, append the desired message names to the build command.

```sh
printf '%s\n' 'NAMED_VALUE_FLOAT time_boot_ms=1000 name="humidity" value=48.5' \
  'SCALED_PRESSURE time_boot_ms=1000 temperature=2150 press_abs=1013.25' \
  | ./pi-sender 127.0.0.1 42 -
```

Use case-sensitive XML names, space-separated `field=value` assignments, raw XML units, decimal numbers without exponents, comma-separated fixed-length numeric arrays, and double-quoted character fields (no escapes). Float fields also accept `NaN`. Omitted fields use the XML `invalid` marker when declared, otherwise zero. Supply explicit values for any command-specific defaults. The heartbeat version comes from the dialect or its includes. Invalid input stops the sender. Lines are limited to 8191 bytes. The producer controls timing and heartbeats in this mode. This is an encoder, not a command executor or acknowledgement service.

### Integration tests

[Upstream findings and reproductions](FINDINGS.md) cover SDK, telemetry log and export behavior, with links to prior reports and fixes.

Linux host, Python 3.11+, Git, C compiler, `ip`, and `unshare` with unprivileged user/network namespaces. Use an executable `TMPDIR` and build tree. The sender itself needs none of the host test tools.

- `python3 verify_stream.py` uses `qemu-aarch64` and pinned MAVLink XML/C sources to compare the ARM sender's output for every common message. It tests invalid records and uses `pymavlink` to check a custom message against matching and incompatible base definitions. Stock QGC is not tested with the custom dialect.
- `python3 verify_qgc.py build/pi-sender --inspector build/inspector.png` uses synthetic IIO files with `qemu-aarch64` and checks both forwarding and rendered field values. The optional Inspector check targets QGC 4.4.5's English interface under Xvfb and needs xdotool, ImageMagick 7 and Tesseract.
- `python3 verify_rollover.py` downloads and compiles the loss calculations from two pinned QGC revisions (C++11). It drops packets around `255 → 0` in a synthetic stream and checks counts against the number removed. It reproduces the 4.4.5 undercount and requires correct results from `9d6bb59`. This tests the arithmetic, not the running GUI. It also passes valid heartbeat streams through the pinned C SDK’s `mavlink_parse_char` and reports its sequence and drop counters.
- For a full Linux guest, run the commands below. The first build downloads a pinned Linux kernel and Alpine BusyBox and needs curl, GNU tar, xz, GNU make, LLVM, Clang, LLD, flex, bison, bc and `fdtput`. The test needs GNU cpio and `qemu-system-aarch64` with `raspi3b`, `dps310`, `usb-net` and user networking.

```sh
JOBS=8 sh integration/build_guest.sh
python3 verify_linux.py --wire
```

The guest reads the emulated DPS310 through the upstream Linux IIO driver. Test init unbinds the driver, checks the sender exits, rebinds and restarts it. Recovery is supervised, not automatic in the sender. The test checks 130 more samples (260 packets, including sequence rollover) in accelerated guest time. Optional `--wire` needs tshark with Lua, `pymavlink` for its dissector, and Git for the official C library. It wraps the received UDP payloads in a USER0 pcap for comparison, not a capture of IP headers. The C and Python decoders also reject a deliberately damaged CRC.

## Python UDP demo

Send and receive unsigned MAVLink 2 `SCALED_PRESSURE` over UDP with just the Python standard library.

```sh
python3 barometer.py listen 127.0.0.1
```

In another terminal, pipe samples into the publisher:

```sh
printf '1000 1013.25 0 21.5\n1100 999.5 -0.25 -4.32\n' | python3 barometer.py publish 127.0.0.1
```

Each line: milliseconds since boot, absolute hPa, differential hPa, °C. Invalid rows are skipped. Set the publisher's source with `--system-id 42 --component-id 192` (defaults `1:191`). UDP port 14550 by default; each datagram must contain complete frames.

## QGroundControl forwarding

Enable MAVLink forwarding in QGroundControl, set the destination to `127.0.0.1:14445`, and restart QGC. On the same machine run `python3 barometer.py qgc 127.0.0.1`. Use `--port` if you chose a different forwarding port. Leave QGC’s vehicle port (usually 14550) alone.

This passive listener reports forwarded heartbeats on stderr and pressure on stdout. It distinguishes `SCALED_PRESSURE`, `SCALED_PRESSURE2/3` and `HIGHRES_IMU` with updated absolute pressure. IMU readings include the zero-based sensor ID and update mask; unchanged fields are labeled instead of repeated. IMU timestamps at or above 10¹⁵ µs are inferred to be Unix time, otherwise uptime. A heartbeat alone contains no readings.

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

Encode returns the byte count or zero for insufficient capacity or a zero source ID. Decode accepts one complete unsigned frame: MAVLink 1 requires the exact base payload size; MAVLink 2 accepts trimmed payloads and later extensions. For mixed traffic, feed bytes to a zero-initialized `m2_stream`:

```c
m2_stream stream = {0};
for (;;) {
    int byte = getchar();
    size_t n = m2_feed(&stream, byte);
    if (byte == EOF && !n) break;
    if (n && m2_scaled_pressure_decode(&decoded, stream.frame, n)) {
        /* Use decoded.f_press_abs here. */
    }
}
```

`m2_feed` returns CRC-checked unsigned frames from the generated dialect. It rescans after damage without splitting valid payloads. Keep state across continuous reads. An inflated length may delay recovery until the candidate fills; at EOF, a serial timeout or the end of a datagram, pass `-1` repeatedly until it returns zero. Consume each frame before the next call. Transport and sequence tracking are caller-owned. Use IEEE 754 floats and doubles.

Tests (Python 3.11+ and a C99 compiler): `python3 -m unittest`.

Run `python3 verify_common.py` to check all 235 common-dialect messages against the official C library. It uses Git to fetch pinned XML and C headers into a temporary directory, then compiles and runs a comparison of decoded fields and exact frame bytes for two payloads per message.
