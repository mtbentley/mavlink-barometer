# MAVLink barometer

**Demo only.** Built for a [programming challenge on Bluesky](https://bsky.app/profile/mightyapollo.bsky.social/post/3n4iosbvkv22j). Tested on localhost, not on a drone. Don’t use it for flight or production telemetry.

## Query a QGroundControl `.tlog` directly in SQLite

On Linux with Python 3.11+, a C99 compiler and SQLite 3.31+ development headers, point the generator at a local [dialect XML with its includes](https://github.com/mavlink/mavlink/tree/master/message_definitions/v1.0):

```sh
mkdir -p build
python3 generate_sqlite.py path/to/common.xml -o build/dialect.h
cc -std=c99 -O2 -fPIC -shared -Ibuild mavlink.c -o build/mavlink.so
sqlite3 :memory:
```

```sql
.load ./build/mavlink
SELECT system_id, avg(press_abs) AS hpa, min(temperature)/100.0 AS min_c
FROM mavlink('recording.tlog')
WHERE message = 'SCALED_PRESSURE'
GROUP BY system_id;
```

Each scan reads the file sequentially without importing it. `timestamp_us` is the log's UTC timestamp, not `time_boot_ms`. Other metadata: `system_id`, `component_id`, `packet_seq`, `msg_id`, `message`. Payload columns use XML names and raw units; absent fields are NULL, trimmed bytes zero-filled. Character arrays are text, numeric arrays little-endian blobs, and unsigned integers above SQLite's signed range decimal text. Name collisions with metadata, `path` or rowid aliases get a `field_` prefix, as do names already starting with `field_`.

Input: eight-byte big-endian microseconds followed by one MAVLink 1 or 2 frame per record. Unknown, signed and CRC-invalid frames are skipped. Broken framing or truncation stops the query. Use only with trusted SQL: the extension opens local paths.

## UDP demo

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

Tests: `python3 -m unittest` (Linux, Python 3.11+ with SQLite extension loading, SQLite development headers and a C99 compiler).

Run `python3 verify_common.py` to check all 235 common-dialect messages against the official C library. It uses Git to fetch pinned XML and C headers into a temporary directory, then compiles and runs a comparison of decoded fields and exact frame bytes for two payloads per message.
