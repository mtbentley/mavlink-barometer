# MAVLink barometer

**Demo only.** Built for a [programming challenge on Bluesky](https://bsky.app/profile/mightyapollo.bsky.social/post/3n4iosbvkv22j). Tested on localhost, not on a drone. Don’t use it for flight or production telemetry.

Send and receive unsigned MAVLink 2 `SCALED_PRESSURE` over UDP with just the Python standard library.

```sh
python3 barometer.py listen 127.0.0.1
```

In another terminal, pipe samples into the publisher:

```sh
printf '1000 1013.25 0 21.5\n1100 999.5 -0.25 -4.32\n' | python3 barometer.py publish 127.0.0.1
```

Each line: milliseconds since boot, absolute hPa, differential hPa, °C. Invalid rows are skipped. UDP port 14550 by default; each datagram must contain complete frames.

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

Pass sequence, system ID and component ID in that order. Encode returns the byte count or zero for insufficient capacity. Decode takes one complete unsigned MAVLink 2 frame. Use one generated header per program on systems with IEEE 754 floats and doubles. Transport and sequence tracking are up to the caller.

Tests (Python 3.11+ and a C99 compiler): `python3 -m unittest`.

Run `python3 verify_common.py` to check all 235 common-dialect messages against the official C library. It uses Git to fetch pinned XML and C headers into a temporary directory, then compiles and runs a comparison of decoded fields and exact frame bytes for two payloads per message.
