# MAVLink barometer

> [!WARNING]
> **Demo only.** This code has never been tested or used on a real vehicle. Do not use it for flight or production telemetry.

Send and receive unsigned MAVLink 2 `SCALED_PRESSURE` over UDP with just the Python standard library.

```sh
python3 barometer.py listen 127.0.0.1
```

In another terminal, pipe samples into the publisher:

```sh
printf '1000 1013.25 0 21.5\n1100 999.5 -0.25 -4.32\n' | python3 barometer.py publish 127.0.0.1
```

Each line: milliseconds since boot, absolute hPa, differential hPa, °C. Invalid rows are skipped. UDP port 14550 by default; each datagram must contain complete frames.

Tests (Python 3.11+): `python3 -m unittest`.
