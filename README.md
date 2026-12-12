# MAVLink barometer

Send and receive MAVLink 2 `SCALED_PRESSURE` over UDP using the common dialect. No flight stack required.

```sh
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python barometer.py listen 127.0.0.1
```

In another terminal, pipe samples into the publisher:

```sh
printf '1000 1013.25 0 21.5\n1100 999.5 -0.25 -4.32\n' | .venv/bin/python barometer.py publish 127.0.0.1
```

Each line: milliseconds since boot, absolute hPa, differential hPa, °C. Invalid rows are skipped. UDP port 14550 by default; each datagram must contain complete frames.

Tests (Python 3.11+): `.venv/bin/python -m unittest`.
