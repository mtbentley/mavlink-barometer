"""MAVLink 2 over UDP. Publish one whitespace-separated sample per stdin line:
boot_ms absolute_hPa differential_hPa temperature_C. Use a dedicated UDP port.
Each UDP datagram must contain complete frames. Invalid samples are skipped.
"""
import argparse
from dataclasses import dataclass
import socket
import struct
import sys

# common.xml: SCALED_PRESSURE (29), excluding the optional second temperature.
PRESSURE = struct.Struct('<Iffh')
CRC_EXTRA = 115
EXTRAS = {0: 50, 29: CRC_EXTRA, 105: 93, 137: 195, 143: 131}
HIGHRES = struct.Struct('<Q36xff4xfH')
PRESSURE_NAMES = {29: 'SCALED_PRESSURE', 137: 'SCALED_PRESSURE2', 143: 'SCALED_PRESSURE3'}
BASE_LENGTHS = {0: 9, 105: HIGHRES.size, **dict.fromkeys(PRESSURE_NAMES, PRESSURE.size)}
ABS_UPDATED, DIFF_UPDATED, TEMP_UPDATED = 1 << 9, 1 << 10, 1 << 12
ONBOARD_COMPUTER = 191


@dataclass(frozen=True, slots=True)
class Sample:
    system: int
    component: int
    message: str
    timestamp_us: int
    absolute: float
    differential: float
    temperature_cdeg: float
    imu_id: int | None = None
    fields_updated: int | None = None

    @property
    def clock(self):
        # HIGHRES_IMU uses magnitude, not a flag, to distinguish modern
        # Unix timestamps from uptime. SCALED_PRESSURE* is always uptime.
        return 'unix' if self.imu_id is not None and self.timestamp_us >= 10**15 else 'boot'


def _crc(body):
    crc = 0xffff
    for byte in body:
        x = (crc ^ byte) & 0xff
        x ^= (x << 4) & 0xff
        crc = (crc >> 8) ^ (x << 8) ^ (x << 3) ^ (x >> 4)
    return crc


def checksum(body, extra=CRC_EXTRA):
    # CRC-16/MCRF4XX over header (without magic), payload and CRC_EXTRA.
    return struct.pack('<H', _crc(body + bytes([extra])))


def _opaque_frame(body, trailer):
    # Rewind the last CRC byte. An unknown CRC_EXTRA can only affect the
    # low byte before these shifts. This is a framing hint, not acceptance.
    state = int.from_bytes(trailer, 'little')
    for _ in range(8):
        bit = state >> 15
        state = ((state ^ (0x8408 if bit else 0)) << 1) | bit
    return state >> 8 == _crc(body) >> 8


def encode(sequence, system_id, timestamp, absolute, differential, temperature,
           *, component_id=ONBOARD_COMPUTER):
    if not 1 <= system_id <= 255 or not 1 <= component_id <= 255:
        raise ValueError('source IDs must be 1..255')
    payload = PRESSURE.pack(timestamp, absolute, differential, temperature)
    # MAVLink 2 trims trailing zeros but always retains the first byte.
    payload = payload.rstrip(b'\0') or b'\0'
    body = bytes((len(payload), 0, 0, sequence, system_id, component_id,
                  29, 0, 0)) + payload
    return b'\xfd' + body + checksum(body)


def samples(datagram, *, qgc=False):
    offset = 0
    while offset + 8 <= len(datagram):
        start = offset
        # A damaged length is not a boundary. Advance past the whole packet
        # only after checking it; otherwise retry every subsequent marker.
        offset += 1
        magic, size = datagram[start:start + 2]
        if magic == 0xfd:
            if start + 10 > len(datagram):
                return
            flags = datagram[start + 2]
            system, component = datagram[start + 5:start + 7]
            message = int.from_bytes(datagram[start + 7:start + 10], 'little')
            payload = start + 10
        elif magic == 0xfe:  # MAVLink 1 has a shorter header and no flags.
            flags = 0
            system, component, message = datagram[start + 3:start + 6]
            payload = start + 6
        else:
            continue

        end = payload + size
        after = end + 2 + (13 if flags & 1 else 0)
        if not size or after > len(datagram):
            continue
        body, trailer = datagram[start + 1:end], datagram[end:end + 2]
        if flags or message not in EXTRAS:
            if _opaque_frame(body, trailer):
                offset = after
            continue
        if magic == 0xfe and size != BASE_LENGTHS[message]:
            continue
        if checksum(body, EXTRAS[message]) != trailer:
            continue
        offset = after
        if not qgc and message != 29:
            continue
        if message == 0:
            print(f'{system}:{component} HEARTBEAT', file=sys.stderr, flush=True)
            continue
        if message == 105:
            data = datagram[payload:min(end, payload + HIGHRES.size)].ljust(HIGHRES.size, b'\0')
            us, absolute, diff, temp, updated = HIGHRES.unpack(data)
            if updated & ABS_UPDATED:
                imu_id = datagram[payload + HIGHRES.size] if size > HIGHRES.size else 0
                yield Sample(system, component, 'HIGHRES_IMU', us, absolute, diff,
                             temp * 100, imu_id, updated)
            continue
        data = datagram[payload:min(end, payload + PRESSURE.size)]
        ms, absolute, diff, temp = PRESSURE.unpack(data.ljust(PRESSURE.size, b'\0'))
        yield Sample(system, component, PRESSURE_NAMES[message], ms * 1000, absolute, diff, temp)


def publish(sock, system_id, component_id):
    sequence = 0
    for number, line in enumerate(sys.stdin, 1):
        fields = line.split()
        if not fields:
            continue
        try:
            ms, absolute, differential, temperature = fields
            timestamp = int(ms)
            if not 0 <= timestamp <= 0xffffffff:
                raise ValueError('boot_ms outside uint32 range')
            pressures = float(absolute), float(differential)
            if not all(abs(p) <= 3.4028234663852886e38 for p in pressures):
                raise ValueError('pressure outside finite float32 range')
            celsius = float(temperature)
            if not -327.68 <= celsius <= 327.67:
                raise ValueError('temperature outside -327.68..327.67 C')
        except ValueError as error:
            print(f'Skipping line {number}: {error}', file=sys.stderr)
            continue
        sock.send(encode(sequence, system_id, timestamp, *pressures, round(celsius * 100),
                         component_id=component_id))
        sequence = (sequence + 1) & 0xff


def format_sample(sample, *, qgc=False):
    source = f'{sample.system}:{sample.component}'
    updated = sample.fields_updated
    if updated is not None:
        source += (f' {sample.message} id={sample.imu_id} {sample.clock}={sample.timestamp_us} us'
                   f' updated=0x{updated:04x}')
    else:
        if qgc:
            source += f' {sample.message} boot='
        else:
            source += ' '
        source += f'{sample.timestamp_us // 1000} ms'
    diff = (f'{sample.differential:.2f} hPa' if updated is None or updated & DIFF_UPDATED
            else 'unchanged')
    temp = (f'{sample.temperature_cdeg / 100:.2f} C' if updated is None or updated & TEMP_UPDATED
            else 'unchanged')
    return f'{source}  abs={sample.absolute:.2f} hPa  diff={diff}  temp={temp}'


def listen(sock, *, qgc=False):
    while True:
        for sample in samples(sock.recv(65535), qgc=qgc):
            print(format_sample(sample, qgc=qgc), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['publish', 'listen', 'qgc'])
    parser.add_argument('host', help='destination for publish, local bind address for listen/qgc')
    parser.add_argument('--port', type=int, help='UDP port (qgc: 14445, otherwise: 14550)')
    parser.add_argument('--system-id', type=int, default=1)
    parser.add_argument('--component-id', type=int, default=ONBOARD_COMPUTER)
    args = parser.parse_args()
    if not 1 <= args.system_id <= 255 or not 1 <= args.component_id <= 255:
        parser.error('--system-id and --component-id must be 1..255')
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        port = args.port if args.port is not None else (14445 if args.mode == 'qgc' else 14550)
        address = (args.host, port)
        if args.mode == 'publish':
            sock.connect(address)
            publish(sock, args.system_id, args.component_id)
        else:
            sock.bind(address)
            listen(sock, qgc=args.mode == 'qgc')


if __name__ == '__main__':
    main()
