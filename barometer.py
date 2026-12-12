"""MAVLink 2 over UDP. Publish one whitespace-separated sample per stdin line:
boot_ms absolute_hPa differential_hPa temperature_C. Use a dedicated UDP port.
Each UDP datagram must contain complete frames. Invalid samples are skipped.
"""
import argparse
import socket
import struct
import sys

# common.xml: SCALED_PRESSURE (29), excluding the optional second temperature.
PRESSURE = struct.Struct('<Iffh')
CRC_EXTRA = 115
ONBOARD_COMPUTER = 191


def checksum(body):
    # CRC-16/MCRF4XX over header (without magic), payload and CRC_EXTRA.
    crc = 0xffff
    for byte in body + bytes([CRC_EXTRA]):
        x = (crc ^ byte) & 0xff
        x ^= (x << 4) & 0xff
        crc = (crc >> 8) ^ (x << 8) ^ (x << 3) ^ (x >> 4)
    return struct.pack('<H', crc)


def encode(sequence, system_id, timestamp, absolute, differential, temperature):
    payload = PRESSURE.pack(timestamp, absolute, differential, temperature)
    # MAVLink 2 trims trailing zeros but always retains the first byte.
    payload = payload.rstrip(b'\0') or b'\0'
    body = bytes((len(payload), 0, 0, sequence, system_id, ONBOARD_COMPUTER,
                  29, 0, 0)) + payload
    return b'\xfd' + body + checksum(body)


def samples(datagram):
    offset = 0
    while offset + 8 <= len(datagram):
        start = offset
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
            offset += 1
            continue

        end = payload + size
        offset = end + 2 + (13 if flags & 1 else 0)
        if offset > len(datagram):
            return
        if flags or message != 29 or not size:
            continue
        if checksum(datagram[start + 1:end]) != datagram[end:offset]:
            continue
        data = datagram[payload:min(end, payload + PRESSURE.size)]
        yield system, component, *PRESSURE.unpack(data.ljust(PRESSURE.size, b'\0'))


def publish(sock, system_id):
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
        sock.send(encode(sequence, system_id, timestamp, *pressures, round(celsius * 100)))
        sequence = (sequence + 1) & 0xff


def listen(sock):
    while True:
        for system, component, ms, absolute, differential, temp in samples(sock.recv(65535)):
            print(f'{system}:{component} {ms} ms  abs={absolute:.2f} hPa  '
                  f'diff={differential:.2f} hPa  temp={temp / 100:.2f} C', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['publish', 'listen'])
    parser.add_argument('host', help='destination for publish, local bind address for listen')
    parser.add_argument('--port', type=int, default=14550)
    parser.add_argument('--system-id', type=int, default=1)
    args = parser.parse_args()
    if not 1 <= args.system_id <= 255:
        parser.error('--system-id must be 1..255')
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        address = (args.host, args.port)
        if args.mode == 'publish':
            sock.connect(address)
            publish(sock, args.system_id)
        else:
            sock.bind(address)
            listen(sock)


if __name__ == '__main__':
    main()
