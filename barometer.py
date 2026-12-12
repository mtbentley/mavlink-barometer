"""MAVLink 2 over UDP. Publish one whitespace-separated sample per stdin line:
boot_ms absolute_hPa differential_hPa temperature_C. Use a dedicated UDP port.
Each UDP datagram must contain complete frames. Invalid samples are skipped.
"""
import argparse
import socket
import sys

from pymavlink.dialects.v20 import common


class UdpWriter:
    def __init__(self, sock):
        self.write = sock.send


def publish(sock, system_id):
    mav = common.MAVLink(UdpWriter(sock), srcSystem=system_id,
                         srcComponent=common.MAV_COMP_ID_ONBOARD_COMPUTER)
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
        mav.scaled_pressure_send(timestamp, *pressures, round(celsius * 100))


def listen(sock):
    decoder = common.MAVLink(None)
    decoder.robust_parsing = True
    while True:
        # Never complete a truncated frame with bytes from the next datagram.
        if decoder.buf_len():
            decoder = common.MAVLink(None)
            decoder.robust_parsing = True
        for msg in decoder.parse_buffer(sock.recv(65535)) or ():
            if msg.get_type() == 'SCALED_PRESSURE':
                print(f'{msg.get_srcSystem()}:{msg.get_srcComponent()} '
                      f'{msg.time_boot_ms} ms  abs={msg.press_abs:.2f} hPa  '
                      f'diff={msg.press_diff:.2f} hPa  temp={msg.temperature / 100:.2f} C',
                      flush=True)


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
