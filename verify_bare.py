"""Boot the real Pi image in QEMU, with and without a DPS310 attached."""
import argparse
import os
import select
import subprocess
import time

from barometer import checksum, samples


def read_exact(pipe, count, deadline):
    result = bytearray()
    while len(result) < count:
        if not select.select([pipe], [], [], max(0, deadline - time.monotonic()))[0]:
            raise TimeoutError('no complete UART frame from firmware')
        block = os.read(pipe.fileno(), count - len(result))
        if not block:
            raise RuntimeError('QEMU closed the serial port')
        result.extend(block)
    return bytes(result)


def verify(image, system, component, sensor):
    command = ['qemu-system-aarch64', '-M', 'raspi3b', '-display', 'none',
               '-monitor', 'none', '-serial', 'stdio', '-kernel', image]
    if sensor:
        command.extend(['-device', 'dps310,bus=i2c-bus.1,address=0x77'])
    with subprocess.Popen(command, stdout=subprocess.PIPE, bufsize=0) as board:
        try:
            deadline = time.monotonic() + 8
            timestamps = []
            for seq in range(5 if sensor else 3):
                header = read_exact(board.stdout, 10, deadline)
                frame = header + read_exact(board.stdout, header[1] + 2, deadline)
                if header[:1] != b'\xfd' or header[2:7] != bytes([0, 0, seq, system, component]):
                    raise AssertionError(frame.hex())
                msg = int.from_bytes(header[7:], 'little')
                if msg == 0:
                    if checksum(frame[1:-2], 50) != frame[-2:]:
                        raise AssertionError('bad heartbeat CRC')
                    state = (3 if seq == 0 else 4) if sensor else 5
                    if frame[10:-2] != bytes([0, 0, 0, 0, 18, 8, 0, state, 3]):
                        raise AssertionError(f'unexpected heartbeat: {frame.hex()}')
                elif sensor and msg == 29:
                    [(sysid, compid, ms, pressure, diff, temp)] = samples(frame)
                    # QEMU's DPS310 factory coefficients and ADC values, 1x precision.
                    if abs(pressure - 929.463114) > 0.001 or diff != 0 or temp != 2474:
                        raise AssertionError((pressure, diff, temp))
                    print(f'{sysid}:{compid} {ms} ms {pressure:.3f} hPa {temp / 100:.2f} C')
                    timestamps.append(ms)
                else:
                    raise AssertionError(f'unexpected message {msg}')
            if sensor and (len(timestamps) != 2 or not 900 <= timestamps[1] - timestamps[0] <= 1100):
                raise AssertionError(timestamps)
            if not sensor:
                print('Missing sensor: three critical heartbeats, no pressure samples.')
        finally:
            board.terminate()
            board.wait(timeout=5)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--image', default='build/bare/kernel8.img')
    parser.add_argument('--system-id', type=int, default=42)
    parser.add_argument('--component-id', type=int, default=191)
    args = parser.parse_args()
    if not 1 <= args.system_id <= 255 or not 1 <= args.component_id <= 255:
        parser.error('--system-id and --component-id must be 1..255')
    for attached in (True, False):
        verify(args.image, args.system_id, args.component_id, attached)
