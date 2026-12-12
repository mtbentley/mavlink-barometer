"""Boot the Pi Linux sender against QEMU I2C and USB Ethernet; check UDP output."""
import argparse
from pathlib import Path
import shutil
import socket
import subprocess as sp
import sys
import tempfile
import time

from barometer import checksum, samples
from verify_qgc import running


HERE = Path(__file__).resolve().parent


def initramfs(work):
    root = work / 'ramfs'
    shutil.copy(HERE / 'integration/init', root / 'init')
    shutil.copy(HERE / 'build/pi-sender', root / 'pi-sender')
    files = ''.join(f'{p.relative_to(root)}\n' for p in sorted(root.rglob('*')))
    with (work / 'initramfs.cpio').open('wb') as archive:
        sp.run(['cpio', '-o', '-H', 'newc', '--quiet'], cwd=root, input=files.encode(),
               stdout=archive, check=True)


def check_packet(frame, number):
    if (len(frame) < 13 or frame[0] != 253 or len(frame) != 12 + frame[1] or
            frame[2:7] != bytes([0, 0, number % 256, 42, 191])):
        raise AssertionError(f'unexpected header at packet {number}: {frame.hex()}')
    if number % 2 == 0:
        if (frame[7:-2] != bytes([0, 0, 0, 0, 0, 0, 0, 18, 8, 0, 4, 3]) or
                frame[-2:] != checksum(frame[1:-2], 50)):
            raise AssertionError(f'invalid heartbeat: {frame.hex()}')
        return None
    [(_, _, ms, pressure, differential, temperature)] = samples(frame)
    # Linux DPS310 reports integer Pa, unlike the floating-point bare-metal driver.
    if abs(pressure - 929.46) > 0.02 or temperature != 2474 or differential != 0:
        raise AssertionError((ms, pressure, differential, temperature))
    return ms


def capture(work, pairs, output):
    sp.run(['ip', 'link', 'set', 'lo', 'up'], check=True)
    command = ['qemu-system-aarch64', '-M', 'raspi3b', '-display', 'none', '-monitor', 'none',
               '-serial', 'stdio', '-no-reboot', '-kernel', 'Image', '-dtb', 'pi.dtb',
               '-initrd', 'initramfs.cpio', '-append',
               'earlycon=pl011,mmio32,0x3f201000 console=ttyAMA0,115200 maxcpus=1 panic=1',
               '-device', 'dps310,bus=i2c-bus.1,address=0x77', '-netdev', 'user,id=net',
               '-device', 'usb-net,netdev=net', '-icount', 'shift=3,sleep=off']
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp, (work / 'boot.log').open('wb') as log:
        udp.bind(('127.0.0.1', 14550))
        udp.settimeout(12)
        frames = []
        timestamps = []
        restarted = False
        deadline = time.monotonic() + 60
        with running(command, cwd=work, stdout=log, stderr=sp.STDOUT) as guest:
            while not restarted or len(frames) < 2 * pairs:
                if guest.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError('guest stopped or timed out')
                frame = udp.recv(512)
                if frame[4:5] == b'\0' and frames and not restarted:
                    if not timestamps or len(frames) > 8 or len(frames) % 2:
                        raise AssertionError('unexpected sequence reset')
                    restarted = True
                    frames.clear()
                    timestamps.clear()
                ms = check_packet(frame, len(frames))
                if ms is not None:
                    if timestamps and not 900 <= ms - timestamps[-1] <= 1100:
                        raise AssertionError(f'bad sample interval: {timestamps[-1]} -> {ms}')
                    timestamps.append(ms)
                frames.append(frame)
    boot = (work / 'boot.log').read_text(errors='replace')
    for marker in ('IIO detached: sender stopped', 'IIO rebound: restarting sender'):
        if marker not in boot:
            raise AssertionError(marker)
    print(f'{pairs} post-restart samples over {timestamps[-1] - timestamps[0]} guest ms; '
          'DPS310 unbind, sender exit, rebind and supervised restart passed.')
    with output.open('wb') as stream:
        for frame in frames:
            stream.write(bytes([len(frame)]))
            stream.write(frame)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('work', type=Path, nargs='?', default=Path('build/linux-pi'))
    parser.add_argument('--pairs', type=int, default=130)
    parser.add_argument('--wire', action='store_true', help='also run tshark and official C checks')
    args = parser.parse_args()
    if args.pairs < 2:
        parser.error('at least two samples required')
    work = args.work.resolve()
    initramfs(work)
    with tempfile.TemporaryDirectory() as tmp:
        output = Path(tmp) / 'frames.bin'
        try:
            sp.run(['unshare', '--map-current-user', '--net', '--keep-caps', sys.executable,
                    '-c', 'from verify_linux import capture; import sys; from pathlib import Path; '
                    'capture(Path(sys.argv[1]), int(sys.argv[2]), Path(sys.argv[3]))',
                    work, str(args.pairs), output], cwd=HERE, check=True)
        except sp.CalledProcessError:
            if (work / 'boot.log').exists():
                print((work / 'boot.log').read_text(errors='replace')[-3500:], file=sys.stderr)
            raise
        if args.wire:
            import verify_wire
            with output.open('rb') as stream:
                verify_wire.verify([stream.read(size[0]) for size in iter(lambda: stream.read(1), b'')])


if __name__ == '__main__':
    main()
