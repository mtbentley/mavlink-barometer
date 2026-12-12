"""Forward fixed sensor frames through real QGroundControl 4.4.5 on Linux."""
from contextlib import contextmanager, ExitStack
import os
from pathlib import Path
import select
import socket
import subprocess as sp
import sys
import tempfile
import time

from generate import generate
from verify_common import fetch, XML_REV


HERE = Path(__file__).resolve().parent
INPUT = ('127.0.0.1', 14550)
OUTPUT = ('127.0.0.1', 14445)
# Independent pymavlink 2.4.50 vectors, sys 42 / comp 1. PRESSURE2 uses v1.
HEARTBEAT = bytes.fromhex('fd090000002a010000000000000002030004039f13')
FRAMES = [
    bytes.fromhex('fd0e0000012a011d0000d204000000507d440000000066084d83'),
    bytes.fromhex('fe0e022a0189d304000000a07944000000003efef62b'),
    bytes.fromhex('fd0e0000032a018f0000d404000000407a440000803fc409f1cd'),
    bytes.fromhex('fd3e0000042a0169000008e0120000000000' + '00' * 36 +
                  '00c07a4400000040000000000000b841001612d7'),
]
EXPECTED = [
    '42:1 1234 ms  abs=1013.25 hPa  diff=0.00 hPa  temp=21.50 C',
    '42:1 1235 ms  abs=998.50 hPa  diff=0.00 hPa  temp=-4.50 C',
    '42:1 1236 ms  abs=1001.00 hPa  diff=1.00 hPa  temp=25.00 C',
    '42:1 1237 ms  abs=1003.00 hPa  diff=2.00 hPa  temp=23.00 C',
]


@contextmanager
def running(command, **kwargs):
    with sp.Popen(command, **kwargs) as process:
        try:
            yield process
        finally:
            process.terminate()
            try:
                process.wait(timeout=5)
            except sp.TimeoutExpired:
                process.kill()


def check_pi(executable, listener):
    # The process reads the same two attributes as on a Pi with an IIO driver.
    Path('in_pressure_input').write_text('101.325000\n')
    Path('in_temp_input').write_text('-4320\n')
    with running(['qemu-aarch64', executable, INPUT[0], '42', '.']) as pi:
        deadline = time.monotonic() + 25
        while time.monotonic() < deadline:
            if pi.poll() is not None:
                raise RuntimeError(f'Pi sender exited with {pi.returncode}')
            if select.select([listener.stderr], [], [], 0.5)[0]:
                if listener.stderr.readline().strip() == b'42:191 HEARTBEAT':
                    break
        else:
            raise TimeoutError('No Pi heartbeat forwarded by QGC')
        if not select.select([listener.stdout], [], [], 3)[0]:
            raise TimeoutError('Missing Pi pressure sample')
        output = listener.stdout.readline().decode().strip()
        if not (output.startswith('42:191 ') and
                output.endswith(' ms  abs=1013.25 hPa  diff=0.00 hPa  temp=-4.32 C')):
            raise AssertionError(output)
        print('AArch64 via QGC:', output, flush=True)


def run_isolated():
    sp.run(['ip', 'link', 'set', 'lo', 'up'], check=True)
    root = Path.cwd()
    config = root / 'config/QGroundControl.org/QGroundControl.ini'
    config.parent.mkdir(parents=True)
    config.write_text('[General]\nforwardMavlink=true\n'
                      f'forwardMavlinkHostName={OUTPUT[0]}:{OUTPUT[1]}\n')
    env = dict(os.environ, HOME=str(root), XDG_CONFIG_HOME=str(root / 'config'),
               XDG_DATA_HOME=str(root / 'data'), XDG_CACHE_HOME=str(root / 'cache'),
               XDG_RUNTIME_DIR=str(root), QT_QPA_PLATFORM='xcb', QT_QUICK_BACKEND='software')
    for key in ('DBUS_SESSION_BUS_ADDRESS', 'WAYLAND_DISPLAY'):
        env.pop(key, None)

    with ExitStack() as stack:
        log = stack.enter_context(open('qgc.log', 'w'))
        display = stack.enter_context(running(['Xvfb', '-displayfd', '1', '-nolisten', 'tcp'],
                                              env=env, stdout=sp.PIPE, stderr=log))
        if not select.select([display.stdout], [], [], 10)[0]:
            raise TimeoutError('Xvfb did not start')
        env['DISPLAY'] = ':' + str(int(display.stdout.readline()))
        qgc = stack.enter_context(running(['QGroundControl'], env=env, stdout=log, stderr=log))
        command = [sys.executable, HERE / 'barometer.py', 'qgc', OUTPUT[0]]
        if len(sys.argv) == 2:
            with running(command, bufsize=0, stdout=sp.PIPE, stderr=sp.PIPE) as listener:
                check_pi(sys.argv[1], listener)
            return
        sender = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
        with running(command, bufsize=0, stdout=sp.PIPE, stderr=sp.PIPE) as listener:
            deadline = time.monotonic() + 25
            while time.monotonic() < deadline:
                if qgc.poll() is not None or listener.poll() is not None:
                    raise RuntimeError('QGC or listener exited during startup')
                sender.sendto(HEARTBEAT, INPUT)
                if select.select([listener.stderr], [], [], 0.25)[0]:
                    # QGC also emits a ground-station heartbeat; require our source.
                    if listener.stderr.readline().strip() == b'42:1 HEARTBEAT':
                        break
            else:
                raise TimeoutError('QGC did not forward the source heartbeat')
            for frame, expected in zip(FRAMES, EXPECTED, strict=True):
                sender.sendto(frame, INPUT)
                if not select.select([listener.stdout], [], [], 3)[0]:
                    raise TimeoutError(f'missing Python output: {expected}')
                actual = listener.stdout.readline().decode().strip()
                if actual != expected:
                    raise AssertionError(f'{actual!r} != {expected!r}')
                print(actual, flush=True)

        # Take over the forwarding port and feed the actual received bytes to C.
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as receiver:
            receiver.bind(OUTPUT)
            stream = bytearray()
            for frame in FRAMES:
                sender.sendto(frame, INPUT)
                deadline = time.monotonic() + 3
                while time.monotonic() < deadline:
                    receiver.settimeout(max(0.01, deadline - time.monotonic()))
                    packet = receiver.recv(65535)
                    stream.extend(packet)
                    if packet == frame:
                        break
                else:
                    raise TimeoutError('missing forwarded frame for C decoder')
            sp.run([root / 'decode'], input=stream, check=True, timeout=5)
        print('QGC forwarded all four readings to Python and generated C.')


def main():
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        if len(sys.argv) > 2:
            raise SystemExit('usage: verify_qgc.py [pi-sender]')
        sender = [Path(sys.argv[1]).resolve(strict=True)] if len(sys.argv) == 2 else []
        if not sender:
            xml = fetch(root, 'mavlink', XML_REV) / 'message_definitions/v1.0/common.xml'
            names = {'SCALED_PRESSURE', 'SCALED_PRESSURE2', 'SCALED_PRESSURE3', 'HIGHRES_IMU'}
            (root / 'generated.h').write_text(generate(xml, names))
            sp.run([os.environ.get('CC', 'cc'), '-std=c99', '-I', root, HERE / 'verify_qgc.c',
                    '-o', 'decode'], cwd=root, check=True)
        # Fetch and compile before entering a fresh loopback-only network namespace.
        try:
            sp.run(['unshare', '--map-current-user', '--net', '--keep-caps', sys.executable,
                    '-c', 'from verify_qgc import run_isolated; run_isolated()', *sender],
                   cwd=root, env=dict(os.environ, PYTHONPATH=str(HERE)), check=True)
        except sp.CalledProcessError:
            log = root / 'qgc.log'
            if log.exists():
                print(log.read_text(errors='replace')[-3000:], file=sys.stderr)
            raise


if __name__ == '__main__':
    main()
