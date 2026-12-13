"""Check forwarding and the Pi or K64F sender's live MAVLink Inspector view in QGC 4.4.5."""
import argparse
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


def check_inspector(env, screenshot, replay=None, component=191):
    # QGC 4.4.5, English, 1400x800 at 96 DPI. Wait for each control to be
    # rendered before clicking: the Analyze Tools page loads asynchronously.
    def click(x, y):
        sp.run(['xdotool', 'mousemove', str(x), str(y), 'click', '1'],
               env=env, check=True, timeout=5)

    def wait_for(region, label, ready, sample=None):
        deadline = time.monotonic() + 10
        while True:
            if replay and sample is not None:
                replay(sample)
            image = sp.check_output(['magick', 'import', '-window', 'root', 'png:-'],
                                    env=env, timeout=5)
            crop = sp.check_output(['magick', 'png:-', '-crop', region, '+repage',
                                    '-resize', '300%', '-negate', 'png:-'], input=image, timeout=5)
            text = sp.check_output(['tesseract', 'stdin', 'stdout', '--psm', '6'],
                                   input=crop, timeout=5).decode()
            if ready(text):
                return image, text
            if time.monotonic() >= deadline:
                screenshot.write_bytes(image)
                raise AssertionError(f'Missing {label} ({screenshot}), OCR:\n{text}')
            time.sleep(0.2)

    def pressure_fields(text, pressure, temperature):
        rows = {tuple(line.split()) for line in text.splitlines()}
        return (any(row[:3] == ('Message:', 'SCALED_PRESSURE', '(29)') for row in rows)
                and any(len(row) == 2 and row[0] == 'Count:' and row[1].isdigit()
                        and int(row[1]) >= 2 for row in rows)
                and {('Component:', str(component)), ('press_abs', pressure),
                     ('press_diff', '0'), ('temperature', temperature)} <= rows)

    click(24, 22)  # Select Tool
    wait_for('180x45+610+379', 'Analyze Tools', lambda text: 'Analyze Tools' in text)
    click(700, 400)
    wait_for('178x54+1+220', 'MAVLink Inspector', lambda text: 'MAVLink Inspector' in text)
    click(100, 248)
    # Inspector subscribes only when opened. Feed the first sample until seen.
    wait_for('220x40+194+160', 'SCALED_PRESSURE', lambda text: 'SCALED_PRESSURE' in text, 0)
    click(300, 180)

    # OCR the message details and name/value columns, not the message list.
    def check_fields(index, pressure, temperature):
        image, text = wait_for('440x290+416+99', 'live pressure fields',
                               lambda t: pressure_fields(t, pressure, temperature), index)
        screenshot.write_bytes(image)
        print(f'QGC MAVLink Inspector ({screenshot}):\n{text}', flush=True)

    check_fields(0, '1013.25', '-432')
    if replay:
        check_fields(1, '987.65', '2150')


def check_k64(messages, sender, listener, env, screenshot):
    heartbeat = messages[0]
    source = f'{heartbeat.get_srcSystem()}:{heartbeat.get_srcComponent()}'
    expected_heartbeat = f'{source} HEARTBEAT'.encode()
    # Repeat only the captured heartbeat until QGC and the listener are ready.
    deadline = time.monotonic() + 25
    while time.monotonic() < deadline:
        sender.sendto(heartbeat.get_msgbuf(), INPUT)
        if select.select([listener.stderr], [], [], 0.25)[0]:
            if listener.stderr.readline().strip() == expected_heartbeat:
                break
    else:
        raise TimeoutError('No K64F heartbeat forwarded by QGC')

    def replay(index):
        sender.sendto(messages[2 * index].get_msgbuf(), INPUT)
        msg = messages[2 * index + 1]
        sender.sendto(msg.get_msgbuf(), INPUT)
        if not select.select([listener.stdout], [], [], 3)[0]:
            raise TimeoutError('Missing K64F pressure sample')
        output = listener.stdout.readline().decode().strip()
        expected = (f'{source} {msg.time_boot_ms} ms  abs={msg.press_abs:.2f} hPa  '
                    f'diff=0.00 hPa  temp={msg.temperature / 100:.2f} C')
        if output != expected:
            raise AssertionError(f'{output!r} != {expected!r}')
        print('K64F via QGC:', output, flush=True)

    if screenshot:
        check_inspector(env, screenshot, replay, component=heartbeat.get_srcComponent())
    else:
        replay(0)
        replay(1)


def check_pi(executable, listener, env, screenshot):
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
        if screenshot:
            check_inspector(env, screenshot)


def run_isolated():
    sp.run(['ip', 'link', 'set', 'lo', 'up'], check=True)
    root = Path.cwd()
    config = root / 'config/QGroundControl.org/QGroundControl.ini'
    config.parent.mkdir(parents=True)
    screenshot = Path(sys.argv[2]) if len(sys.argv) == 3 else None
    if sys.argv[1:2] == ['--k64']:
        from verify_k64 import capture_uart
        messages = capture_uart()
    else:
        messages = None
    config.write_text('[General]\nforwardMavlink=true\n'
                      f'forwardMavlinkHostName={OUTPUT[0]}:{OUTPUT[1]}\n'
                      'firstRunPromptIdsShown="1,2"\nappFontPointSize=10\n'
                      '[MainWindowState]\nwidth=1400\nheight=800\nvisibility=2\nx=0\ny=0\n')
    env = dict(os.environ, HOME=str(root), XDG_CONFIG_HOME=str(root / 'config'),
               XDG_DATA_HOME=str(root / 'data'), XDG_CACHE_HOME=str(root / 'cache'),
               XDG_RUNTIME_DIR=str(root), QT_QPA_PLATFORM='xcb', QT_QUICK_BACKEND='software',
               LC_ALL='C.UTF-8', QT_SCALE_FACTOR='1', QT_AUTO_SCREEN_SCALE_FACTOR='0')
    for key in ('DBUS_SESSION_BUS_ADDRESS', 'WAYLAND_DISPLAY', 'QT_SCREEN_SCALE_FACTORS'):
        env.pop(key, None)

    with ExitStack() as stack:
        log = stack.enter_context(open('qgc.log', 'w'))
        display = stack.enter_context(running(['Xvfb', '-displayfd', '1', '-nolisten', 'tcp',
                                               '-screen', '0', '1400x800x24', '-dpi', '96'],
                                              env=env, stdout=sp.PIPE, stderr=log))
        if not select.select([display.stdout], [], [], 10)[0]:
            raise TimeoutError('Xvfb did not start')
        env['DISPLAY'] = ':' + str(int(display.stdout.readline()))
        qgc = stack.enter_context(running(['QGroundControl'], env=env, stdout=log, stderr=log))
        command = [sys.executable, HERE / 'barometer.py', 'qgc', OUTPUT[0]]
        with running(command, bufsize=0, stdout=sp.PIPE, stderr=sp.PIPE) as listener:
            if len(sys.argv) >= 2 and messages is None:
                check_pi(sys.argv[1], listener, env, screenshot)
                return
            sender = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
            if messages is not None:
                check_k64(messages, sender, listener, env, screenshot)
                return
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
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group()
    source.add_argument('sender', nargs='?', type=Path, metavar='pi-sender')
    source.add_argument('--k64', action='store_true', help='replay the Renode K64F UART capture')
    parser.add_argument('--inspector', type=Path, metavar='SCREENSHOT.png',
                        help='verify sender fields on screen with xdotool, ImageMagick and Tesseract')
    args = parser.parse_args()
    if args.inspector and not (args.sender or args.k64):
        parser.error('--inspector requires pi-sender or --k64')
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        sender = [args.sender.resolve(strict=True)] if args.sender else []
        if args.k64:
            sender.append('--k64')
        if args.inspector:
            sender.append(args.inspector.resolve())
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
