"""Run the bare-metal ELF on Renode's K6xF model and decode its UART bytes."""
import os
from pathlib import Path
import re
import subprocess
import tempfile

from pymavlink.dialects.v20 import common


HERE = Path(__file__).resolve().parent


def _source_id(name, default):
    value = os.environ.get(name, default)
    if not re.fullmatch(r'[1-9][0-9]{0,2}', value) or int(value) > 255:
        raise ValueError(f'{name} must be a decimal integer from 1 to 255 without leading zeros')
    return int(value)


SYSTEM_ID = _source_id('SYSTEM_ID', '42')
COMPONENT_ID = _source_id('COMPONENT_ID', '191')


def capture_uart():
    """Return the validated UART frames without re-encoding them."""
    elf = (HERE / 'build/k64/sender.elf').resolve(strict=True)
    with tempfile.TemporaryDirectory() as directory:
        root = Path(directory)
        capture = root / 'frames.bin'
        # The stock model assumes a PLL already configured for 120 MHz.
        platform = root / 'reset.repl'
        platform.write_text('using "platforms/cpus/nxp-k6xf.repl"\n'
                            'nvic:\n    systickFrequency: 20971520\n')
        script = root / 'run.resc'
        script.write_text(f'''mach create
machine LoadPlatformDescription @{platform}
sysbus LoadELF @{elf}
sysbus.uart0 CreateFileBackend @{capture} true
emulation RunFor "0.010"
sysbus.uart0 WriteLine "101325 -432"
emulation RunFor "0.020"
sysbus.uart0 WriteLine "99999 32768"
emulation RunFor "0.010"
sysbus.uart0 WriteLine "111111111111111111111111111111111111 1"
emulation RunFor "0.010"
sysbus.uart0 WriteLine "98765 2150"
emulation RunFor "0.020"
quit
''')
        result = subprocess.run(['renode', '--disable-xwt', '--plain', '--console', '-e',
                                 f'include @{script}'], stdin=subprocess.DEVNULL,
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=30)
        if result.returncode or not capture.exists() or not capture.stat().st_size:
            raise RuntimeError(result.stdout.decode(errors='replace')[-3000:])
        data = capture.read_bytes()
    parser = common.MAVLink(None)
    messages = parser.parse_buffer(data) or []
    if len(messages) != 4 or sum(len(m.get_msgbuf()) for m in messages) != len(data):
        raise AssertionError(f'unexpected UART stream: {data.hex()}')
    for i, msg in enumerate(messages):
        if (msg.get_srcSystem(), msg.get_srcComponent(), msg.get_seq()) != (SYSTEM_ID, COMPONENT_ID, i):
            raise AssertionError(msg.get_header())
        if i % 2 == 0:
            if msg.get_type() != 'HEARTBEAT' or (msg.type, msg.autopilot, msg.system_status) != (18, 8, 4):
                raise AssertionError(msg)
        else:
            pressure, temp = [(1013.25, -432), (987.65, 2150)][i // 2]
            if (msg.get_type() != 'SCALED_PRESSURE' or abs(msg.press_abs - pressure) > 0.001
                    or msg.press_diff != 0 or msg.temperature != temp):
                raise AssertionError(msg)
            print(msg)
    elapsed = messages[3].time_boot_ms - messages[1].time_boot_ms
    if not 38 <= elapsed <= 42:
        raise AssertionError(f'expected 40 ms between samples, got {elapsed}')
    print('K64F UART: four valid frames, invalid and overlong records discarded, SysTick passed.')
    return messages


if __name__ == '__main__':
    capture_uart()
