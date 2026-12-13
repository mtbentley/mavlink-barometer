"""Compare the no-libc sender's stdin mode with official C encoders on loopback."""
import math
import os
from pathlib import Path
import socket
import subprocess as sp
import sys
import tempfile

from generate import Dialect
from verify_common import C_REV, XML_REV, fetch
from verify_qgc import running


HERE = Path(__file__).resolve().parent
CUSTOM = '''<mavlink><include>common.xml</include><messages>
<message id="66051" name="ENV_SAMPLE">
  <field type="uint64_t" name="stamp"/>
  <field type="int64_t" name="delta"/>
  <field type="double[2]" name="values"/>
  <extensions/>
  <field type="char[10]" name="label"/>
</message></messages></mavlink>'''


def fixtures(xml, root, reference):
    # Use XML declaration order, not the generator's layout or CRC routines.
    lines = []
    with (root / 'reference.c').open('w') as out:
        print('''#include <stdio.h>
#include <common/mavlink.h>
int main(void) {
    mavlink_message_t msg;
    uint8_t bytes[MAVLINK_MAX_PACKET_LEN];''', file=out)
        for msg in Dialect(xml).messages:
            name = msg.attrib['name']
            tag = name.lower()
            tokens = [name]
            print(f'    {{ mavlink_{tag}_t value = {{0}};', file=out)
            for i, field in enumerate(msg.findall('field'), 1):
                key = field.attrib['name']
                kind, bracket, count = field.attrib['type'].partition('[')
                length = int(count[:-1]) if bracket else 1
                if kind == 'uint8_t_mavlink_version':
                    continue
                if kind == 'char':
                    text = 'lab A'[:length]
                    tokens.append(f'{key}="{text}"')
                    print(f'        memcpy(value.{key}, "{text}", {len(text)});', file=out)
                    continue
                values = []
                for j in range(length):
                    number = (i + j) % 100 + 1
                    if kind.startswith('int'):
                        number = -number
                    elif kind in ('float', 'double'):
                        number += 0.25
                    values.append(str(number))
                    suffix = f'[{j}]' if bracket else ''
                    print(f'        value.{key}{suffix} = {number};', file=out)
                tokens.append(f'{key}={",".join(values)}')
            lines.append(' '.join(tokens))
            print(f'''        mavlink_msg_{tag}_encode(42, 191, &msg, &value);
        unsigned n = mavlink_msg_to_send_buffer(bytes, &msg);
        for (unsigned i=0; i<n; ++i) printf("%02x", bytes[i]);
        puts("");
    }}''', file=out)
        print('}', file=out)
    sp.run([os.environ.get('CC', 'cc'), '-std=c99', '-isystem', reference,
            'reference.c', '-o', 'reference'], cwd=root, check=True)
    expected = sp.check_output([root / 'reference'], text=True).splitlines()
    if len(lines) != 235 or len(expected) != len(lines):
        raise AssertionError('incomplete common dialect')
    (root / 'input').write_text('\n'.join(lines))
    (root / 'expected').write_text('\n'.join(expected))


RECORD = (b'ENV_SAMPLE label="lab A" values=1.5,-2.25 '
          b'delta=-9223372036854775808 stamp=18446744073709551615')


def receivers(root):
    # Build two independent parsers from XML, not from our generator's metadata.
    import importlib.util
    from pymavlink.generator import mavgen

    definition = CUSTOM.replace('<include>common.xml</include>', '')
    for name, xml in [('matching', definition),
                      ('incompatible', definition.replace('name="stamp"', 'name="epoch"'))]:
        source = root / f'{name}.xml'
        source.write_text(xml)
        path = root / f'{name}.py'
        opts = mavgen.Opts(str(path), wire_protocol='2.0', language='Python3', validate=False)
        if not mavgen.mavgen(opts, [str(source)]):
            raise RuntimeError('mavgen failed')
        spec = importlib.util.spec_from_file_location(name, path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        yield module


def check_custom(frame, parsers):
    matching, incompatible = parsers
    msg = matching.MAVLink(None).decode(bytearray(frame))
    if (msg.get_type(), msg.stamp, msg.delta, list(msg.values), msg.label) != (
            'ENV_SAMPLE', 2**64 - 1, -2**63, [1.5, -2.25], 'lab A'):
        raise AssertionError(msg)
    try:
        incompatible.MAVLink(None).decode(bytearray(frame))
    except incompatible.MAVError as err:
        if 'CRC' not in str(err):
            raise
    else:
        raise AssertionError('incompatible base field accepted')


def check_sentinels(sender, udp):
    from pymavlink.dialects.v20 import common

    decoder = common.MAVLink(None)

    def send(line):
        print(line, file=sender.stdin, flush=True)
        return decoder.decode(bytearray(udp.recv(512)))

    battery = send('BATTERY_STATUS id=3 current_battery=0')
    if (battery.id, battery.temperature, battery.current_battery, battery.battery_remaining,
            list(battery.voltages)) != (3, 32767, 0, -1, [65535] * 10):
        raise AssertionError(battery)
    command = send('COMMAND_LONG param1=0 param2=NaN')
    if command.param1 != 0 or not all(math.isnan(getattr(command, f'param{i}')) for i in range(2, 8)):
        raise AssertionError(command)
    integer = send('COMMAND_INT')
    if (integer.x, integer.y) != (2147483647, 2147483647) or not math.isnan(integer.z):
        raise AssertionError(integer)
    attitude = send('ATTITUDE_QUATERNION_COV')
    if not math.isnan(attitude.covariance[0]) or any(attitude.covariance[1:]):
        raise AssertionError(attitude)


def check_identity(root, udp):
    from pymavlink.dialects.v20 import common

    command = ['qemu-aarch64', root / 'pi-sender', '127.0.0.1']
    decoder = common.MAVLink(None)

    def receive(name, system, component, seq):
        msg = decoder.decode(bytearray(udp.recv(512)))
        if (msg.get_type(), msg.get_srcSystem(), msg.get_srcComponent(), msg.get_seq()) != (
                name, system, component, seq):
            raise AssertionError(msg.get_header())

    sp.run([*command, '255', '-', '1'], input=b'PING\n', check=True, timeout=2)
    receive('PING', 255, 1, 0)
    (root / 'in_pressure_input').write_text('101.325\n')
    (root / 'in_temp_input').write_text('21500\n')
    with running([*command, '1', root, '255']):
        receive('HEARTBEAT', 1, 255, 0)
        receive('SCALED_PRESSURE', 1, 255, 1)
    for invalid in ('', '0', '256', '-1', 'abc'):
        for ids in [(invalid, '191'), ('42', invalid)]:
            result = sp.run([*command, ids[0], '-', ids[1]], input=b'PING\n',
                            capture_output=True, timeout=2)
            if result.returncode != 1 or b'ID must be 1..255' not in result.stderr:
                raise AssertionError((ids, result))

def exercise(root):
    sp.run(['ip', 'link', 'set', 'lo', 'up'], check=True)
    command = ['qemu-aarch64', root / 'pi-sender', '127.0.0.1', '42', '-']
    lines = (root / 'input').read_text().splitlines()
    expected = (root / 'expected').read_text().splitlines()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
        udp.bind(('127.0.0.1', 14550))
        udp.settimeout(2)
        with running(command, stdin=sp.PIPE, text=True) as sender:
            for line, wire in zip(lines, expected, strict=True):
                print(line, file=sender.stdin, flush=True)
                actual = udp.recv(512).hex()
                if actual != wire:
                    raise AssertionError((line.split()[0], actual, wire))
            check_sentinels(sender, udp)
            print('ENV_SAMPLE values=nan,0', file=sender.stdin, flush=True)
            (root / 'nan.frame').write_bytes(udp.recv(512))
            # Push a final unterminated record past the sender's read buffer.
            sender.stdin.write(RECORD.decode().replace(' ', ' ' * 1200, 1))
            sender.stdin.close()
            if sender.wait(timeout=2) != 0:
                raise AssertionError('custom input failed')
            frame = udp.recv(512)
            (root / 'custom.frame').write_bytes(frame)
        check_identity(root, udp)
        for bad in ['UNKNOWN', 'PING bogus=1', 'PING seq=1 seq=2', 'PING seq=-1',
                    'PING seq=4294967296', 'ENV_SAMPLE stamp=18446744073709551616',
                    'PING seq=NaN', 'HEARTBEAT mavlink_version=7', 'ENV_SAMPLE values=inf,0',
                    'ENV_SAMPLE values=NaNx,0', 'ENV_SAMPLE values=1',
                    'ENV_SAMPLE label="0123456789x"', 'X' * 8192]:
            result = sp.run(command, input=bad, text=True, capture_output=True, timeout=2)
            if result.returncode != 1:
                raise AssertionError(f'invalid record not rejected: {bad[:80]}')
        udp.setblocking(False)
        try:
            raise AssertionError(f'invalid record transmitted: {udp.recv(512).hex()}')
        except BlockingIOError:
            pass
    print('All 235 ARM-encoded frames matched official C; source IDs, XML sentinels and invalid inputs passed.')


def main():
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        xml = fetch(root, 'mavlink', XML_REV) / 'message_definitions/v1.0/common.xml'
        reference = fetch(root, 'c_library_v2', C_REV)
        custom = xml.with_name('environment.xml')
        custom.write_text(CUSTOM)
        sp.run(['sh', 'build_pi.sh', custom], cwd=HERE, env=dict(os.environ, BUILD_DIR=tmp), check=True)
        fixtures(xml, root, reference)
        sp.run(['unshare', '--map-current-user', '--net', '--keep-caps', sys.executable, '-c',
                'from verify_stream import exercise, Path; import sys; exercise(Path(sys.argv[1]))',
                root], cwd=HERE, check=True)
        parsers = tuple(receivers(root))
        check_custom((root / 'custom.frame').read_bytes(), parsers)
        nan = parsers[0].MAVLink(None).decode(bytearray((root / 'nan.frame').read_bytes()))
        if not math.isnan(nan.values[0]) or nan.values[1] != 0:
            raise AssertionError(nan)
        print('Custom message decoded by matching pymavlink; incompatible definition rejected by CRC.')


if __name__ == '__main__':
    main()
