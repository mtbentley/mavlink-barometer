"""Cross-check captured Pi sender UDP payloads with tshark and c_library_v2."""
import math
import os
from pathlib import Path
import struct
import subprocess as sp
import tempfile

from barometer import EXTRAS, checksum, samples
from verify_common import C_REV, fetch


HEADER = ('magic', 'length', 'incompatibility_flag', 'compatibility_flag',
          'sequence', 'sysid', 'compid', 'msgid', 'crc')
HEARTBEAT = ('type', 'autopilot', 'base_mode', 'custom_mode', 'system_status', 'mavlink_version')
PRESSURE = ('time_boot_ms', 'press_abs', 'press_diff', 'temperature', 'temperature_press_diff')


def tshark(root, frames):
    import pymavlink
    from pymavlink.generator import mavgen

    xml = Path(pymavlink.__file__).parent / 'dialects/v20/common.xml'
    options = mavgen.Opts(str(root / 'mavlink.lua'), wire_protocol='2.0', language='WLua')
    if not mavgen.mavgen(options, [str(xml)]):
        raise RuntimeError('failed to generate the Wireshark MAVLink dissector')

    # Synthetic pcap: the official Lua script binds LINKTYPE_USER0 (147) to
    # MAVLink directly. Preserve datagram boundaries without inventing IP headers.
    capture = root / 'payloads.pcap'
    with capture.open('wb') as out:
        out.write(struct.pack('<IHHIIII', 0xa1b2c3d4, 2, 4, 0, 0, 65535, 147))
        for i, frame in enumerate(frames):
            out.write(struct.pack('<IIII', i, 0, len(frame), len(frame)))
            out.write(frame)
    command = ['tshark', '-X', 'lua_script:mavlink.lua', '-r', capture, '-T', 'fields']
    for prefix, fields in [('', HEADER), ('HEARTBEAT_', HEARTBEAT), ('SCALED_PRESSURE_', PRESSURE)]:
        for field in fields:
            command.extend(['-e', f'mavlink_proto.{prefix}{field}'])
    return sp.run(command, cwd=root, check=True, stdout=sp.PIPE, text=True).stdout.splitlines()


def official_c(root, frames):
    reference = fetch(root, 'c_library_v2', C_REV)
    source = Path(__file__).resolve().with_suffix('.c')
    decoder = root / 'decode'
    sp.run([os.environ.get('CC', 'cc'), '-std=c99', '-isystem', reference, source, '-o', decoder],
           check=True)
    # Flip just one bit of the first pressure CRC. Require an explicit parser
    # rejection, not merely a missing reading.
    bad = frames[1][:-1] + bytes([frames[1][-1] ^ 1])
    result = sp.run([decoder], input=b''.join([*frames, bad]), stdout=sp.PIPE, check=True)
    rows = result.stdout.decode().splitlines()
    if not rows or rows.pop() != 'BAD_CRC' or list(samples(bad)):
        raise AssertionError('corrupted pressure CRC was not rejected by C and Python')
    return rows


def decoded(row, pressure):
    fields = row.split()
    if not pressure:
        return tuple(int(n, 0) for n in fields)
    stamp, absolute, diff, temp, extra = fields[len(HEADER):]
    # Both tools print decimal floats; round-trip them through the wire precision.
    values = struct.unpack('<ff', struct.pack('<ff', float(absolute), float(diff)))
    return (*[int(n, 0) for n in fields[:len(HEADER)]], int(stamp), *values, int(temp), int(extra))


def verify(frames):
    if not frames or len(frames) % 2:
        raise ValueError('expected complete HEARTBEAT/SCALED_PRESSURE pairs')
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        wireshark = tshark(root, frames)
        library = official_c(root, frames)
    for i, (frame, lua, c) in enumerate(zip(frames, wireshark, library, strict=True)):
        msgid = 29 if i % 2 else 0
        # WLua exposes the wire CRC but does not calculate it. Compare its value
        # to Python's CRC and require the C parser to accept the entire stream.
        crc = int.from_bytes(checksum(frame[1:-2], EXTRAS[msgid]), 'little')
        header = (0xfd, len(frame) - 12, 0, 0, i & 255, 42, 191, msgid, crc)
        if msgid == 29:
            [sample] = samples(frame)
            if ((sample.system, sample.component, sample.differential) != (42, 191, 0) or
                    not math.isfinite(sample.absolute) or sample.absolute <= 0):
                raise AssertionError(f'invalid pressure reading at frame {i}')
            expected = (*header, sample.timestamp_us // 1000, sample.absolute,
                        sample.differential, sample.temperature_cdeg, 0)
        else:
            expected = (*header, 18, 8, 0, 0, 4, 3)
        for name, row in [('tshark', lua), ('c_library_v2', c)]:
            actual = decoded(row, msgid == 29)
            if actual != expected:
                raise AssertionError(f'{name} frame {i}: {actual} != {expected}')
    print(f'tshark, official C and Python agree on {len(frames)} frames; C and Python rejected bad CRC.')
