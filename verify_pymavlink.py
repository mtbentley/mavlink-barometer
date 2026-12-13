"""Print observed pymavlink behavior on standard messages, not expected failures.

Run with MAVLINK20=1 MAVLINK_DIALECT=common. UDP probes use loopback only.
Uses the imported pymavlink package and the matching directory of CLI scripts.
"""
import argparse
from collections import Counter
from contextlib import closing
import csv
import io
import json
import os
from pathlib import Path
import runpy
import signal
import socket
import struct
import subprocess as sp
import sys
import tempfile
import xml.etree.ElementTree as ET

from pymavlink import mavextra, mavutil
from pymavlink.dialects.v10 import common as v1
from pymavlink.generator import mavgen


link = mavutil.mavlink.MAVLink(None, srcSystem=42, srcComponent=1)


def log(path, messages, interval_us=1000000):
    with path.open('wb') as f:
        for i, msg in enumerate(messages):
            link.seq = i % 256
            f.write(struct.pack('>Q', 1700000000000000 + i * interval_us))
            f.write(msg.pack(link))


def decoded(msg):
    return link.decode(bytearray(msg.pack(link)))


def attitude(i):
    return link.attitude_encode(i * 1000, 0, 0, 0, 1, 0, 0)


def pressure(i):
    return link.scaled_pressure_encode(i * 1000, 1013.25, 0, 2000)


def gps(i, lat=515000000, lon=-1200000, fix=3, speed=0, course=0):
    return link.gps_raw_int_encode(i * 1000000, fix, lat, lon, 50000, 100, 100, speed, course, 12)


def eof_timeout(reader):
    # Arm only once the file has been fully consumed, not during import or indexing.
    def expired(signum, frame):
        raise TimeoutError('watchdog expired')

    previous = signal.signal(signal.SIGALRM, expired)
    try:
        signal.setitimer(signal.ITIMER_REAL, 0.5)
        result = reader.recv_match(blocking=True, timeout=0.05)
        print('50 ms EOF timeout returned:', result)
    except TimeoutError as error:
        print('50 ms EOF timeout:', error)
    finally:
        signal.setitimer(signal.ITIMER_REAL, 0)
        signal.signal(signal.SIGALRM, previous)


def readers(root):
    for n in (10, 260):
        path = root / 'clean.tlog'
        log(path, (pressure(i) if i % 2 else attitude(i) for i in range(n)))
        for reader in (mavutil.mavlogfile, mavutil.mavlink_connection):
            with closing(reader(str(path))) as r:
                initial = r.mav_count
                seqs = [m.get_seq() for m in iter(r.recv_match, None)]
                if seqs != [i % 256 for i in range(n)]:
                    raise AssertionError('fixture did not read back in order')
                print(type(r).__name__, n, 'initial/count/lost/loss%:', initial, r.mav_count,
                      r.mav_loss, round(r.packet_loss(), 3))
                if n == 10:
                    eof_timeout(r)
            if n == 10:
                for first, second in [('ATTITUDE', 'SCALED_PRESSURE'), (None, 'ATTITUDE')]:
                    with closing(reader(str(path))) as r:
                        print(first, second, [r.recv_match(type=t).get_seq() for t in (first, second)])
                with closing(reader(str(path))) as r:
                    hit = r.recv_match(condition='SCALED_PRESSURE.press_abs > 1000')
                    print('first pressure condition match:', hit.get_type(), hit.get_seq())


def caches(root):
    path = root / 'cache.tlog'
    heartbeat = link.heartbeat_encode(2, 3, 1, 0, 4)
    param = link.param_value_encode(b'TEST_PARAM', 12.5, 9, 1, 0)
    log(path, [heartbeat, param])
    for selection in ('default', 'component only', 'explicit pair'):
        with closing(mavutil.mavlogfile(str(path))) as reader:
            beat = reader.recv_match()
            if selection == 'explicit pair':
                reader.target_system = beat.get_srcSystem()
            if selection != 'default':
                reader.target_component = beat.get_srcComponent()
            value = reader.recv_match()
            print(selection, 'target:', reader.target_system, reader.target_component,
                  'parameter on wire/cached:', value.param_value, reader.param('TEST_PARAM'),
                  'base mode on wire/cached:', beat.base_mode, reader.base_mode)

    sensors = [link.distance_sensor_encode(1000, 10, 500, 100, 0, i, 0, 255) for i in (7, 200, 9)]
    arrays = [link.debug_float_array_encode(10000, b'temp', i, [1] * 58) for i in (7, 513, 514)]
    log(path, [heartbeat, *sensors, *arrays])
    for factory in (mavutil.mavlogfile, mavutil.mavlink_connection):
        with closing(factory(str(path))) as reader:
            for stage in ('open', 'EOF'):
                if stage == 'EOF':
                    for _ in iter(reader.recv_match, None):
                        pass
                for name, field in [('DISTANCE_SENSOR', 'id'), ('DEBUG_FLOAT_ARRAY', 'array_id')]:
                    entries = {k: getattr(v, field) for k, v in reader.messages.items()
                               if k.startswith(name + '[')}
                    print(type(reader).__name__, stage, 'cached key -> actual ID:', entries)


def pressure_filters(root, run):
    path = root / 'filters.tlog'
    condition = 'SCALED_PRESSURE.press_abs > 1000'
    beat = link.heartbeat_encode(2, 3, 1, 0, 4)

    def sample(i, hpa):
        return link.scaled_pressure_encode(i * 1000, hpa, 0, 2000)

    def dump(types, *options):
        result = run('mavlogdump', path, '--format', 'json', '--types', types, *options)
        return [json.loads(line)['data'] for line in result.stdout.splitlines()]

    log(path, [beat, sample(1, 990), attitude(2), sample(3, 1010), attitude(4),
               sample(5, 990), attitude(6)])
    for factory in (mavutil.mavlogfile, mavutil.mavlink_connection):
        with closing(factory(str(path))) as reader:
            matches = iter(lambda: reader.recv_match(type='ATTITUDE', condition=condition), None)
            print(type(reader).__name__, 'matching attitude times:', [m.time_boot_ms for m in matches])
    for types in ('ATTITUDE', 'ATTITUDE,SCALED_PRESSURE'):
        rows = dump(types, '--condition', condition)
        print(types, 'CLI matching attitude times:', [r['time_boot_ms'] for r in rows if 'roll' in r])

    # Keep each sender's sequence contiguous. Only the order of the heartbeats changes.
    a, b = (mavutil.mavlink.MAVLink(None, srcSystem=s, srcComponent=1) for s in (42, 43))
    for first, second in ((a, b), (b, a)):
        packets = [(first, beat), (second, beat), (a, sample(2, 990)), (b, sample(3, 1010)),
                   (a, sample(4, 1010)), (b, sample(5, 990))]
        with path.open('wb') as f:
            for i, (sender, msg) in enumerate(packets):
                sender.seq = i // 2
                f.write(struct.pack('>Q', 1700000000000000 + i * 1000000))
                f.write(msg.pack(sender))
        with closing(mavutil.mavlink_connection(str(path))) as reader:
            matches = iter(lambda: reader.recv_match(type='SCALED_PRESSURE', condition=condition), None)
            print('first heartbeat:', first.srcSystem, 'system 43 API hPa:',
                  [m.press_abs for m in matches if m.get_srcSystem() == 43])
        for opts in ([], ['--condition', condition]):
            rows = dump('SCALED_PRESSURE', '--source-system', '43', *opts)
            print('system 43 CLI hPa:', opts, [r['press_abs'] for r in rows])


def copy_links(root, run):
    source = root / 'link0.tlog'
    copied = root / 'copy.tlog'
    samples = (link.scaled_pressure_encode(i * 10, 1013.25, 0, 2000) for i in range(100))
    log(source, samples, interval_us=10000)
    run('mavlogdump', source, '--quiet', '--output', copied)
    # The timestamps include the link number in their two least significant bits.
    # Compare the integers directly, without converting to seconds in the probe.
    def records(path):
        data = path.read_bytes()
        pos = 0
        while pos < len(data):
            stamp, = struct.unpack_from('>Q', data, pos)
            pos += 8
            end = pos + 12 + data[pos + 1]  # unsigned v2 fixture, ordinary header
            yield stamp, data[pos:end]
            pos = end

    deltas = Counter()
    for (before, a), (after, b) in zip(records(source), records(copied), strict=True):
        if a != b:
            raise AssertionError('copied frame bytes differ')
        deltas[after - before] += 1
    print('copy timestamp deltas (us):', dict(deltas))
    for path in (source, copied):
        ids = Counter(t & 3 for t, _ in records(path))
        filtered = run('mavlogdump', path, '--link', '0').stdout.count('SCALED_PRESSURE')
        print(path.name, 'link counts:', dict(ids), 'CLI --link 0:', filtered)


def helpers():
    att = decoded(attitude(0))
    scaled = link.scaled_imu_encode(1000, 0, 0, -1000, 1000, 0, 0, 0, 0, 0)
    high = link.highres_imu_encode(1000000, 0, 0, -9.80665, 1, 0, 0, 0, 0, 0, 1013.25, 0, 20, 20, 8191)
    for msg in (decoded(scaled), decoded(high)):
        print(msg.get_type(), 'accel Z, gyro X:', mavextra.earth_accel(msg, att).z,
              mavextra.earth_gyro(msg, att).x)
    for points in ([gps(0, lat=x) for x in (515000000, 515010000)],
                   [link.global_position_int_encode(0, x, -1200000, 50000, 0, 0, 0, 0, 0)
                    for x in (515000000, 515010000)]):
        print(points[0].get_type(), 'distance (m):', mavextra.distance_two(*map(decoded, points)))
    try:
        print('airspeed ratio:', mavextra.airspeed_ratio(decoded(link.vfr_hud_encode(15, 12, 45, 10, 3, 0))))
    except NameError as error:
        print('airspeed_ratio:', error)


def fixture(cls, distinct=False):
    values = []
    for name, kind in zip(cls.fieldnames, cls.fieldtypes, strict=True):
        count = cls.array_lengths[cls.ordered_fieldnames.index(name)]
        value = len(values) + 1 if distinct else 1
        if kind == 'char':
            values.append(b'a')
        elif count:
            values.append(list(range(value, value + count)) if distinct else [1] * count)
        else:
            values.append(value)
    return cls(*values)


def wire_versions(root, c_receiver):
    native = v1.MAVLink(None, srcSystem=42, srcComponent=1)
    link.seq = 0
    longer = []
    for number, cls in v1.mavlink_map.items():
        reference = fixture(cls).pack(native)
        forced = fixture(mavutil.mavlink.mavlink_map[number]).pack(link, force_mavlink1=True)
        if reference == forced:
            continue
        if not (forced[0] == 0xfe and forced[1] > reference[1] and
                reference[2:-2] == forced[2:len(reference) - 2]):
            raise AssertionError(f'unexpected wire difference for {cls.msgname}')
        longer.append(cls.msgname)
    print('longer forced v1 payloads:', len(longer), '/', len(v1.mavlink_map), longer)

    parsers = []
    if c_receiver:
        from verify_common import fetch
        headers = fetch(root, 'c_library_v1', 'c00c1bf604246fd73cb580c990a9013d1ec51860')
        for mode, flags in [('default', []), ('strict', ['-DMAVLINK_CHECK_MESSAGE_LENGTH'])]:
            program = root / mode
            sp.run([os.environ.get('CC', 'cc'), '-std=c99', '-isystem', headers, *flags,
                    Path(__file__).with_name('verify_rollover.c'), '-o', program], check=True)
            parsers.append(program)

    for msg, reference in [(pressure(1), native.scaled_pressure_encode(1000, 1013.25, 0, 2000)),
                           (attitude(1), native.attitude_encode(1000, 0, 0, 0, 1, 0, 0))]:
        frame = msg.pack(link)
        payload = link.decode(bytearray(frame)).get_payload()
        print(msg.get_type(), 'v2 declared/returned payload bytes:', frame[1], len(payload))
        for kind, packet in [('native', reference.pack(native)), ('forced', msg.pack(link, force_mavlink1=True))]:
            accepted = [p.name for p in parsers if sp.check_output([p], input=packet, timeout=3)]
            print(msg.get_type(), kind, 'v1 payload:', packet[1], 'accepted by:', accepted if parsers else 'not tested')


def battery(**extensions):
    return link.battery_status_encode(0, 0, 0, 2000, [4000] * 10, 100, 25, 100, 80, **extensions)


def round_trips():
    for dialect in (v1, mavutil.mavlink):
        codec = dialect.MAVLink(None, srcSystem=42, srcComponent=1)
        mismatches = []
        for cls in dialect.mavlink_map.values():
            msg = fixture(cls, distinct=True)
            frame = msg.pack(codec)
            received = codec.decode(bytearray(frame))
            if received.to_dict() != msg.to_dict() or received.pack(codec) != frame:
                mismatches.append(cls.msgname)
        print('wire round trips:', dialect.WIRE_PROTOCOL_VERSION, len(dialect.mavlink_map),
              'mismatches:', mismatches)

    for text in ('20 C', '20 °C'):
        frame = link.statustext_encode(6, text.encode()).pack(link)
        received = link.decode(bytearray(frame))
        exported = json.loads(received.to_json())['text']
        rebuilt = link.statustext_encode(6, exported.encode()).pack(link)
        print('UTF-8 input/decoded/JSON:', text, received.text, exported,
              'identical direct/JSON repack:', received.pack(link) == frame, rebuilt == frame)

    status = decoded(link.statustext_encode(6, b'original'))
    status.text = 'updated'
    status.severity = 4
    replacement = link.statustext_encode(status.severity, status.text.encode('ascii'))
    for msg in (status, replacement):
        print('STATUSTEXT local/received:', msg.to_dict(), decoded(msg).to_dict())

    for msg in (battery(), battery(voltages_ext=[0] * 4)):
        received = decoded(msg)
        print('battery extensions:', msg.voltages_ext, received.voltages_ext,
              'equal message/dict/frame:', msg == received, msg.to_dict() == received.to_dict(),
              msg.pack(link) == received.pack(link))


def tools(root, scripts):
    def run(name, path, *args, check=True):
        return sp.run([sys.executable, scripts / (name + '.py'), *args, path], capture_output=True,
                      text=True, check=check, timeout=15)

    pressure_filters(root, run)
    copy_links(root, run)
    path = root / 'sample.tlog'
    for wind_z in (0.0, float('nan')):
        wind = link.wind_cov_encode(1234, 1, 2, wind_z, 0.1, 0.1, 100, 1, 1)
        log(path, [wind])
        dump = run('mavlogdump', path, '--format', 'json')
        for origin, text in [('to_json', wind.to_json()), ('mavlogdump', dump.stdout)]:
            # Python accepts nonstandard NaN by default. Record every such token.
            constants = []
            json.loads(text, parse_constant=constants.append)
            print(origin, 'wind_z', wind_z, 'non-JSON constants:', constants)
    log(path, [battery()])
    for sep in (',', ';'):
        dump = run('mavlogdump', path, '--types', 'BATTERY_STATUS', '--format', 'csv', '--csv_sep', sep)
        header, row = csv.reader(io.StringIO(dump.stdout), delimiter=sep)
        print('battery CSV', sep, 'header/data columns:', len(header), len(row),
              'battery_remaining at header index:', row[header.index('BATTERY_STATUS.battery_remaining')])
    for text in [b'pressure OK', b'pressure, OK']:
        log(path, [link.statustext_encode(6, text)])
        result = run('mavlogdump', path, '--types', 'STATUSTEXT', '--format', 'csv')
        header, row = list(csv.reader(io.StringIO(result.stdout)))[-2:]
        print('CSV', text, 'header/data columns:', len(header), len(row), row)
    log(path, [pressure(0)])
    for opts in ([], ['--reduce-rate', '10']):
        dump = run('mavlogdump', path, *opts)
        print('single sample', opts, 'emitted:', dump.stdout.count('SCALED_PRESSURE'))

    # Exercise legal field shapes, not necessarily meaningful physical readings.
    failures = 0
    for cls in mavutil.mavlink.mavlink_map.values():
        msg = decoded(fixture(cls))
        try:
            mavutil.dump_message_verbose(io.StringIO(), msg)
        except TypeError:
            log(path, [msg])
            run('mavlogdump', path)
            verbose = run('mavlogdump', path, '--verbose', check=False)
            print(msg.get_type(), 'verbose exit:', verbose.returncode, verbose.stderr.splitlines()[-1:])
            failures += 1
    print('formatter errors / types:', failures, len(mavutil.mavlink.mavlink_map))

    log(path, [gps(0, speed=1234, course=9000), gps(1, fix=2, speed=65535, course=65535),
               gps(2, lon=0), gps(3, lat=0, lon=300000000), gps(4),
               link.global_position_int_encode(5000, 515400000, -1200000, 50000, 0, 0, 500, 0, 0)])
    run('mavtogpx', path)
    for pt in ET.parse(str(path) + '.gpx').findall('.//{*}trkpt'):
        print('GPX:', pt.attrib, {v.tag.split('}')[-1]: v.text for v in pt})
    for speed in (0, 65535):
        log(path, [gps(0), gps(1, speed=speed), gps(2)])
        print('stationary, middle speed', speed, run('mavflighttime', path).stdout.splitlines()[-2:])


def transport(root):
    frames = []
    for i in range(3):
        link.seq = i
        frames.append(pressure(i).pack(link))
    source = root / 'input.tlog'
    log(source, map(pressure, range(3)))
    raw, timestamped = root / 'raw.bin', root / 'record.tlog'
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as tx:
        tx.bind(('127.0.0.1', 0))
        for udp in (False, True):
            reader = (mavutil.mavlink_connection('udpin:127.0.0.1:0') if udp
                      else mavutil.mavlogfile(str(source)))
            with closing(reader) as r:
                r.setup_logfile(str(timestamped))
                r.setup_logfile_raw(str(raw))
                with r.logfile, r.logfile_raw:
                    if udp:
                        for frame in frames:
                            tx.sendto(frame, r.port.getsockname())
                    seqs = [r.recv_match(blocking=True, timeout=1).get_seq() for _ in frames]
                print(type(r).__name__, seqs, 'raw/timestamped bytes:', raw.stat().st_size,
                      timestamped.stat().st_size)
        tx.settimeout(1)
        for port in (tx.getsockname()[1], 0):
            dest = ('127.0.0.1', port)
            with closing(mavutil.mavlink_connection(f'udpout:127.0.0.1:{port}')) as out:
                out.mav.send(pressure(1))
                print('port', port, 'sent counters:', out.mav.total_packets_sent, out.mav.total_bytes_sent)
                if port:
                    print('received bytes:', len(tx.recv(512)))
                else:
                    try:
                        out.port.sendto(frames[1], dest)
                    except OSError as error:
                        print('same socket direct send:', error)


def enum_descriptions(root):
    xml, py = root / 'state.xml', root / 'state.py'
    for description in ('Sensor says "OK".', 'Sensor says "OK"'):
        xml.write_text(f'''<mavlink><enums><enum name="SENSOR_STATE">
<entry value="0" name="SENSOR_STATE_OK"><description>{description}</description></entry>
</enum></enums><messages><message id="42000" name="SAMPLE">
<description>Example sensor reading.</description>
<field type="uint8_t" name="state" enum="SENSOR_STATE">State</field>
</message></messages></mavlink>''')
        opts = mavgen.Opts(str(py), wire_protocol='2.0', language='Python3', validate=True)
        if not mavgen.mavgen(opts, [str(xml)]):
            raise RuntimeError('generation failed')
        try:
            module = runpy.run_path(str(py))
        except SyntaxError as error:
            print('enum import error:', description, error)
        else:
            print('enum imported:', module['enums']['SENSOR_STATE'][0].description)


def arrays(root):
    xml, py = root / 'sensor.xml', root / 'sensor.py'
    for kind, value in [('uint16_t', 123), ('uint16_t[1]', [123]), ('uint16_t[2]', [123, 456]),
                        ('float[1]', [1.25]), ('char', b'C'), ('char', b'\0'),
                        ('char[1]', b'\0')]:
        xml.write_text(f'''<mavlink><messages><message id="42000" name="SAMPLE">
<description>Example sensor reading.</description>
<field type="{kind}" name="samples">Readings</field>
</message></messages></mavlink>''')
        opts = mavgen.Opts(str(py), wire_protocol='2.0', language='Python3', validate=True)
        if not mavgen.mavgen(opts, [str(xml)]):
            raise RuntimeError('generation failed')
        module = runpy.run_path(str(py))
        m = module['MAVLink'](None, srcSystem=42, srcComponent=191)
        frame = module['MAVLink_sample_message'](value).pack(m)
        msg = m.decode(bytearray(frame))
        try:
            print(kind, value, msg.samples, 'repacked:', msg.pack(m) == frame)
        except (TypeError, struct.error) as error:
            print(kind, value, msg.samples, 'repack error:', error)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--tools', type=Path, default=Path(sys.executable).parent)
    parser.add_argument('--c-receiver', action='store_true', help='fetch and compile the official v1 C parser')
    args = parser.parse_args()
    print(mavutil.__file__)
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        wire_versions(root, args.c_receiver)
        readers(root)
        caches(root)
        helpers()
        round_trips()
        enum_descriptions(root)
        tools(root, args.tools)
        transport(root)
        arrays(root)
