import contextlib
import io
import socket
import struct
import subprocess
import sys
import unittest

import barometer
from barometer import Sample


class TelemetryTests(unittest.TestCase):
    def setUp(self):
        self.receiver = self.enterContext(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
        self.receiver.bind(('127.0.0.1', 0))
        self.receiver.settimeout(1)

    def publish(self, samples, *options):
        port = self.receiver.getsockname()[1]
        return subprocess.run([sys.executable, barometer.__file__, 'publish', '127.0.0.1',
                               '--port', str(port), *options], input=samples, text=True,
                              capture_output=True, check=True, timeout=5).stderr

    def test_source_ids(self):
        for system, component in [(255, 1), (1, 255)]:
            self.publish('1000 1013.25 0 21.5\n', '--system-id', str(system),
                         '--component-id', str(component))
            [reading] = barometer.samples(self.receiver.recv(512))
            self.assertEqual((reading.system, reading.component), (system, component))
        for option in ('--system-id', '--component-id'):
            for value in ('0', '256', '-1', 'bad'):
                with self.subTest(option=option, value=value):
                    with self.assertRaises(subprocess.CalledProcessError) as exc:
                        self.publish('1000 1013.25 0 21.5\n', option, value)
                    self.assertEqual(exc.exception.returncode, 2)

    def test_bad_samples_do_not_interrupt_stream(self):
        errors = self.publish('\n \t\n1 1000 0 -327.68\n2 1000 0 328\n3 1000 0 -327.69\n'
                              'bad row\n4 1000 0 nan\n5 inf 0 0\n-1 1000 0 0\n6 1000 0 327.67\n')
        self.assertEqual([line.split(':')[0] for line in errors.splitlines()],
                         [f'Skipping line {i}' for i in range(4, 10)])
        for timestamp, temperature in [(1, -32768), (6, 32767)]:
            self.assertEqual(list(barometer.samples(self.receiver.recv(512))),
                             [Sample(1, 191, 'SCALED_PRESSURE', timestamp * 1000, 1000, 0, temperature)])

    def test_reference_frames(self):
        # Independent common-dialect vectors, including zero truncation and extension.
        frame = bytes.fromhex('fd0e00000001bf1d0000e803000000507d4400000000660802cf')
        zero = bytes.fromhex('fd0100000001bf1d000000bc4c')
        extended = bytes.fromhex('fd0f00000001bf1d00000100000000000040000040400400051ac1')
        self.assertEqual(barometer.encode(0, 1, 1000, 1013.25, 0, 2150), frame)
        self.assertEqual(barometer.encode(0, 1, 0, 0, 0, 0), zero)
        corrupt = frame[:-1] + b'\0'
        self.assertEqual(list(barometer.samples(corrupt + zero + extended)),
                         [Sample(1, 191, 'SCALED_PRESSURE', 0, 0, 0, 0),
                          Sample(1, 191, 'SCALED_PRESSURE', 1000, 2, 3, 4)])

    def test_qgc_mixed_forwarding(self):
        # Independent common-dialect frames: heartbeat, v1 pressure2, v2 pressure3, IMU.
        heartbeat = bytes.fromhex('fd090000002a010000000000000002030004039f13')
        pressure2 = bytes.fromhex('fe0e022a0189d304000000a07944000000003efef62b')
        pressure3 = bytes.fromhex('fd0e0000002a018f0000c800000000007a440000803f70fe8b35')
        imu = bytes.fromhex('fd3e0000002a01690000e093040000000000' + '00' * 36 +
                            '00407a4400000040000000000000b84100168d6a')
        corrupt = pressure3[:-1] + b'\0'
        packet = heartbeat + pressure2 + corrupt + pressure3 + imu
        diagnostics = io.StringIO()
        with contextlib.redirect_stderr(diagnostics):
            self.assertEqual(list(barometer.samples(packet, qgc=True)), [
                Sample(42, 1, 'SCALED_PRESSURE2', 1235000, 998.5, 0, -450),
                Sample(42, 1, 'SCALED_PRESSURE3', 200000, 1000, 1, -400),
                Sample(42, 1, 'HIGHRES_IMU', 300000, 1001, 2, 2300, 0, 0x1600)])
        self.assertEqual(diagnostics.getvalue(), '42:1 HEARTBEAT\n')

    def test_v1_requires_exact_base_length_even_with_valid_crc(self):
        for msg, size, extra in [(0, 9, 50), (29, 14, 115), (137, 14, 195),
                                 (143, 14, 131), (105, 62, 93)]:
            def packet(n):
                data = bytearray(n)
                if msg == 105 and n >= 62:
                    data[61] = 2  # Absolute pressure updated
                body = bytes([n, 0, 42, 1, msg]) + data
                return b'\xfe' + body + barometer.checksum(body, extra)

            with self.subTest(msg=msg), contextlib.redirect_stderr(io.StringIO()) as log:
                bad = packet(1) + packet(size - 1) + packet(size + 1) + packet(size + 2)
                if msg == 137:
                    bad += bytes.fromhex('fe10002a01896400000000407d440000000034080000ba7a')
                self.assertEqual(list(barometer.samples(bad, qgc=True)), [])
                self.assertEqual(log.getvalue(), '')
                valid = list(barometer.samples(packet(size), qgc=True))
                if msg == 0:
                    self.assertEqual(log.getvalue(), '42:1 HEARTBEAT\n')
                else:
                    self.assertEqual(len(valid), 1)
                    if msg == 105:
                        self.assertEqual(valid[0].imu_id, 0)

    def test_imu_instance_clock_and_freshness(self):
        def frame(us, updated, imu_id):
            data = struct.pack('<Q36xff4xfHB', us, 999, 2, 23, updated, imu_id).rstrip(b'\0')
            body = bytes([len(data), 0, 0, 0, 42, 1, 105, 0, 0]) + data
            return b'\xfd' + body + barometer.checksum(body, 93)

        stamp = 1700000000123456
        packet = (frame(stamp, 0x0200, 7) + frame(987654, 0x0600, 0) +
                  frame(987655, 0x1200, 1) + frame(987656, 0x1400, 2))
        readings = list(barometer.samples(packet, qgc=True))
        self.assertEqual([barometer.format_sample(s, qgc=True) for s in readings], [
            '42:1 HIGHRES_IMU id=7 unix=1700000000123456 us updated=0x0200  '
            'abs=999.00 hPa  diff=unchanged  temp=unchanged',
            '42:1 HIGHRES_IMU id=0 boot=987654 us updated=0x0600  '
            'abs=999.00 hPa  diff=2.00 hPa  temp=unchanged',
            '42:1 HIGHRES_IMU id=1 boot=987655 us updated=0x1200  '
            'abs=999.00 hPa  diff=unchanged  temp=23.00 C'])

    def test_truncated_datagram_does_not_swallow_next_frame(self):
        self.publish('1000 1013.25 0 21.5\n1100 999.5 -0.25 -4.32\n')
        first, second = self.receiver.recv(512), self.receiver.recv(512)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
            sender.connect(self.receiver.getsockname())
            sender.send(first[:10])
            sender.send(second + first)
        output = io.StringIO()
        self.receiver.settimeout(0.05)
        with contextlib.redirect_stdout(output), self.assertRaises(TimeoutError):
            barometer.listen(self.receiver)
        self.assertEqual(output.getvalue().splitlines(), [
            '1:191 1100 ms  abs=999.50 hPa  diff=-0.25 hPa  temp=-4.32 C',
            '1:191 1000 ms  abs=1013.25 hPa  diff=0.00 hPa  temp=21.50 C'])
