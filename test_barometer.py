import contextlib
import io
import socket
import subprocess
import sys
import unittest

import barometer


class TelemetryTests(unittest.TestCase):
    def setUp(self):
        self.receiver = self.enterContext(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
        self.receiver.bind(('127.0.0.1', 0))
        self.receiver.settimeout(1)

    def publish(self, samples):
        port = self.receiver.getsockname()[1]
        return subprocess.run([sys.executable, barometer.__file__, 'publish', '127.0.0.1',
                               '--port', str(port)], input=samples, text=True,
                              capture_output=True, check=True, timeout=5).stderr

    def test_bad_samples_do_not_interrupt_stream(self):
        errors = self.publish('\n \t\n1 1000 0 -327.68\n2 1000 0 328\n3 1000 0 -327.69\n'
                              'bad row\n4 1000 0 nan\n5 inf 0 0\n-1 1000 0 0\n6 1000 0 327.67\n')
        self.assertEqual([line.split(':')[0] for line in errors.splitlines()],
                         [f'Skipping line {i}' for i in range(4, 10)])
        for timestamp, temperature in [(1, -32768), (6, 32767)]:
            self.assertEqual(list(barometer.samples(self.receiver.recv(512))),
                             [(1, 191, timestamp, 1000, 0, temperature)])

    def test_reference_frames(self):
        # Independent common-dialect vectors, including zero truncation and extension.
        frame = bytes.fromhex('fd0e00000001bf1d0000e803000000507d4400000000660802cf')
        zero = bytes.fromhex('fd0100000001bf1d000000bc4c')
        extended = bytes.fromhex('fd0f00000001bf1d00000100000000000040000040400400051ac1')
        self.assertEqual(barometer.encode(0, 1, 1000, 1013.25, 0, 2150), frame)
        self.assertEqual(barometer.encode(0, 1, 0, 0, 0, 0), zero)
        corrupt = frame[:-1] + b'\0'
        self.assertEqual(list(barometer.samples(corrupt + zero + extended)),
                         [(1, 191, 0, 0, 0, 0), (1, 191, 1, 2, 3, 4)])

    def test_qgc_mixed_forwarding(self):
        # Independent common-dialect frames: heartbeat, v1 pressure2, v2 pressure3, IMU.
        heartbeat = bytes.fromhex('fd090000002a010000000000000002030004039f13')
        pressure2 = bytes.fromhex('fe10002a01896400000000407d440000000034080000ba7a')
        pressure3 = bytes.fromhex('fd0e0000002a018f0000c800000000007a440000803f70fe8b35')
        imu = bytes.fromhex('fd3e0000002a01690000e093040000000000' + '00' * 36 +
                            '00407a4400000040000000000000b84100168d6a')
        corrupt = pressure3[:-1] + b'\0'
        packet = heartbeat + pressure2 + corrupt + pressure3 + imu
        diagnostics = io.StringIO()
        with contextlib.redirect_stderr(diagnostics):
            self.assertEqual(list(barometer.samples(packet, qgc=True)), [
                (42, 1, 100, 1013, 0, 2100), (42, 1, 200, 1000, 1, -400),
                (42, 1, 300, 1001, 2, 2300)])
        self.assertEqual(diagnostics.getvalue(), '42:1 HEARTBEAT\n')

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
