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
        decoder = barometer.common.MAVLink(None)
        for timestamp, temperature in [(1, -32768), (6, 32767)]:
            msg = decoder.decode(bytearray(self.receiver.recv(512)))
            self.assertEqual((msg.time_boot_ms, msg.temperature), (timestamp, temperature))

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
