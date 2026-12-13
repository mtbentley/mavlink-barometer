import os
from pathlib import Path
import subprocess
import tempfile
import unittest

import barometer
from generate import catalog, generate


PRESSURE = '''<mavlink><messages>
<message id="29" name="SCALED_PRESSURE">
  <field type="uint32_t" name="time_boot_ms"/>
  <field type="float" name="press_abs"/>
  <field type="float" name="press_diff"/>
  <field type="int16_t" name="temperature"/>
  <extensions/>
  <field type="int16_t" name="temperature_press_diff"/>
</message></messages></mavlink>'''

CUSTOM = '''<mavlink><include>base.xml</include><messages>
<message id="66051" name="READINGS">
  <field type="char[5]" name="label"/>
  <field type="uint16_t[2]" name="values"/>
  <field type="int32_t" name="delta"/>
  <extensions/>
  <field type="uint8_t" name="index"/>
  <field type="double" name="gain"/>
</message></messages></mavlink>'''

PROGRAM = '''
#include "sensors.h"
#include <assert.h>
#include <string.h>
int main(void) {
    uint8_t frame[267];
    const uint8_t reference[] = {
        0xfd,14,0,0,0,1,191,29,0,0,0xe8,3,0,0,0,0x50,0x7d,0x44,0,0,0,0,0x66,8,2,0xcf
    };
    m2_scaled_pressure p = {.f_time_boot_ms=1000, .f_press_abs=1013.25f, .f_temperature=2150};
    assert(!m2_scaled_pressure_encode(frame, 10, 0, 1, 191, &p));
    assert(!m2_scaled_pressure_encode(frame, sizeof frame, 0, 0, 191, &p));
    assert(!m2_scaled_pressure_encode(frame, sizeof frame, 0, 1, 0, &p));
    size_t n = m2_scaled_pressure_encode(frame, sizeof frame, 0, 1, 191, &p);
    assert(n == sizeof reference && !memcmp(frame, reference, n));
    p.f_temperature_press_diff = -1;
    assert(m2_scaled_pressure_decode(&p, reference, n));
    assert(p.f_temperature_press_diff == 0 && p.f_temperature == 2150);
    for (size_t i = 0; i < n; ++i) assert(!m2_scaled_pressure_decode(&p, frame, i));
    frame[10] ^= 1;
    assert(!m2_scaled_pressure_decode(&p, frame, n));

    m2_readings r = {.f_label="test", .f_values={256,513}, .f_delta=-2, .f_index=7, .f_gain=1.5};
    n = m2_readings_encode(frame, sizeof frame, 255, 42, 191, &r);
    const uint8_t wire[] = {3,2,1,254,255,255,255,0,1,1,2,'t','e','s','t',0,7};
    assert(n == 34 && !memcmp(frame+7, wire, sizeof wire));
    assert(!m2_scaled_pressure_decode(&p, frame, n));
    m2_readings decoded;
    assert(m2_readings_decode(&decoded, frame, n));
    assert(decoded.f_gain == 1.5 && decoded.f_values[1] == 513 && decoded.f_delta == -2);
    m2_stream stream = {0};
    assert(!m2_feed(&stream, 42));
    for (size_t i = 0; i < n; ++i)
        assert(m2_feed(&stream, frame[i]) == (i+1 == n ? n : 0));
    assert(m2_id(stream.frame) == 66051);
    assert(m2_readings_decode(&decoded, stream.frame, n));
    for (size_t i = 0; i < sizeof reference; ++i)
        assert(m2_feed(&stream, reference[i]) == (i+1 == sizeof reference ? sizeof reference : 0));
    assert(m2_scaled_pressure_decode(&p, stream.frame, sizeof reference));
    uint8_t v1[22] = {0xfe,14,7,1,191,29};
    memcpy(v1+6, reference+10, 14);
    uint16_t crc = m2_crc(v1+1, 19, 115);
    v1[20] = crc;
    v1[21] = crc >> 8;
    for (size_t i = 0; i < sizeof v1; ++i)
        assert(m2_feed(&stream, v1[i]) == (i+1 == sizeof v1 ? sizeof v1 : 0));
    assert(m2_scaled_pressure_decode(&p, stream.frame, sizeof v1));
    assert(p.f_temperature == 2150 && p.f_press_abs == 1013.25f);
    for (unsigned len = 1; len <= 16; ++len) {
        uint8_t candidate[24] = {0xfe,len,7,1,191,29};
        crc = m2_crc(candidate+1, 5+len, 115);
        candidate[6+len] = crc;
        candidate[7+len] = crc >> 8;
        assert(m2_scaled_pressure_decode(&p, candidate, 8+len) == (len == 14));
    }
    /* A v2 receiver must still accept untrimmed zeros and future extensions. */
    uint8_t v2[30] = {0xfd,18,0,0,7,1,191,29};
    memcpy(v2+10, reference+10, 14);
    v2[26] = 9;
    crc = m2_crc(v2+1, 27, 115);
    v2[28] = crc;
    v2[29] = crc >> 8;
    assert(m2_scaled_pressure_decode(&p, v2, sizeof v2));
    assert(p.f_temperature == 2150 && p.f_temperature_press_diff == 0);
    return 0;
}
'''


class GeneratorTests(unittest.TestCase):
    def setUp(self):
        self.root = Path(self.enterContext(tempfile.TemporaryDirectory()))
        (self.root / 'base.xml').write_text(PRESSURE)
        self.dialect = self.root / 'custom.xml'
        self.dialect.write_text(CUSTOM)

    def test_generated_code(self):
        (self.root / 'sensors.h').write_text(generate(self.dialect, set()))
        (self.root / 'check.c').write_text(PROGRAM)
        subprocess.run([os.environ.get('CC', 'cc'), '-std=c99', '-Wall', '-Wextra',
                        '-Werror', '-pedantic', 'check.c', '-o', 'check'], cwd=self.root, check=True)
        subprocess.run([self.root / 'check'], check=True)

    def test_stream_recovery(self):
        # Compare the continuous C reader with the packet-bounded UDP reader.
        (self.root / 'sensors.h').write_text(generate(self.dialect, {'SCALED_PRESSURE'}))
        (self.root / 'read.c').write_text('''
#include "sensors.h"
#include <stdio.h>
int main(void) {
    m2_stream stream = {0};
    for (;;) {
        int byte = getchar();
        size_t n = m2_feed(&stream, byte);
        if (!n && byte == EOF) return 0;
        if (n && fwrite(stream.frame, 1, n, stdout) != n) return 1;
    }
}
''')
        subprocess.run([os.environ.get('CC', 'cc'), '-std=c99', '-Wall', '-Wextra', '-Werror',
                        'read.c', '-o', 'read'], cwd=self.root, check=True)
        first = barometer.encode(1, 42, 123, 1000, 2, 2100)
        second = barometer.encode(2, 42, 0xfefd, 999, 1, 2200)
        body = bytes([14, 3, 42, 191, 29]) + first[10:-2]
        v1 = b'\xfe' + body + barometer.checksum(body)

        def check(wire, expected, times):
            frames = subprocess.check_output([self.root / 'read'], input=wire, timeout=2)
            self.assertEqual(frames, expected)
            self.assertEqual([s.timestamp_us // 1000 for s in barometer.samples(wire)], times)

        for damage in [
                first[:1] + b'\x01' + first[2:],    # shorter
                first[:1] + b'\x16' + first[2:],    # consumes the next header
                first[:1] + b'\xff' + first[2:],    # still incomplete at EOF
                first[:14] + first[15:],            # dropped payload byte
                first[:16] + b'\x07' + first[16:],  # inserted byte
                first[:-1], first[:7], v1[:-6],     # truncated frames
                b'noise\xfe\xff\x01\xfd\x07\x00\x00junk',
                first[:-1] + bytes([first[-1] ^ 1])]:
            with self.subTest(damage=damage.hex()):
                check(damage + second + v1, second + v1, [0xfefd, 123])

        # Corrupt frame ends exactly after two good ones. Return both, in
        # order, even if the second is already buffered when the first wins.
        bad = first[:1] + bytes([14 + len(second) + len(v1)]) + first[2:]
        check(bad + second + v1 + first, second + v1 + first, [0xfefd, 123, 123])

        def wrap(msg, extra, payload, flags=0):
            body = bytes([len(payload), flags, 0, 1, 42, 191, msg, 0, 0]) + payload
            return b'\xfd' + body + barometer.checksum(body, extra) + bytes(13 if flags else 0)

        # A full recognizable frame embedded in a valid payload is data.
        extended = wrap(29, 115, first[10:-2] + second)
        opaque = wrap(200, 240, second) + wrap(29, 115, second.ljust(255, b'\0'), 1)
        check(extended + opaque + v1, extended + v1, [123, 123])

    def test_version_from_includes_and_overrides(self):
        # Both the standalone header and the Pi text catalog must encode the
        # dialect byte, even if the caller tries to supply a different value.
        base = self.root / 'base.xml'
        base.write_text('''<mavlink><version>6</version><messages>
          <message id="11" name="STATUS">
            <field type="uint8_t_mavlink_version" name="version"/>
          </message></messages></mavlink>''')
        (self.root / 'middle.xml').write_text('<mavlink><include>base.xml</include></mavlink>')
        (self.root / 'check.c').write_text('''
#include "pi_stream.h"
#include <assert.h>
#include <string.h>
int main(void) {
    m2_status status = {.f_version = 99};
    uint8_t a[267], b[267];
    size_t n = m2_status_encode(a, sizeof a, 0, 1, 191, &status);
    assert(n == 13 && a[0] == 0xfd && a[10] == EXPECTED);
    assert(encode_line("STATUS", b, 0, 1, 191) == n);
    assert(!memcmp(a, b, n));
    assert(!encode_line("STATUS version=99", b, 0, 1, 191));
}
''')
        for override, expected in [('', 6), ('<version>7</version>', 7),
                                   ('<version>0</version>', 0)]:
            with self.subTest(version=expected):
                self.dialect.write_text(f'<mavlink><include>middle.xml</include>{override}</mavlink>')
                (self.root / 'pi_messages.h').write_text(generate(self.dialect, {'STATUS'}))
                (self.root / 'pi_catalog.h').write_text(catalog(self.dialect, {'STATUS'}))
                subprocess.run([os.environ.get('CC', 'cc'), '-std=c99', '-Wall', '-Wextra',
                                '-Werror', '-I.', '-I', Path(__file__).resolve().parent,
                                f'-DEXPECTED={expected}', 'check.c', '-o', 'check'],
                               cwd=self.root, check=True)
                subprocess.run([self.root / 'check'], check=True)
        for bad in (-1, 256):
            self.dialect.write_text(f'<mavlink><include>base.xml</include><version>{bad}</version></mavlink>')
            with self.assertRaisesRegex(ValueError, 'version'):
                generate(self.dialect, set())

    def test_wire_compatibility_across_dialects(self):
        # Same numeric values and ID. Only the XML definition changes.
        source = '''
#include "sensors.h"
#include <stdio.h>
int main(void) {
    uint8_t frame[267];
    m2_scaled_pressure p = {.f_time_boot_ms = 1000, .f_temperature = 2150};
    size_t n = m2_scaled_pressure_encode(frame, sizeof frame, 0, 1, 191, &p);
    return !n || fwrite(frame, 1, n, stdout) != n;
}
'''
        (self.root / 'encode.c').write_text(source)

        def encode(xml):
            path = self.root / 'base.xml'
            path.write_text(xml)
            (self.root / 'sensors.h').write_text(generate(path, set()))
            subprocess.run([os.environ.get('CC', 'cc'), '-std=c99', 'encode.c', '-o', 'encode'],
                           cwd=self.root, check=True)
            return subprocess.check_output([self.root / 'encode'])

        original = encode(PRESSURE)
        renamed = encode(PRESSURE.replace('press_abs', 'ambient_pressure'))
        self.assertEqual(original[:-2], renamed[:-2])
        self.assertNotEqual(original[-2:], renamed[-2:])
        extended = PRESSURE.replace('</message>', '<field type="uint32_t" name="extra"/></message>')
        self.assertEqual(encode(extended), original)

    def test_unknown_message_and_oversized_payload(self):
        with self.assertRaisesRegex(ValueError, 'MISSING'):
            generate(self.dialect, {'MISSING'})
        self.dialect.write_text(CUSTOM.replace('char[5]', 'char[255]'))
        with self.assertRaisesRegex(ValueError, 'payload size'):
            generate(self.dialect, set())
