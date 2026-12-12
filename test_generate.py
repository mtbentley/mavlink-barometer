import os
from pathlib import Path
import subprocess
import tempfile
import unittest

from generate import generate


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
