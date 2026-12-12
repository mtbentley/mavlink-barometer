import os
from pathlib import Path
import sqlite3
import struct
import subprocess
import tempfile
import unittest

from generate_sqlite import sqlite_header
from test_generate import PRESSURE


# Independent MAVLink 2 and 1 wire vectors from pymavlink.
FIRST = bytes.fromhex('fd0e0000012a011d0000d204000000507d440000000066084d83')
SECOND = bytes.fromhex('fe0e022a0189d304000000a07944000000003efef62b')
HEARTBEAT = bytes.fromhex('fd090000002a010000000000000002030004039f13')


def record(frame, timestamp=1700000000123456):
    return timestamp.to_bytes(8, 'big') + frame


class LogTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        root = Path(cls.enterClassContext(tempfile.TemporaryDirectory()))
        cls.log = root / 'test.tlog'
        (root / 'pressure.xml').write_text(PRESSURE)
        dialect = root / 'test.xml'
        dialect.write_text('''<mavlink><include>pressure.xml</include><messages>
            <message id="137" name="SCALED_PRESSURE2">
              <field name="time_boot_ms" type="uint32_t"/>
              <field name="press_abs" type="float"/>
              <field name="press_diff" type="float"/>
              <field name="temperature" type="int16_t"/>
            </message>
            <message id="66051" name="CUSTOM">
              <field name="label" type="char[6]"/>
              <field name="message" type="uint64_t"/>
              <field name="values" type="int16_t[2]"/>
            </message></messages></mavlink>''')
        (root / 'dialect.h').write_text(sqlite_header(dialect, set()))
        source = Path(__file__).with_name('mavlink.c')
        subprocess.run([os.environ.get('CC', 'cc'), '-std=c99', '-Wall', '-Wextra', '-Werror',
                        '-fPIC', '-shared', '-I', root, source, '-o', root / 'mavlink.so'], check=True)
        cls.db = sqlite3.connect(':memory:')
        cls.addClassCleanup(cls.db.close)
        cls.db.enable_load_extension(True)
        cls.db.load_extension(str(root / 'mavlink.so'))
        cls.db.enable_load_extension(False)

    def query(self, sql):
        return self.db.execute(sql, (str(self.log),)).fetchall()

    def test_mixed_log_and_aggregation(self):
        self.log.write_bytes(record(FIRST) + record(HEARTBEAT) + record(SECOND, 12))
        self.assertEqual(self.query('''SELECT rowid,timestamp_us,system_id,component_id,
            packet_seq,msg_id,message,time_boot_ms,press_abs,temperature,temperature_press_diff
            FROM mavlink(?) ORDER BY timestamp_us'''), [
                (3, 12, 42, 1, 2, 137, 'SCALED_PRESSURE2', 1235, 998.5, -450, None),
                (1, 1700000000123456, 42, 1, 1, 29, 'SCALED_PRESSURE', 1234, 1013.25, 2150, 0)])
        self.assertEqual(self.query('SELECT system_id,avg(press_abs) FROM mavlink(?) GROUP BY system_id'),
                         [(42, 1005.875)])
        self.assertEqual(self.query("SELECT temperature FROM mavlink(?) WHERE message='SCALED_PRESSURE'"),
                         [(2150,)])

    def test_custom_arrays_and_unsigned_range(self):
        from barometer import checksum
        from generate import crc_extra, layout, messages
        custom = list(messages(self.log.with_name('test.xml'), set()))[-1]
        extra = crc_extra('CUSTOM', layout(custom)[0])
        payload = struct.pack('<Qhh6s', 2**64 - 1, -1, 513, b'abc').rstrip(b'\0')
        body = bytes([len(payload), 0, 0, 1, 2, 3, 3, 2, 1]) + payload
        self.log.write_bytes(record(b'\xfd' + body + checksum(body, extra)))
        self.assertEqual(self.query('SELECT msg_id,label,field_message,hex("values"),press_abs FROM mavlink(?)'),
                         [(66051, 'abc', str(2**64 - 1), 'FFFF0102', None)])

    def test_skips_crc_failures_and_signed_records(self):
        signed = FIRST[:2] + b'\x01' + FIRST[3:] + bytes(13)
        self.log.write_bytes(record(FIRST[:-1] + b'\0') + record(signed) + record(SECOND))
        self.assertEqual(self.query('SELECT rowid,temperature FROM mavlink(?)'), [(3, -450)])

    def test_empty_missing_and_truncated(self):
        self.log.unlink(missing_ok=True)
        with self.assertRaisesRegex(sqlite3.Error, 'cannot open'):
            self.query('SELECT count(*) FROM mavlink(?)')
        self.log.write_bytes(b'')
        self.assertEqual(self.query('SELECT count(*) FROM mavlink(?)'), [(0,)])
        for partial in (b'abc', record(b'bad'), record(FIRST[:-1])):
            self.log.write_bytes(record(FIRST) + partial)
            with self.assertRaisesRegex(sqlite3.Error, 'record 2'):
                self.query('SELECT count(*) FROM mavlink(?)')
