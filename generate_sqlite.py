"""Generate the dialect header used by mavlink.c."""
import argparse
from pathlib import Path
import xml.etree.ElementTree as ET

from generate import PREAMBLE, crc_extra, definitions, layout


METADATA = ('path', 'timestamp_us', 'system_id', 'component_id', 'packet_seq', 'msg_id', 'message')
RESERVED = set(METADATA) | {'rowid', '_rowid_', 'oid'}


def sqlite_header(path, selected):
    columns = {}
    cases = []
    for msg, name, number in definitions(path, selected):
        base, extensions = layout(msg)
        offset = 0
        members = []
        used = set()
        for f in base + extensions:
            column = f.name.lower()
            if column in RESERVED or column.startswith('field_'):
                column = 'field_' + column
            if column in used:
                raise ValueError(f'case-insensitive field collision in {name}: {column}')
            used.add(column)
            index = columns.setdefault(column, len(METADATA) + len(columns))
            if f.array:
                kind = 'TEXT' if f.kind == 'char' else 'BLOB'
            else:
                kind = 'UINT8' if f.kind == 'char' else f.kind.removesuffix('_t').upper()
            members.append(f'            {{{index}, {offset}, {f.size}, M2_{kind}}},')
            offset += f.size
        cases.extend([f'    case {number}: {{', '        static const Field fields[] = {',
                      *members, '        };',
                      f'        static const Message msg = {{"{name}", {crc_extra(name, base)}, '
                      f'{len(members)}, fields}};', '        return &msg;', '    }'])
    return '\n'.join([
        PREAMBLE,
        'typedef enum { M2_INT8, M2_UINT8, M2_INT16, M2_UINT16, M2_INT32, M2_UINT32,',
        '               M2_INT64, M2_UINT64,',
        '               M2_FLOAT, M2_DOUBLE, M2_TEXT, M2_BLOB } Kind;',
        'typedef struct { int column; uint8_t offset, size; Kind kind; } Field;',
        'typedef struct { const char *name; uint8_t extra, count; const Field *fields; } Message;',
        'static const char *const columns[] = {',
        *(f'    "{column}",' for column in columns), '};',
        'static const Message *lookup(uint32_t id) {', '    switch (id) {', *cases,
        '    default: return NULL;', '    }', '}', '#endif', ''])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dialect', type=Path)
    parser.add_argument('messages', nargs='*', help='message names (default: all)')
    parser.add_argument('-o', '--output', type=Path, required=True)
    args = parser.parse_args()
    try:
        args.output.write_text(sqlite_header(args.dialect, set(args.messages)), encoding='ascii')
    except (ValueError, OSError, ET.ParseError, KeyError) as error:
        parser.error(str(error))
