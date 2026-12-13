"""Opt-in interoperability check against pinned MAVLink XML and C headers."""
import os
from pathlib import Path
import subprocess
import tempfile

from generate import Dialect, crc_extra, generate, layout


XML_REV = '8cd1fd9bf2d1d4cbe2e8a1db6e4f8062faef7212'
C_REV = '02611a3425372d1e52b6de2b51036048ea3d6ec1'


def fetch(root, repo, revision):
    directory = root / repo
    subprocess.run(['git', 'init', '-q', str(directory)], check=True)
    subprocess.run(['git', 'fetch', '-q', '--depth=1', f'https://github.com/mavlink/{repo}.git',
                    revision], cwd=directory, check=True)
    subprocess.run(['git', 'checkout', '-q', '--detach', revision], cwd=directory, check=True)
    return directory


def check_message(message):
    name = message.attrib['name']
    tag = name.lower()
    macro = f'MAVLINK_MSG_ID_{name}'
    base, extensions = layout(message)
    fields = base + extensions
    yield f'''static void check_{tag}(void) {{
    assert({macro} == {int(message.attrib['id'])});
    assert({macro}_CRC == {crc_extra(name, base)});
    assert({macro}_MIN_LEN == {sum(f.size for f in base)});
    assert({macro}_LEN == {sum(f.size for f in fields)});
    mavlink_message_t msg = {{0}};
    msg.msgid = {macro};
    uint8_t wire[MAVLINK_MAX_PACKET_LEN], encoded[267];
    for (int full = 0; full <= 1; ++full) {{
        uint8_t *payload = (uint8_t *)_MAV_PAYLOAD_NON_CONST(&msg);
        for (size_t i = 0; i < {macro}_LEN; ++i)
            payload[i] = full ? i + 1 : 0;'''
    # The protocol supplies this constant rather than accepting an arbitrary byte.
    for f in fields:
        if f.version:
            yield f'        payload[offsetof(mavlink_{tag}_t, {f.name})] = MAVLINK_VERSION;'
    yield f'''        mavlink_finalize_message(&msg, 42, 191, {macro}_MIN_LEN, {macro}_LEN, {macro}_CRC);
        size_t n = mavlink_msg_to_send_buffer(wire, &msg);
        mavlink_{tag}_t reference;
        mavlink_msg_{tag}_decode(&msg, &reference);
        m2_{tag} decoded;
        assert(m2_{tag}_decode(&decoded, wire, n));'''
    # Compare named fields, not struct padding. This catches symmetric layout errors.
    for f in fields:
        yield f'        CHECK_FIELD({f.name});'
    yield f'''        size_t written = m2_{tag}_encode(encoded, sizeof encoded, msg.seq, 42, 191, &decoded);
        assert(written == n && memcmp(encoded, wire, n) == 0);
    }}
}}'''


def main():
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        xml = fetch(root, 'mavlink', XML_REV) / 'message_definitions/v1.0/common.xml'
        reference = fetch(root, 'c_library_v2', C_REV)
        (root / 'generated.h').write_text(generate(xml, set()))
        definitions = Dialect(xml).messages
        if len(definitions) != 235:
            raise ValueError(f'expected 235 messages, found {len(definitions)}')
        with (root / 'verify.c').open('w') as out:
            print('''#include <assert.h>
#include <stddef.h>
#include <string.h>
#include "generated.h"
#include <common/mavlink.h>
#define CHECK_FIELD(field) assert(sizeof decoded.f_##field == sizeof reference.field && \\
    !memcmp(&decoded.f_##field, &reference.field, sizeof reference.field))''', file=out)
            for message in definitions:
                print(*check_message(message), sep='\n', file=out)
            print('int main(void) {', file=out)
            for message in definitions:
                print(f'    check_{message.attrib["name"].lower()}();', file=out)
            print('    return 0;\n}', file=out)
        subprocess.run([os.environ.get('CC', 'cc'), '-std=c99', '-isystem', str(reference),
                        'verify.c', '-o', 'verify'], cwd=root, check=True)
        subprocess.run([root / 'verify'], check=True)
        print(f'Passed: {len(definitions)} messages, two frames each; IDs, lengths, CRC extras, '
              'decoded fields and re-encoded bytes match the official C library.')


if __name__ == '__main__':
    main()
