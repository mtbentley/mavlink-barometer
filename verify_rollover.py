"""Check pinned QGC loss calculations and the public MAVLink C parser at wrap."""
from hashlib import sha256
import os
from pathlib import Path
import subprocess
import tempfile
from urllib.request import urlopen

from barometer import checksum
from verify_common import C_REV, fetch
from verify_qgc import HEARTBEAT


def check_sdk(root):
    headers = fetch(root, 'c_library_v2', C_REV)
    program = root / 'parse'
    subprocess.run([os.environ.get('CC', 'cc'), '-std=c99', '-isystem', headers,
                    Path(__file__).with_suffix('.c'), '-o', program], check=True)
    for sequences in ([254, 255, 0], [254, 0], [41, 43]):
        stream = bytearray()
        for seq in sequences:
            frame = bytearray(HEARTBEAT[:-2])
            frame[4] = seq
            stream.extend(frame + checksum(frame[1:], 50))
        output = subprocess.check_output([program], input=stream)
        rows = [tuple(map(int, line.split())) for line in output.splitlines()]
        print(f'SDK (message.seq, current_rx_seq, packet_rx_drop_count): {rows}')
        # Characterize this SDK revision, not the desired loss semantics.
        if rows != [(seq, (seq + 1) % 256, 0) for seq in sequences]:
            raise AssertionError(f'unexpected SDK parser status for {sequences}: {rows}')


# Compile only the upstream gap calculation. Pin the entire downloaded file
# before extracting code; never compile a moving branch or unchecked response.
def counter(path, digest, start, stop, message):
    url = f'https://raw.githubusercontent.com/mavlink/qgroundcontrol/{path}/MAVLinkProtocol.cc'
    with urlopen(url, timeout=15) as response:
        source = response.read()
    if sha256(source).hexdigest() != digest:
        raise ValueError(f'unexpected source for {url}')
    text = source.decode()
    begin = text.index(start)
    end = text.index(stop, begin)
    return f'''
    [](uint8_t expectedSeq, uint8_t seq) {{
        struct {{ uint8_t seq; }} {message} = {{seq}};
        {text[begin:end]}
        return lostMessages;
    }}'''


def main():
    old = counter('1ca96414cbdf9b3c0f13e1786ae132335a20be2e/src/comm',
                  '157727ef113961857b817e00ef645edde7b031f89af743917c9a2ecfec9c07f9',
                  'int lostMessages = 0;', '// Log how many were lost', '_message')
    new = counter('9d6bb59b3d5804c9aba83b1cce29b2499dc6fb45/src/Comms',
                  'af39a73527bf5bf9c9cdbec5eb74a5d8f2fc221beea6bf6af0eb87678f6f4825',
                  'uint64_t lostMessages;', '_totalLossCounter[mavlinkChannel] +=', 'message')
    source = f'''#include <stdint.h>
#include <iostream>
int main() {{
    auto legacy = {old};
    auto current = {new};
    unsigned previous, received;
    while (std::cin >> previous >> received) {{
        uint8_t expected = previous + 1;
        std::cout << legacy(expected, received) << ' ' << current(expected, received) << '\\n';
    }}
}}
'''
    # Drop packets by absolute index, not by sequence byte. The number removed
    # is the oracle, independent of either receiver's wraparound arithmetic.
    stream = bytes(range(256)) + bytes(range(4))
    cases = [(), (42,), (255,), (256,), (255, 256), (254, 255, 256)]
    pairs = []
    for dropped in cases:
        received = [seq for i, seq in enumerate(stream) if i not in dropped]
        pairs.append(list(zip(received, received[1:])))
    data = ''.join(f'{a} {b}\n' for case in pairs for a, b in case)
    with tempfile.TemporaryDirectory() as tmp:
        program = Path(tmp) / 'loss'
        subprocess.run([os.environ.get('CXX', 'c++'), '-std=c++11', '-x', 'c++', '-', '-o', program],
                       text=True, input=source, check=True)
        results = subprocess.check_output([program], input=data, text=True).splitlines()
        check_sdk(Path(tmp))
    rows = iter(results)
    for dropped, case in zip(cases, pairs):
        legacy = current = 0
        for _ in case:
            a, b = map(int, next(rows).split())
            legacy += a
            current += b
        missing = [stream[i] for i in dropped]
        print(f'Dropped {missing}: expected {len(dropped)}, QGC 4.4.5 {legacy}, QGC 9d6bb59 {current}')
        if current != len(dropped):
            raise AssertionError(f'incorrect loss count for {missing}')
        # Characterize the known 4.4.5 bug separately from the correctness check.
        if legacy != len(dropped) - (255 in dropped):
            raise AssertionError(f'unexpected 4.4.5 result for {missing}')


if __name__ == '__main__':
    main()
