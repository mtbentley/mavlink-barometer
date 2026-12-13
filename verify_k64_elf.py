"""Audit linked FRDM-K64F firmware and the corresponding raw flash image."""
import argparse
from pathlib import Path
import struct

from elftools.common.exceptions import ELFError
from elftools.elf.constants import P_FLAGS, SH_FLAGS
from elftools.elf.elffile import ELFFile


FLASH_SIZE = 1024 * 1024
RAM_BASE = 0x1fff0000
STACK_TOP = RAM_BASE + 256 * 1024
# K64 RM 29.3.1: no protection, FSEC=0xfe (unsecured), FOPT=0xff.
CONFIG = bytes.fromhex('ffffffff ffffffff ffffffff feffffff')


def require(condition, message):
    if not condition:
        raise ValueError(message)


def layout(elf):
    sections = [s for s in elf.iter_sections()
                if s['sh_size'] and s['sh_flags'] & SH_FLAGS.SHF_ALLOC]
    sections.sort(key=lambda s: s['sh_addr'])
    names = [s.name for s in sections]
    require(names == ['.vectors', '.config', '.text', '.bss'],
            f'unexpected allocated sections: {names}')
    vectors, config, text, bss = sections
    require(vectors['sh_addr'] == 0 and vectors['sh_size'] == 64, 'invalid vector table layout')
    require(config['sh_addr'] == 0x400 and config['sh_size'] == len(CONFIG),
            'invalid flash configuration layout')
    end = text['sh_addr'] + text['sh_size']
    require(text['sh_addr'] == 0x410 and end <= FLASH_SIZE
            and text['sh_flags'] & SH_FLAGS.SHF_EXECINSTR, 'invalid flash code layout')
    # No C runtime: reset copies no .data and run explicitly zeros only milliseconds.
    require(bss['sh_addr'] == RAM_BASE and bss['sh_size'] == 4 and bss['sh_type'] == 'SHT_NOBITS'
            and bss['sh_flags'] & SH_FLAGS.SHF_WRITE, 'unexpected RAM allocation')

    loads = []
    for segment in elf.iter_segments():
        kind = segment['p_type']
        require(kind not in ('PT_INTERP', 'PT_DYNAMIC'), 'runtime loader dependency')
        if kind != 'PT_LOAD':
            continue
        base, size = segment['p_vaddr'], segment['p_memsz']
        require(segment['p_paddr'] == base, 'load address differs from run address')
        if base == RAM_BASE:
            require(size == bss['sh_size'] and not segment['p_filesz']
                    and segment['p_flags'] & P_FLAGS.PF_W, 'invalid RAM segment')
        else:
            require(base + size <= end and size == segment['p_filesz'], 'invalid flash segment')
        loads.append(segment)
    for section in sections:
        matches = [s for s in loads if s.section_in_segment(section)]
        require(len(matches) == 1, f'{section.name} must be loaded exactly once')
        segment = matches[0]
        if section is not bss:
            require(section['sh_type'] == 'SHT_PROGBITS' and
                    section['sh_offset'] - segment['p_offset'] == section['sh_addr'] - segment['p_vaddr'],
                    f'invalid flash mapping for {section.name}')
        if section is text:
            require(segment['p_flags'] & P_FLAGS.PF_X, 'code segment is not executable')
    return vectors, config, text


def audit(elf, binary):
    require(elf.elfclass == 32 and elf.little_endian and elf['e_machine'] == 'EM_ARM'
            and elf['e_type'] == 'ET_EXEC', 'expected a little-endian ARM32 executable')
    vectors, config, text = layout(elf)
    require(config.data() == CONFIG, 'incorrect K64F flash configuration')
    symtab = elf.get_section_by_name('.symtab')
    require(symtab is not None, 'need an unstripped ELF')
    symbols = {}
    for symbol in symtab.iter_symbols():
        if symbol.name:
            require(symbol['st_shndx'] != 'SHN_UNDEF', f'unresolved symbol: {symbol.name}')
            symbols[symbol.name] = symbol
    ms = symbols.get('milliseconds')
    require(ms is not None and ms['st_value'] == RAM_BASE and ms['st_size'] == 4
            and ms['st_shndx'] == elf.get_section_index('.bss'), 'expected milliseconds in .bss')

    words = struct.unpack('<16I', vectors.data())
    require(words[0] == STACK_TOP, f'incorrect initial stack pointer: {words[0]:#x}')
    require(elf['e_entry'] == words[1], 'ELF entry differs from reset vector')
    require(not any(words[2:15]), 'unexpected exception vectors')
    end = text['sh_addr'] + text['sh_size']
    for index, name in ((1, 'reset'), (15, 'tick')):
        address = words[index]
        handler = symbols.get(name)
        require(address & 1 and text['sh_addr'] <= (address & ~1) < end
                and handler is not None and handler['st_info']['type'] == 'STT_FUNC'
                and handler['st_shndx'] == elf.get_section_index('.text')
                and handler['st_value'] == address, f'invalid Thumb vector for {name}: {address:#x}')

    # objcopy emits allocated file-backed sections, zero-filling the gap before .config.
    image = bytearray(end)
    for section in (vectors, config, text):
        start = section['sh_addr']
        image[start:start + section['sh_size']] = section.data()
    require(binary.read_bytes() == image, f'{binary} does not match ELF flash contents')
    print(f'{binary}: {end} flash bytes, MSP={words[0]:#x}, reset={words[1]:#x}, '
          f'SysTick={words[15]:#x}; K64F image passed.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('elf', type=Path, nargs='+', help='firmware ELF with a sibling .bin')
    for path in parser.parse_args().elf:
        try:
            with path.open('rb') as stream:
                audit(ELFFile(stream), path.with_suffix('.bin'))
        except (ELFError, OSError, ValueError) as error:
            parser.exit(1, f'{path}: {error}\n')


if __name__ == '__main__':
    main()
