#!/usr/bin/env python3
"""Reject unvalidated MIPS32/Taroko instructions in PE code."""
from pathlib import Path
import struct
import sys


def check(path):
    data = Path(path).read_bytes()
    if data[:7] != b'\x7fELF\x01\x01\x01' or struct.unpack_from('<H', data, 18)[0] != 8:
        raise ValueError('expected a little-endian ELF32 MIPS image')
    section_offset = struct.unpack_from('<I', data, 32)[0]
    section_size, section_count, shstrndx = struct.unpack_from('<HHH', data, 46)
    if section_size != 40 or not section_count or shstrndx >= section_count:
        raise ValueError('missing ELF32 section table')
    shstr_hdr = struct.unpack_from('<10I', data, section_offset + shstrndx * section_size)
    shstr_off, shstr_size = shstr_hdr[4], shstr_hdr[5]
    shstr = data[shstr_off:shstr_off + shstr_size]

    def section_name(name_off):
        end = shstr.find(b'\x00', name_off)
        return shstr[name_off:end if end != -1 else len(shstr)].decode('ascii', 'replace')

    failures = []
    entry_trampolines = 0
    for index in range(section_count):
        section = struct.unpack_from('<10I', data, section_offset + index * section_size)
        name_off, kind, flags, address, offset, size, *_ = section
        if not flags & 4:  # SHF_EXECINSTR: exclude rodata and mailbox contents.
            continue
        if kind != 1 or size % 4 or offset + size > len(data):
            raise ValueError('invalid executable section')
        sec_name = section_name(name_off)
        for at in range(0, size, 4):
            word = struct.unpack_from('<I', data, offset + at)[0]
            op = word >> 26
            rs = (word >> 21) & 0x1f
            rt = (word >> 16) & 0x1f
            func = word & 0x3f
            pc = address + at
            bad = False
            # SPECIAL2 / SPECIAL3
            if op in (0x1c, 0x1f):
                bad = True
            # SPECIAL traps (tge, tgeu, tlt, tltu, teq, tne)
            elif op == 0 and func in (0x30, 0x31, 0x32, 0x33, 0x34, 0x36):
                bad = True
            # REGIMM traps (tgei, tgeiu, tlti, tltiu, teqi, reserved 0x0d, tnei)
            elif op == 0x01 and 0x08 <= rt <= 0x0e:
                bad = True
            # ll (0x30), pref (0x33), sc (0x38)
            elif op in (0x30, 0x33, 0x38):
                bad = True
            # Indirect jr (non-$ra), allowing only pe_entry's single jr $t9 trampoline
            elif op == 0 and func == 0x08 and rs != 31:
                if sec_name == '.entry' and rs == 25 and entry_trampolines == 0:
                    entry_trampolines += 1
                else:
                    bad = True
            if bad:
                failures.append(f'0x{pc:08x}: 0x{word:08x}')
    if failures:
        raise ValueError('unvalidated PE instruction(s):\n' + '\n'.join(failures))


if __name__ == '__main__':
    check(sys.argv[1])
