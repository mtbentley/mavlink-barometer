"""Unicorn test peripheral: K64 I2C0 master and the FXOS8700CQ registers we use."""
import struct

import unicorn as uc


BASE = 0x40066000
C1, STATUS, DATA = BASE + 2, BASE + 3, BASE + 4


class Sensor:
    def __init__(self, cpu):
        self.control = self.status = 0
        self.request = bytearray()
        self.receiving = False
        self.pending = None
        self.registers = {0x0D: 0xC7, 0x0B: 0, 0x00: 8, 0x32: 8}
        self.writes = []
        self.fault = None
        cpu.hook_add(uc.UC_HOOK_MEM_WRITE, self.write, begin=BASE, end=DATA)
        cpu.hook_add(uc.UC_HOOK_MEM_READ, self.read, begin=BASE, end=DATA)

    def sample(self, accel, mag):
        for start, values in [(1, [v << 2 for v in accel]), (0x33, mag)]:
            for i, byte in enumerate(struct.pack('>hhh', *values)):
                self.registers[start + i] = byte

    def write(self, cpu, access, address, size, value, context):
        if size != 1:
            raise AssertionError('non-byte I2C write')
        if address == STATUS:
            self.status &= ~(value & 0x12)  # write-one-to-clear IICIF and ARBL
        elif address == C1:
            if value & 0x20 and not self.control & 0x20:  # START
                self.request.clear()
                self.receiving = False
                self.status = 0x20
            elif value & 4:  # repeated START
                if len(self.request) != 2 or not self.status & 0x20:
                    raise AssertionError('invalid repeated START')
                self.receiving = True
            elif not value & 0x20:
                self.status = 0
            self.control = value & ~4
        elif address == DATA:
            if self.control != 0xB0 or self.status & 2:
                raise AssertionError('transmit outside master TX or uncleared IICIF')
            self.request.append(value)
            self.status = 0x22
            if len(self.request) == 1:
                if value != 0x3A:
                    raise AssertionError(f'wrong device address {value:#x}')
                if self.fault == 'nack':
                    self.status |= 1
                elif self.fault == 'stall':
                    self.status &= ~2
            elif len(self.request) == 3:
                reg = self.request[1]
                if self.receiving:
                    if value != 0x3B:
                        raise AssertionError('expected read address')
                    self.index = reg
                else:
                    self.registers[reg] = value
                    self.writes.append((reg, value))

    def read(self, cpu, access, address, size, value, context):
        if address == STATUS:
            cpu.mem_write(address, bytes([self.status]))
        elif address == DATA:
            if not self.receiving or self.control & 0x10 or self.status & 2:
                raise AssertionError('unexpected RX read')
            # The first read is a dummy. Each subsequent read clocks another
            # byte unless a STOP was issued. The last byte must be NACKed.
            if self.pending is not None:
                byte, nack = self.pending
                if nack != (not self.control & 0x20):
                    raise AssertionError('missing or premature final NACK/STOP')
                cpu.mem_write(address, bytes([byte]))
                self.pending = None
            if self.control & 0x20:
                self.pending = self.registers[self.index], bool(self.control & 8)
                self.index += 1
                if self.index == 7 and self.registers.get(0x5C, 0) & 0x20:
                    self.index = 0x33  # hybrid auto-increment skips to magnetometer
                self.status |= 2
