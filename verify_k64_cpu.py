"""Run the actual K64F flash images against small deterministic Unicorn peripheral models."""
from collections import deque
from pathlib import Path
import random
import struct
import sys

from elftools.elf.elffile import ELFFile
from pymavlink.dialects.v20 import common
import unicorn as uc
from unicorn import arm_const as arm

from k64_sensor_model import Sensor
from verify_k64 import COMPONENT_ID, SYSTEM_ID


S1, DATA = 0x4006A004, 0x4006A007
CORE_HZ = 20_971_520
# (address, access width, value), including unrelated SIM reset bits to preserve.
STARTUP = [
    (0x4005200E, 2, 0xC520), (0x4005200E, 2, 0xD928), (0x40052000, 2, 0x1D2),
    (0xE000ED88, 4, 0xF00000), (0x40048038, 4, 0x40582), (0x40048034, 4, 0xF0100430),
    (0x4004A040, 4, 0x300), (0x4004A044, 4, 0x300),
    (0x4006A000, 1, 0), (0x4006A001, 1, 11), (0x4006A00A, 1, 12),
    (0x4006A015, 1, 1), (0x4006A003, 1, 12),
    (0xE000E014, 4, 20971), (0xE000E018, 4, 0), (0xE000E010, 4, 7),
]


class Board:
    def __init__(self, elf):
        with elf.open('rb') as stream:
            symbols = ELFFile(stream).get_section_by_name('.symtab')
            self.clock = symbols.get_symbol_by_name('milliseconds')[0]['st_value']
        image = elf.with_suffix('.bin').read_bytes()
        sp, self.pc = struct.unpack_from('<II', image)
        self.tick = struct.unpack_from('<I', image, 15 * 4)[0]
        cpu = self.cpu = uc.Uc(uc.UC_ARCH_ARM, uc.UC_MODE_THUMB | uc.UC_MODE_MCLASS)
        cpu.ctl_set_cpu_model(arm.UC_CPU_ARM_CORTEX_M4)
        cpu.mem_map(0, 1 << 20, uc.UC_PROT_READ | uc.UC_PROT_EXEC)
        cpu.mem_write(0, image)
        cpu.mem_map(0x1FFF0000, 256 << 10)
        cpu.mem_map(0x40000000, 1 << 20)
        cpu.mem_map(0xE000E000, 4096)
        cpu.reg_write(arm.UC_ARM_REG_SP, sp)
        cpu.mem_write(0x40048034, struct.pack('<II', 0xF0100030, 0x40182))
        self.rx = deque()
        self.tx = bytearray()
        self.trace = []
        self.idle = False
        self.paced = False
        self.ready = True
        cpu.hook_add(uc.UC_HOOK_MEM_WRITE, self.write, begin=0x40000000, end=0xE000EFFF)
        cpu.hook_add(uc.UC_HOOK_MEM_READ, self.read, begin=S1, end=DATA)

    def write(self, cpu, access, address, size, value, context):
        if address == DATA:
            if not self.ready or size != 1:
                raise AssertionError('UART write before TDRE or wrong access width')
            self.tx.append(value)
            self.ready = not self.paced
            self.idle = False
        else:
            self.trace.append((address, size, value))

    def read(self, cpu, access, address, size, value, context):
        if address == S1:
            if not self.paced and not self.rx and self.idle:
                cpu.emu_stop()
                return
            self.idle = not self.rx
            status = 0x80 if self.ready else 0
            if self.rx:
                status |= 0x20 | self.rx[0][1]
            cpu.mem_write(S1, bytes([status]))
        elif address == DATA:
            byte, _ = self.rx.popleft()
            cpu.mem_write(DATA, bytes([byte]))
            self.idle = False

    def run(self, count):
        self.cpu.emu_start(self.pc, 0, count=count)
        self.pc = self.cpu.reg_read(arm.UC_ARM_REG_PC) | 1

    def feed(self, data, fault=None):
        self.rx.extend((byte, (fault or {}).get(i, 0)) for i, byte in enumerate(data))
        self.idle = False
        self.run(20_000 + 2500 * len(data))
        if self.rx or not self.idle:
            raise AssertionError(f'firmware stalled at {self.pc:#x}')
        output = bytes(self.tx)
        self.tx.clear()
        return output

    def advance_tick(self):
        # Invoke the image's SysTick vector, restoring interrupted CPU state.
        saved = self.cpu.context_save()
        self.cpu.reg_write(arm.UC_ARM_REG_LR, 0xF0001)
        self.cpu.emu_start(self.tick, 0xF0000, count=100)
        if self.cpu.reg_read(arm.UC_ARM_REG_PC) != 0xF0000:
            raise AssertionError('SysTick did not return')
        self.cpu.context_restore(saved)


def reference(seq, msg):
    encoder = common.MAVLink(None, srcSystem=SYSTEM_ID, srcComponent=COMPONENT_ID)
    encoder.seq = seq & 255
    return msg.pack(encoder)


def heartbeat(seq):
    return reference(seq, common.MAVLink_heartbeat_message(18, 8, 0, 0, 4, 3))


def pressure(seq, ms, pa, temp):
    return heartbeat(seq) + reference(seq + 1, common.MAVLink_scaled_pressure_message(
        ms, pa / 100, 0, temp))


def check_serial(elf):
    board = Board(elf)
    if board.feed(b'') or board.trace != STARTUP:
        raise AssertionError(board.trace)
    generator = random.Random(6412)
    cases = [(1, -32768), (999999, 32767), (100000, 0)]
    cases.extend((generator.randint(1, 999999), generator.randint(-32768, 32767))
                 for _ in range(1024))
    for i, (pa, temp) in enumerate(cases):
        actual = board.feed(f'{pa} {temp}\r\n'.encode())
        if actual != pressure(i * 2, 0, pa, temp):
            raise AssertionError((i, pa, temp, actual.hex()))
    for bad in (b'0 10', b'1 32768', b'2 -32769', b'1000000 1', b'1 2x', b'1 2\x003', b'0' * 40 + b'1 2'):
        if board.feed(bad + b'\n'):
            raise AssertionError(bad)
    for flag in (1, 2, 4, 8):  # parity, framing, noise, overrun
        if board.feed(b'101325 20\n', {2: flag}):
            raise AssertionError(f'accepted UART fault {flag}')
    board.cpu.mem_write(board.clock, struct.pack('<I', 0xFFFFFFFE))
    for i, ms in enumerate((0xFFFFFFFF, 0, 1)):
        board.advance_tick()
        if board.feed(b'101325 -432\n') != pressure(2 * (len(cases) + i), ms, 101325, -432):
            raise AssertionError(f'bad recovery or timestamp at {ms}')
    print(f'{elf}: startup trace, {len(cases)} pressure pairs, faults and both rollovers passed')


def check_pacing(elf):
    # One UART character per 10 baud periods (8N1). Give the CPU an instruction
    # budget per slot, not a claim of cycle accuracy. TDRE stays low between slots.
    board = Board(elf)
    board.feed(b'')
    board.paced = True
    budget = round(CORE_HZ * 10 / 115200)
    for i, byte in enumerate(b'101325 -432\n'):
        board.rx.append((byte, 0))
        board.run(budget)
        if board.rx:
            raise AssertionError(f'failed to service character {i}')
    expected = pressure(0, 0, 101325, -432)
    for _ in range(len(expected)):
        board.ready = True
        board.run(budget)
    if board.tx != expected:
        raise AssertionError(board.tx.hex())
    print(f'{elf}: 115200 baud 8N1 slot simulation passed')


def check_sensor(elf):
    board = Board(elf)
    sensor = Sensor(board.cpu)

    def wake(ms, expected=b''):
        # Skip idle time between WFI instructions, not the sensor transfers.
        board.cpu.mem_write(board.clock, struct.pack('<I', ms))
        # Single-step both builds: Unicorn 2.1.4's block execution skipped
        # a volatile I2C read after a conditional store in the GCC burst loop.
        for _ in range(100_000):
            board.run(1)
            if board.cpu.mem_read((board.pc & ~1) - 2, 2) == b'\x30\xbf':  # WFI
                break
        else:
            raise AssertionError(f'no bounded return to WFI at {board.pc:#x}')
        if board.tx != expected or sensor.status & 0x20 or sensor.pending is not None:
            raise AssertionError((ms, board.tx.hex(), expected.hex(), sensor.status))
        board.tx.clear()

    wake(0)
    if board.trace != STARTUP:
        raise AssertionError(board.trace)
    sensor.registers[0x0D] = 0  # unrelated device at the same address
    wake(5)
    sensor.registers[0x0D] = 0xC7
    sensor.fault = 'nack'
    wake(1005)
    sensor.fault = 'stall'
    wake(2005)
    if sensor.writes:
        raise AssertionError('configured sensor before valid WHO_AM_I')
    sensor.fault = None
    wake(3005)
    for write in [(0x40048038, 4, 0x42D82), (0x40048034, 4, 0xF0100470),
                  (0x4004B034, 4, 0x100),
                  (0x4004D060, 4, 0x520), (0x4004D064, 4, 0x520),
                  (0x40066001, 1, 0x22)]:
        if write not in board.trace:
            raise AssertionError(f'missing I2C setup: {write}')
    if sensor.writes != [(0x2A, 0), (0x0E, 0), (0x5B, 3), (0x5C, 0x20),
                         (0x2C, 0), (0x2D, 1), (0x2E, 0), (0x2A, 0x21)]:
        raise AssertionError(sensor.writes)
    # INT2 inactive: no I2C polling while the magnetic front-end may be active.
    board.cpu.mem_write(0x400FF090, struct.pack('<I', 1 << 13))
    before = len(board.trace)
    wake(3006)
    if len(board.trace) != before:
        raise AssertionError('accessed peripherals before DRDY')
    board.cpu.mem_write(0x400FF090, bytes(4))
    sensor.sample((4096, -2048, 1024), (-321, 654, -1000))
    imu = common.MAVLink_scaled_imu_message(4005, 1000, -500, 250, 0, 0, 0, -321, 654, -1000)
    wake(4005, heartbeat(0) + reference(1, imu))
    wake(4045)  # a new sample, but not yet time to transmit again
    sensor.registers[0x32] = 0  # no fresh magnetometer data: don't send stale axes
    wake(5005)
    sensor.registers[0x32] = 8
    wake(6005)
    sensor.sample((-4096, 0, 2048), (32767, 0, -32768))
    imu = common.MAVLink_scaled_imu_message(7005, -1000, 0, 500, 0, 0, 0, 32767, 0, -32768)
    wake(7005, heartbeat(2) + reference(3, imu))
    print(f'{elf}: I2C trace, identity, NACK, stall, readiness, recovery and six axes passed')


if __name__ == '__main__':
    for folder in sys.argv[1:] or ['build/k64']:
        serial = Path(folder) / 'sender.elf'
        check_serial(serial)
        check_pacing(serial)
        check_sensor(Path(folder) / 'fxos.elf')
