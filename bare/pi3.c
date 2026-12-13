/* Raspberry Pi 3B (BCM2837), no OS. MMU and interrupts remain disabled. */
#include "pi_messages.h"

_Static_assert(SYSTEM_ID >= 1 && SYSTEM_ID <= 255, "invalid MAVLink system ID");
_Static_assert(COMPONENT_ID >= 1 && COMPONENT_ID <= 255,
               "invalid MAVLink component ID");
#define REG(addr) (*(volatile uint32_t *)(uintptr_t)(addr))
#define GPIO(offset) REG(0x3f200000 + (offset))
#define UART(offset) REG(0x3f201000 + (offset))
#define BSC(offset) REG(0x3f804000 + (offset))

enum { DPS310 = 0x77 };

static uint64_t ticks(void) {
  uint64_t value;
  __asm__ volatile("isb; mrs %0, cntpct_el0" : "=r"(value)::"memory");
  return value;
}

static uint64_t frequency(void) {
  uint64_t hz;
  __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(hz));
  return hz;
}

static void wait_until(uint64_t deadline) {
  while (ticks() < deadline)
    __asm__ volatile("yield");
}

static void initialize_io(void) {
  // ALT0: GPIO2/3 SDA1/SCL1, GPIO14 TXD0. Only TX is needed.
  GPIO(0) = (GPIO(0) & ~(077u << 6)) | (044u << 6);
  GPIO(4) = (GPIO(4) & ~(7u << 12)) | (4u << 12);
  __asm__ volatile("dsb sy" ::: "memory");
  UART(0x30) = 0;
  UART(0x44) = 0x7ff;
  UART(0x24) = 26; // 48 MHz / (16 * 115200) = 26 + 3/64 rounded
  UART(0x28) = 3;
  UART(0x2c) = (3u << 5) | (1u << 4); // 8N1, FIFO
  UART(0x30) = (1u << 8) | 1;
  __asm__ volatile("dsb sy" ::: "memory");
  BSC(0x14) = 2500; // 250 MHz core clock, 100 kHz bus
  BSC(0x0c) = DPS310;
}

static void transmit(const uint8_t *frame, size_t size) {
  for (size_t i = 0; i < size; ++i) {
    while (UART(0x18) & (1u << 5))
      __asm__ volatile("yield");
    UART(0) = frame[i];
  }
}

// BSC1: bounded polling; drain the receive FIFO even if DONE is already set.
static bool transfer(uint8_t *bytes, unsigned count, bool read) {
  enum {
    DONE = 2,
    TXD = 16,
    RXD = 32,
    ERROR = 0x300,
    CLEAR = 0x30,
    START = 0x8080
  };
  uint64_t deadline = ticks() + frequency() / 50;
  BSC(0) = CLEAR;
  BSC(4) = ERROR | DONE;
  BSC(8) = count;
  BSC(0) = START | read;
  unsigned pos = 0;
  while (ticks() < deadline) {
    uint32_t status = BSC(4);
    if (status & ERROR)
      break;
    if (read && pos < count && (status & RXD))
      bytes[pos++] = BSC(0x10);
    else if (status & DONE)
      return pos == count;
    else if (!read && pos < count && (status & TXD))
      BSC(0x10) = bytes[pos++];
  }
  BSC(0) = CLEAR;
  return false;
}

static bool read_regs(uint8_t reg, uint8_t *data, unsigned n) {
  return transfer(&reg, 1, false) && transfer(data, n, true);
}

static bool write_reg(uint8_t reg, uint8_t value) {
  uint8_t pair[] = {reg, value};
  return transfer(pair, 2, false);
}

static int32_t signed_bits(uint32_t value, unsigned bits) {
  uint32_t sign = 1u << (bits - 1);
  return (int32_t)(value & (sign - 1)) - (int32_t)(value & sign);
}

static uint32_t be24(const uint8_t *v) {
  return (v[0] << 16) | (v[1] << 8) | v[2];
}

struct calibration {
  int32_t c0, c1, c00, c10, c01, c11, c20, c21, c30;
};

static bool configure(struct calibration *cal) {
  uint8_t status, source, b[18];
  if (!read_regs(0x08, &status, 1) || (status & 0xc0) != 0xc0)
    return false;
  if (!read_regs(0x10, b, sizeof b) || !read_regs(0x28, &source, 1))
    return false;
  // Factory coefficients are packed, signed, big-endian 12/20/16-bit values.
  cal->c0 = signed_bits(be24(b) >> 12, 12);
  cal->c1 = signed_bits(be24(b), 12);
  cal->c00 = signed_bits(be24(b + 3) >> 4, 20);
  cal->c10 = signed_bits(be24(b + 5), 20);
  cal->c01 = signed_bits((b[8] << 8) | b[9], 16);
  cal->c11 = signed_bits((b[10] << 8) | b[11], 16);
  cal->c20 = signed_bits((b[12] << 8) | b[13], 16);
  cal->c21 = signed_bits((b[14] << 8) | b[15], 16);
  cal->c30 = signed_bits((b[16] << 8) | b[17], 16);
  // Match the temperature source used for calibration. 1x precision, 4 Hz.
  return write_reg(0x08, status & 0xf0) && write_reg(0x06, 0x20) &&
         write_reg(0x07, 0x20 | (source & 0x80)) && write_reg(0x09, 0) &&
         write_reg(0x08, (status & 0xf0) | 7);
}

static bool measure(const struct calibration *c, m2_scaled_pressure *out) {
  uint8_t status, raw[6];
  if (!read_regs(0x08, &status, 1) || (status & 0xf0) != 0xf0 ||
      !read_regs(0, raw, sizeof raw))
    return false;
  // DPS310 compensation at 1x precision; pressure polynomial returns Pa.
  double p = signed_bits(be24(raw), 24) / 524288.0;
  double t = signed_bits(be24(raw + 3), 24) / 524288.0;
  double temp = c->c0 * 0.5 + c->c1 * t;
  double pa = c->c00 + p * (c->c10 + p * (c->c20 + p * c->c30)) +
              t * (c->c01 + p * (c->c11 + p * c->c21));
  if (temp < -40 || temp > 85 || pa < 30000 || pa > 120000)
    return false;
  out->f_press_abs = (float)(pa / 100);
  out->f_temperature = (int16_t)(temp * 100 + (temp < 0 ? -0.5 : 0.5));
  return true;
}

void firmware(void) {
  const uint64_t start = ticks(), hz = frequency();
  initialize_io();
  uint8_t seq = 0, frame[28];
  struct calibration cal;
  bool configured = false;
  uint64_t deadline = start;
  for (;;) {
    m2_scaled_pressure pressure = {0};
    bool valid = configured && measure(&cal, &pressure);
    if (!valid)
      configured = configure(&cal);
    // A companion, not a flight controller. Report standby during startup,
    // critical on sensor failure; never publish stale or invented readings.
    m2_heartbeat heartbeat = {.f_type = 18,
                              .f_autopilot = 8,
                              .f_system_status = valid        ? 4
                                                 : configured ? 3
                                                              : 5};
    size_t n = m2_heartbeat_encode(frame, sizeof frame, seq++, SYSTEM_ID,
                                   COMPONENT_ID, &heartbeat);
    transmit(frame, n);
    if (valid) {
      pressure.f_time_boot_ms = (uint32_t)((ticks() - start) * 1000 / hz);
      n = m2_scaled_pressure_encode(frame, sizeof frame, seq++, SYSTEM_ID,
                                    COMPONENT_ID, &pressure);
      transmit(frame, n);
    }
    deadline += hz;
    wait_until(deadline);
  }
}
