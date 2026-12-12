// FRDM-K64F, reset clock, no runtime. Register references: K64P144M120SF5RM
// rev 2.
#include "messages.h"

#define REG8(a) (*(volatile uint8_t *)(a))
#define REG16(a) (*(volatile uint16_t *)(a))
#define REG32(a) (*(volatile uint32_t *)(a))
#define UART0_S1 REG8(0x4006a004)
#define UART0_D REG8(0x4006a007)

// FEI at reset: nominal 32.768 kHz internal reference x 640, OUTDIV1 = 0.
enum {
  core_hz = 32768 * 640,
  baud = 115200,
  divisor = (2 * core_hz + baud / 2) / baud
};

static void uart_init(void) {
  REG32(0x40048038) |= 1u << 10; // SIM_SCGC5: PORTB
  REG32(0x40048034) |= 1u << 10; // SIM_SCGC4: UART0
  REG32(0x4004a040) = 3u << 8;   // PTB16, ALT3 RX
  REG32(0x4004a044) = 3u << 8;   // PTB17, ALT3 TX
  // Section 52.4.3: baud = core / (16 * (SBR + BRFA / 32)).
  REG8(0x4006a000) = divisor >> 13;
  REG8(0x4006a001) = (divisor >> 5) & 255;
  REG8(0x4006a00a) = divisor & 31;
  REG8(0x4006a015) = 1; // RWFIFO: assert RDRF on the first received byte
  REG8(0x4006a003) = (1u << 3) | (1u << 2); // C2: TE, RE; 8N1 at reset
}

static void transmit(const uint8_t *bytes, size_t n) {
  for (size_t i = 0; i < n; ++i) {
    while (!(UART0_S1 & (1u << 7))) {
    } // TDRE
    UART0_D = bytes[i];
  }
}

static bool number(const char **s, unsigned limit, unsigned *value) {
  const char *p = *s;
  unsigned n = 0;
  while (*p >= '0' && *p <= '9') {
    n = 10 * n + (*p++ - '0');
    if (n > limit)
      return false;
  }
  if (p == *s)
    return false;
  *s = p;
  *value = n;
  return true;
}

static volatile uint32_t milliseconds;
static void tick(void) { ++milliseconds; }

// One sample per line: whole pascals, space, signed centidegrees Celsius.
static void sample(const char *line, uint8_t *seq) {
  unsigned pa, temperature;
  if (!number(&line, 999999, &pa) || !pa || *line++ != ' ')
    return;
  bool negative = *line == '-';
  line += negative;
  if (!number(&line, negative ? 32768 : 32767, &temperature) || *line)
    return;
  const m2_heartbeat heartbeat = {
      .f_type = 18, .f_autopilot = 8, .f_system_status = 4};
  const m2_scaled_pressure pressure = {
      .f_time_boot_ms = milliseconds,
      .f_press_abs = (float)pa / 100.0f,
      .f_temperature = negative ? -(int)temperature : (int)temperature};
  uint8_t frame[28];
  transmit(frame, m2_heartbeat_encode(frame, sizeof frame, (*seq)++, 42, 191,
                                      &heartbeat));
  transmit(frame, m2_scaled_pressure_encode(frame, sizeof frame, (*seq)++, 42,
                                            191, &pressure));
}

static void run(void) __attribute__((noreturn, noinline));
static void run(void) {
  uart_init();
  milliseconds = 0;
  REG32(0xe000e014) = (core_hz + 500) / 1000 - 1; // SysTick reload
  REG32(0xe000e018) = 0;
  REG32(0xe000e010) = 7; // processor clock, interrupt, enable
  char line[24];
  size_t used = 0;
  uint8_t seq = 0;
  for (;;) {
    uint8_t status = UART0_S1;
    if (!(status & 0x2f))
      continue;          // RDRF or OR/NF/FE/PF
    uint8_t c = UART0_D; // read after S1 to clear receive flags
    if (status & 15)
      used = sizeof line;
    if (c == '\n' || c == '\r') {
      if (used && used < sizeof line) {
        line[used] = 0;
        sample(line, &seq);
      }
      used = 0;
    } else if (!c) {
      used = sizeof line;
    } else if (used < sizeof line) {
      line[used++] = c;
    }
  }
}

void reset(void) {
  // Sections 24.7.1, 24.7.8: consecutive halfword writes, then clear WDOGEN.
  REG16(0x4005200e) = 0xc520;
  REG16(0x4005200e) = 0xd928;
  REG16(0x40052000) = 0x01d2;
  REG32(0xe000ed88) |= 0xfu << 20; // Cortex-M4F CPACR: CP10/CP11
  __asm__ volatile("dsb\nisb" ::: "memory");
  run();
}

extern unsigned char stack_top;
__attribute__((section(".vectors"), used))
const uintptr_t vectors[16] = {[0] = (uintptr_t)&stack_top,
                               [1] = (uintptr_t)reset,
                               [15] = (uintptr_t)tick};
