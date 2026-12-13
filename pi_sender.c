/* Little-endian AArch64 Linux. Only compiler-provided types and Linux syscalls.
 */
#include "pi_stream.h"

#if !defined(__aarch64__) || !defined(__linux__) || defined(__AARCH64EB__)
#error Target 64-bit little-endian Raspberry Pi OS
#endif

// At ELF entry the kernel puts argc and argv on the initial stack.
__asm__(".text\n.global _start\n_start:\n"
        "ldr x0, [sp]\nadd x1, sp, #8\nbl run\nmov x8, #93\nsvc #0\n");

enum {
  OPENAT = 56,
  CLOSE = 57,
  READ = 63,
  WRITE = 64,
  CLOCK_GETTIME = 113,
  CLOCK_NANOSLEEP = 115,
  SOCKET = 198,
  SENDTO = 206
};
enum {
  AT_FDCWD = -100,
  AF_INET = 2,
  SOCK_DGRAM = 2,
  CLOCK_BOOTTIME = 7,
  TIMER_ABSTIME = 1,
  DEFAULT_COMPONENT = 191
};

static long syscall6(long nr, long a, long b, long c, long d, long e, long f) {
  register long x0 __asm__("x0") = a;
  register long x1 __asm__("x1") = b;
  register long x2 __asm__("x2") = c;
  register long x3 __asm__("x3") = d;
  register long x4 __asm__("x4") = e;
  register long x5 __asm__("x5") = f;
  register long x8 __asm__("x8") = nr;
  __asm__ volatile("svc #0"
                   : "+r"(x0)
                   : "r"(x1), "r"(x2), "r"(x3), "r"(x4), "r"(x5), "r"(x8)
                   : "memory", "cc");
  return x0;
}

static long call(long nr, long a, long b, long c) {
  return syscall6(nr, a, b, c, 0, 0, 0);
}
#define FAIL(message)                                                          \
  do {                                                                         \
    call(WRITE, 2, (long)(message "\n"), sizeof(message));                     \
    return 1;                                                                  \
  } while (0)

struct address {
  uint16_t family;
  uint8_t port[2], ip[4], pad[8];
};
struct timepoint {
  long sec, nsec;
};

static bool octet(const char **text, uint8_t *out, char delimiter) {
  const char *p = *text;
  unsigned value = 0;
  while (*p >= '0' && *p <= '9') {
    value = value * 10 + (*p++ - '0');
    if (value > 255)
      return false;
  }
  if (p == *text || *p != delimiter)
    return false;
  *out = value;
  *text = p + 1;
  return true;
}

static bool send_frame(long sock, const struct address *dest,
                       const uint8_t *frame, size_t n) {
  return n && syscall6(SENDTO, sock, (long)frame, n, 0, (long)dest,
                       sizeof *dest) == (long)n;
}

static int stream(long sock, const struct address *dest, uint8_t system,
                  uint8_t component) {
  char chunk[1024], line[8192];
  uint8_t frame[267], seq = 0;
  size_t used = 0;
  for (;;) {
    long n = call(READ, 0, (long)chunk, sizeof chunk);
    if (n < 0)
      FAIL("stdin read failed");
    for (long i = 0; i < n || (!n && used); i++) {
      char ch = n ? chunk[i] : '\n';
      if (ch == '\n') {
        if (!used)
          continue;
        line[used] = 0;
        size_t len = encode_line(line, frame, seq, system, component);
        if (!len)
          FAIL("invalid MAVLink record");
        if (!send_frame(sock, dest, frame, len))
          FAIL("UDP send failed");
        ++seq;
        used = 0;
      } else {
        if (!ch || used == sizeof line - 1)
          FAIL("binary or oversized input");
        line[used++] = ch;
      }
    }
    if (!n)
      return 0;
  }
}

// IIO processed attributes are decimal ASCII, not raw ADC counts.
static bool sample(long directory, const char *name, double *result) {
  long fd = call(OPENAT, directory, (long)name, 0);
  if (fd < 0)
    return false;
  char data[32];
  long n = call(READ, fd, (long)data, sizeof data);
  call(CLOSE, fd, 0, 0);
  if (n <= 0 || n == (long)sizeof data)
    return false;
  if (data[n - 1] == '\n')
    --n;
  data[n] = 0;
  const char *text = data;
  return decimal(&text, result) && text == data + n;
}

int run(long argc, const char **argv) {
  if (argc != 4 && argc != 5)
    FAIL("usage: pi-sender GCS_IPV4 SYSTEM_ID IIO_DIRECTORY|- [COMPONENT_ID]");
  struct address dest = {.family = AF_INET, .port = {14550 >> 8, 14550 & 255}};
  const char *ip = argv[1], *id = argv[2];
  for (int i = 0; i < 4; i++)
    if (!octet(&ip, &dest.ip[i], i == 3 ? '\0' : '.'))
      FAIL("invalid IPv4 address");
  uint8_t system;
  if (!octet(&id, &system, '\0') || !system)
    FAIL("system ID must be 1..255");
  uint8_t component = DEFAULT_COMPONENT;
  if (argc == 5) {
    const char *value = argv[4];
    if (!octet(&value, &component, '\0') || !component)
      FAIL("component ID must be 1..255");
  }
  long sock = call(SOCKET, AF_INET, SOCK_DGRAM, 0);
  if (sock < 0)
    FAIL("cannot open UDP socket");
  if (argv[3][0] == '-' && !argv[3][1])
    return stream(sock, &dest, system, component);
  long directory = call(OPENAT, AT_FDCWD, (long)argv[3], 0);
  if (directory < 0)
    FAIL("cannot open IIO directory");

  // MAV_TYPE_ONBOARD_CONTROLLER, MAV_AUTOPILOT_INVALID, MAV_STATE_ACTIVE.
  const m2_heartbeat heartbeat = {
      .f_type = 18, .f_autopilot = 8, .f_system_status = 4};
  uint8_t frame[28], seq = 0;
  for (;;) {
    double kpa, milli;
    if (!sample(directory, "in_pressure_input", &kpa) || kpa <= 0 ||
        !sample(directory, "in_temp_input", &milli) || milli < -327680 ||
        milli > 327670)
      FAIL("invalid or unavailable IIO pressure/temperature");
    struct timepoint now;
    if (call(CLOCK_GETTIME, CLOCK_BOOTTIME, (long)&now, 0) < 0)
      FAIL("clock read failed");
    const m2_scaled_pressure pressure = {
        .f_time_boot_ms = (uint32_t)(now.sec * 1000 + now.nsec / 1000000),
        .f_press_abs = (float)(kpa * 10),
        .f_temperature = (int16_t)((milli + (milli < 0 ? -5 : 5)) / 10)};
    size_t n = m2_heartbeat_encode(frame, sizeof frame, seq++, system,
                                   component, &heartbeat);
    if (!send_frame(sock, &dest, frame, n))
      FAIL("heartbeat send failed");
    n = m2_scaled_pressure_encode(frame, sizeof frame, seq++, system, component,
                                  &pressure);
    if (!send_frame(sock, &dest, frame, n))
      FAIL("pressure send failed");
    now.sec++;
    if (call(CLOCK_NANOSLEEP, CLOCK_BOOTTIME, TIMER_ABSTIME, (long)&now) < 0)
      FAIL("clock sleep failed");
  }
}
