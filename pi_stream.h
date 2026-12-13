/* Text input for the little-endian Pi sender: MESSAGE field=value ... */
#ifndef PI_STREAM_H
#define PI_STREAM_H
#include "pi_messages.h"

enum field_kind { M2_SIGNED, M2_UNSIGNED, M2_REAL, M2_CHAR, M2_VERSION };
struct field {
  const char *name;
  uint8_t offset, width, count, kind;
};
struct message {
  const char *name;
  uint32_t id;
  uint8_t extra, size, count;
  const struct field *fields;
  const uint8_t *defaults;
};
#include "pi_catalog.h"

static bool match(const char **input, const char *name, char end) {
  const char *p = *input;
  while (*name && *name == *p) {
    ++name;
    ++p;
  }
  if (*name || (*p != end && !(end == ' ' && !*p)))
    return false;
  *input = p + (*p != 0);
  return true;
}

static bool digit(char ch) { return ch >= '0' && ch <= '9'; }

// Parse directly into integer magnitude, including INT64_MIN and UINT64_MAX.
static bool integer(const char **text, const struct field *f, uint8_t *out) {
  const char *p = *text;
  bool negative = *p == '-';
  if (negative && f->kind == M2_UNSIGNED)
    return false;
  p += negative;
  if (!digit(*p))
    return false;
  uint64_t limit = UINT64_MAX >> (64 - 8 * f->width);
  if (f->kind == M2_SIGNED)
    limit = (limit >> 1) + negative;
  uint64_t value = 0;
  while (digit(*p)) {
    unsigned n = *p++ - '0';
    if (value > (limit - n) / 10)
      return false;
    value = value * 10 + n;
  }
  if (negative)
    value = 0 - value;
  m2_copy(out, &value, 1, f->width);
  *text = p;
  return true;
}

static bool decimal(const char **text, double *result) {
  const char *p = *text;
  bool negative = *p == '-';
  p += negative;
  if (!digit(*p))
    return false;
  double value = 0, scale = 1;
  while (digit(*p))
    value = value * 10 + (*p++ - '0');
  if (*p == '.') {
    ++p;
    if (!digit(*p))
      return false;
    while (digit(*p)) {
      value = value * 10 + (*p++ - '0');
      scale *= 10;
    }
  }
  value /= scale;
  if (!__builtin_isfinite(value))
    return false;
  *result = negative ? -value : value;
  *text = p;
  return true;
}

static bool field_value(const char **text, const struct field *f,
                        uint8_t *out) {
  if (f->kind == M2_CHAR) {
    const char *p = *text;
    if (*p++ != '"')
      return false;
    unsigned n = 0;
    while (*p && *p != '"' && n < f->count)
      out[n++] = *p++;
    if (*p != '"')
      return false;
    while (n < f->count)
      out[n++] = 0;
    *text = p + 1;
    return true;
  }
  for (unsigned i = 0; i < f->count; ++i, out += f->width) {
    if (i) {
      if (**text != ',')
        return false;
      ++*text;
    }
    if (f->kind == M2_REAL) {
      double d;
      const char *p = *text;
      // NaN is a wire sentinel, never a valid IIO sensor reading.
      if ((p[0] == 'N' || p[0] == 'n') && (p[1] == 'a' || p[1] == 'A') &&
          (p[2] == 'N' || p[2] == 'n')) {
        d = __builtin_nan("");
        *text += 3;
      } else if (!decimal(text, &d))
        return false;
      if (f->width == 4) {
        if (d > __FLT_MAX__ || d < -__FLT_MAX__)
          return false;
        float v = (float)d;
        m2_copy(out, &v, 1, 4);
      } else
        m2_copy(out, &d, 1, 8);
    } else if (!integer(text, f, out))
      return false;
  }
  return true;
}

static size_t encode_line(const char *line, uint8_t *frame, uint8_t seq,
                          uint8_t sys, uint8_t comp) {
  const struct message *msg = NULL;
  for (size_t i = 0; i < sizeof m2_messages / sizeof *m2_messages; ++i) {
    if (match(&line, m2_messages[i].name, ' ')) {
      msg = &m2_messages[i];
      break;
    }
  }
  if (!msg)
    return 0;
  uint8_t *payload = frame + 10;
  for (unsigned i = 0; i < msg->size; ++i)
    payload[i] = msg->defaults ? msg->defaults[i] : 0;
  uint8_t seen[32] = {0};
  while (*line) {
    if (*line == ' ') {
      ++line;
      continue;
    }
    unsigned i = 0;
    while (i < msg->count && !match(&line, msg->fields[i].name, '='))
      ++i;
    if (i == msg->count || (seen[i / 8] & (1u << (i % 8))))
      return 0;
    seen[i / 8] |= 1u << (i % 8);
    const struct field *f = &msg->fields[i];
    if (f->kind == M2_VERSION || !field_value(&line, f, payload + f->offset))
      return 0;
    if (*line && *line != ' ')
      return 0;
  }
  return m2_finish(frame, msg->size, msg->id, msg->extra, seq, sys, comp);
}
#endif
