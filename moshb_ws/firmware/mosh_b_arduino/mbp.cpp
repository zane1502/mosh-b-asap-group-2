#include <avr/pgmspace.h>
#include "mbp.h"

// ---- writing

void LineWriter::begin(char type)
{
  len_ = 0;
  put('$');
  put(type);
}

void LineWriter::addInt(long v)
{
  char tmp[12];
  ltoa(v, tmp, 10);
  put(',');
  for (char *p = tmp; *p; p++) put(*p);
}

void LineWriter::addUInt(unsigned long v)
{
  char tmp[12];
  ultoa(v, tmp, 10);
  put(',');
  for (char *p = tmp; *p; p++) put(*p);
}

void LineWriter::addChar(char c)
{
  put(',');
  put(c);
}

void LineWriter::send()
{
  uint8_t x = 0;
  for (uint8_t i = 1; i < len_; i++) x ^= (uint8_t)buf_[i];   // everything between '$' and '*'
  static const char HEX_DIGITS[] = "0123456789ABCDEF";
  buf_[len_++] = '*';
  buf_[len_++] = HEX_DIGITS[x >> 4];
  buf_[len_++] = HEX_DIGITS[x & 0x0f];
  buf_[len_++] = '\n';
  Serial.write((const uint8_t *)buf_, len_);
}

// ---- parsing

struct TypeSpec { char type; uint8_t n; long lo[MBP_MAX_FIELDS]; long hi[MBP_MAX_FIELDS]; };

// Commands the Nano accepts (PC -> Nano).
static const long I32MIN = -2147483647L - 1, I32MAX = 2147483647L;
static const TypeSpec SPECS[] PROGMEM = {
  {'M', 3, {0, I32MIN, I32MIN}, {65535, I32MAX, I32MAX}},
  {'O', 3, {0, -255, -255}, {65535, 255, 255}},
  {'P', 7, {0, I32MIN, I32MIN, I32MIN, I32MIN, I32MIN, 0}, {2, I32MAX, I32MAX, I32MAX, I32MAX, I32MAX, 255}},
  {'G', 1, {0}, {1}},
  {'T', 1, {0}, {1}},
  {'R', 0, {}, {}},
  {'H', 0, {}, {}},
  {'X', 0, {}, {}},
  {'W', 0, {}, {}},
};

static int8_t hexVal(char c)
{
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

// Strict decimal: optional '-', at least one digit, nothing else.
static bool parseNumber(const char *&p, const char *end, long &out)
{
  bool neg = false;
  if (p < end && *p == '-') { neg = true; p++; }
  if (p >= end || *p < '0' || *p > '9') return false;
  int64_t v = 0;                         // 64-bit so overflow of a long can be detected
  while (p < end && *p >= '0' && *p <= '9') {
    v = v * 10 + (*p - '0');
    if (v > 2147483648LL) return false;
    p++;
  }
  if (neg) v = -v;
  if (v > 2147483647LL) return false;
  out = (long)v;
  return true;
}

bool mbpParse(const char *line, uint8_t len, MbpMsg &msg)
{
  if (len < 5 || line[0] != '$') return false;                 // shortest: $H*48
  if (line[len - 3] != '*') return false;
  const int8_t h = hexVal(line[len - 2]), l = hexVal(line[len - 1]);
  if (h < 0 || l < 0) return false;
  uint8_t x = 0;
  for (uint8_t i = 1; i < len - 3; i++) x ^= (uint8_t)line[i];
  if (x != (uint8_t)((h << 4) | l)) return false;

  TypeSpec specBuf;
  const TypeSpec *spec = nullptr;
  for (uint8_t i = 0; i < sizeof(SPECS) / sizeof(SPECS[0]); i++) {
    if ((char)pgm_read_byte(&SPECS[i].type) == line[1]) {
      memcpy_P(&specBuf, &SPECS[i], sizeof(TypeSpec));
      spec = &specBuf;
      break;
    }
  }
  if (!spec) return false;
  msg.type = line[1];
  msg.n = 0;

  const char *p = line + 2;
  const char *end = line + len - 3;                            // the '*'
  while (p < end) {
    if (*p != ',' || msg.n >= spec->n) return false;
    p++;
    long v;
    if (!parseNumber(p, end, v)) return false;
    if (v < spec->lo[msg.n] || v > spec->hi[msg.n]) return false;
    msg.f[msg.n++] = v;
  }
  return msg.n == spec->n;
}
