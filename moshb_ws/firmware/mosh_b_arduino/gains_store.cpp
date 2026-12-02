#include <EEPROM.h>
#include "gains_store.h"

static const uint16_t MAGIC = 0x4D42;   // "MB"
static const uint8_t  VERSION = 2;   // 2: Gains gained kff2 (an old record is ignored)

struct Record {
  uint16_t magic;
  uint8_t version;
  Gains g[2];
  uint8_t check;    // XOR of every byte before it
};

static uint8_t xorBytes(const Record &r)
{
  const uint8_t *p = (const uint8_t *)&r;
  uint8_t c = 0;
  for (size_t i = 0; i < offsetof(Record, check); i++) c ^= p[i];
  return c;
}

bool loadGains(Gains &left, Gains &right)
{
  Record r;
  EEPROM.get(0, r);
  if (r.magic != MAGIC || r.version != VERSION || r.check != xorBytes(r)) return false;
  left = r.g[0];
  right = r.g[1];
  return true;
}

void saveGains(const Gains &left, const Gains &right)
{
  Record r;
  r.magic = MAGIC;
  r.version = VERSION;
  r.g[0] = left;
  r.g[1] = right;
  r.check = xorBytes(r);
  EEPROM.put(0, r);
}
