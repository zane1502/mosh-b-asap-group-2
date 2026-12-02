// Quadrature decoding at 4x resolution: every edge of A or B is a count.

#include <util/atomic.h>
#include "config.h"
#include "encoders.h"

static volatile long counts[2] = {0, 0};

// Index = (previous AB << 2) | current AB. +1 / -1 for a valid step, 0 for no change or an invalid jump.
static const int8_t ENC_STATES[16] = {0, 1, -1, 0, -1, 0, 0, 1, 1, 0, 0, -1, 0, -1, 1, 0};

// Input register and bit mask of each encoder pin, looked up once in initEncoders().
static volatile uint8_t *inA[2], *inB[2];
static uint8_t maskA[2], maskB[2];
static uint8_t last[2];

static inline uint8_t readAB(uint8_t i)
{
  return ((*inA[i] & maskA[i]) ? 1 : 0) | ((*inB[i] & maskB[i]) ? 2 : 0);
}

static inline void update()
{
  for (uint8_t i = 0; i < 2; i++) {
    last[i] = ((last[i] << 2) | readAB(i)) & 0x0f;
    counts[i] += ENC_STATES[last[i]];
  }
}

ISR(PCINT0_vect) { update(); }                       // D8..D13
ISR(PCINT1_vect, ISR_ALIASOF(PCINT0_vect));           // A0..A5
ISR(PCINT2_vect, ISR_ALIASOF(PCINT0_vect));           // D0..D7

static void enablePin(uint8_t pin)
{
  pinMode(pin, INPUT_PULLUP);                         // most hall encoders are open-collector
  *digitalPinToPCMSK(pin) |= _BV(digitalPinToPCMSKbit(pin));
  PCICR |= _BV(digitalPinToPCICRbit(pin));
}

void initEncoders()
{
  const uint8_t a[2] = {LEFT_ENC_PIN_A, RIGHT_ENC_PIN_A};
  const uint8_t b[2] = {LEFT_ENC_PIN_B, RIGHT_ENC_PIN_B};
  for (uint8_t i = 0; i < 2; i++) {
    inA[i] = portInputRegister(digitalPinToPort(a[i]));
    inB[i] = portInputRegister(digitalPinToPort(b[i]));
    maskA[i] = digitalPinToBitMask(a[i]);
    maskB[i] = digitalPinToBitMask(b[i]);
    enablePin(a[i]);
    enablePin(b[i]);
  }
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    last[0] = readAB(0);
    last[1] = readAB(1);
  }
}

long readEncoder(uint8_t side)
{
  long v;
  // A long is 4 bytes; an interrupt between byte reads would give a torn value.
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { v = counts[side]; }
  const bool inv = (side == LEFT) ? LEFT_ENC_INVERT : RIGHT_ENC_INVERT;
  return inv ? -v : v;
}

void resetEncoders()
{
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { counts[0] = 0; counts[1] = 0; }
}
