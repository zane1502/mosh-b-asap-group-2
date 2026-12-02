// Quadrature encoders on pin-change interrupts, 4x decoding.
#ifndef ENCODERS_H
#define ENCODERS_H

#include <Arduino.h>

enum Side { LEFT = 0, RIGHT = 1 };

void initEncoders();
long readEncoder(uint8_t side);     // forward = positive (ENC_INVERT applied)
void resetEncoders();

#endif
