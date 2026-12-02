// L298N motor driver.
#ifndef MOTORS_H
#define MOTORS_H

#include <Arduino.h>

void initMotors();
void setMotor(uint8_t side, int pwm);
void stopMotors();

#endif
