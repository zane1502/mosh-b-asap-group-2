#ifndef WHEEL_H
#define WHEEL_H

#include <Arduino.h>
#include "config.h"

struct Gains {
  float kp;       // PWM per rad/s of error
  float ki;       // PWM per rad of accumulated error (rad/s x s)
  float kd;       // PWM per rad/s^2
  float kff;      // PWM per rad/s of target
  float kff2;
  int16_t minPwm;
};

enum WheelMode { MODE_IDLE = 0, MODE_PID = 1, MODE_OPEN = 2 };

struct Wheel {
  uint8_t side;
  float radPerCount;
  Gains g;
  // measurement
  long enc;                    // counts now
  long hist[SPEED_WINDOW];     // counts of the last SPEED_WINDOW frames (a ring), for the windowed speed
  uint8_t head;
  float speed;                 // rad/s over the window: what the PID sees and what $S reports
  float prevSpeed;
  // control
  float target;                // rad/s
  float iTerm;                 // PWM
  uint8_t outZone;             // frames the error has stayed outside the integration zone
  int16_t pwm;                 // output -255..255
  bool sat;                    // output at the limit while under PID
};

void wheelInit(Wheel &w, uint8_t side, int cpr, const Gains &g);
void wheelResetState(Wheel &w);              // forget history and integral; keep gains and target
void wheelMeasure(Wheel &w, long counts);    // call once per frame
void wheelSetTarget(Wheel &w, float target); // rad/s
void wheelControl(Wheel &w, WheelMode mode, int openPwm);  // sets w.pwm (does not touch the motor)

#endif
