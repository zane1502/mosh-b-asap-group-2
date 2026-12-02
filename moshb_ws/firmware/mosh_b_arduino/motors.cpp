// L298N: PWM on the IN pins, ENA/ENB jumpered high.

#include "config.h"
#include "encoders.h"
#include "motors.h"

void initMotors()
{
  const uint8_t pins[] = {LEFT_MOTOR_FORWARD, LEFT_MOTOR_BACKWARD, RIGHT_MOTOR_FORWARD, RIGHT_MOTOR_BACKWARD};
  for (uint8_t p : pins) { digitalWrite(p, LOW); pinMode(p, OUTPUT); }
  TCCR1B |= _BV(WGM12);
  TCCR2A |= _BV(WGM21);
}

void setMotor(uint8_t side, int pwm)
{
  pwm = constrain(pwm, -MAX_PWM, MAX_PWM);
  if ((side == LEFT) ? LEFT_MOTOR_INVERT : RIGHT_MOTOR_INVERT) pwm = -pwm;
  const uint8_t fwd = (side == LEFT) ? LEFT_MOTOR_FORWARD  : RIGHT_MOTOR_FORWARD;
  const uint8_t bwd = (side == LEFT) ? LEFT_MOTOR_BACKWARD : RIGHT_MOTOR_BACKWARD;
  // Write the idle pin low first, so the bridge never sees both inputs high.
  if (pwm >= 0) { analogWrite(bwd, 0); analogWrite(fwd, pwm);  }
  else          { analogWrite(fwd, 0); analogWrite(bwd, -pwm); }
}

void stopMotors()
{
  setMotor(LEFT, 0);
  setMotor(RIGHT, 0);
}
