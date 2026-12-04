#include "wheel.h"

void wheelInit(Wheel &w, uint8_t side, int cpr, const Gains &g)
{
  w.side = side;
  w.radPerCount = 2.0f * PI / cpr;
  w.g = g;
  w.target = 0;
  w.enc = 0;
  wheelResetState(w);
}

void wheelResetState(Wheel &w)
{
  for (uint8_t i = 0; i < SPEED_WINDOW; i++) w.hist[i] = w.enc;
  w.head = 0;
  w.speed = 0;
  w.prevSpeed = 0;
  w.iTerm = 0;
  w.outZone = 0;
  w.pwm = 0;
  w.sat = false;
}

void wheelMeasure(Wheel &w, long counts)
{
  // Speed over the last SPEED_WINDOW frames.
  w.enc = counts;
  w.head = (w.head + 1) % SPEED_WINDOW;
  const long oldest = w.hist[w.head];
  w.hist[w.head] = counts;
  w.prevSpeed = w.speed;
  w.speed = (counts - oldest) * w.radPerCount * PID_RATE / SPEED_WINDOW;
}

void wheelSetTarget(Wheel &w, float target)
{
  if (target * w.target < 0) w.iTerm = 0;  // reversing: the old integral pushes the wrong way
  w.target = target;
}

void wheelControl(Wheel &w, WheelMode mode, int openPwm)
{
  w.sat = false;
  if (mode == MODE_OPEN) {
    w.iTerm = 0;
    w.outZone = 0;
    w.pwm = constrain(openPwm, -MAX_PWM, MAX_PWM);
    return;
  }
  if (mode == MODE_IDLE || w.target == 0) {
    // Stopped means stopped: no integral, and no PWM once the wheel is (nearly) still.
    w.iTerm = 0;
    w.outZone = 0;
    w.pwm = 0;
#if ACTIVE_STOP
    if (mode == MODE_PID && fabs(w.speed) > ACTIVE_STOP_BELOW)
      w.pwm = (int16_t)constrain(-w.g.kp * w.speed, -MAX_PWM, MAX_PWM);
#endif
    return;
  }
  const float e = w.target - w.speed;
  // Feed-forward: the PWM this speed needs in steady state, from the measured static map (mosh_b_tune identify).
  const float a = fabs(w.target);
  const float ffMag = w.g.minPwm + w.g.kff * a + w.g.kff2 * a * a;
  const float ff = (w.target > 0) ? ffMag : -ffMag;
  const float d = -w.g.kd * (w.speed - w.prevSpeed) * PID_RATE;
  const float base = ff + w.g.kp * e + d;
  // Integral separation: integrate near the target only, unless the error has stayed outside the zone
  // longer than a normal step takes (a feed-forward that is off, e.g. a low battery): then integrate it,
  // clipped to the zone.
  const float zone = max(I_ZONE_MIN, I_ZONE_FRAC * fabs(w.target));
  const bool inZone = fabs(e) <= zone;
  if (inZone) w.outZone = 0;
  else if (w.outZone < 255) w.outZone++;
  const float eI = inZone ? e : (w.outZone >= I_ZONE_TIMEOUT_FRAMES ? constrain(e, -zone, zone) : 0.0f);
  float iNew = w.iTerm + w.g.ki * eI / PID_RATE;
#if STALL_RAMP_PWM_S > 0
  // Stuck (load bigger than the feed-forward expects): raise the drive quickly until the wheel moves.
  if (fabs(w.speed) < min(STALL_BELOW, 0.5f * a))
    iNew += (w.target > 0 ? 1.0f : -1.0f) * (float)STALL_RAMP_PWM_S / PID_RATE;
#endif
  iNew = constrain(iNew, -MAX_PWM, MAX_PWM);
  float u = base + iNew;
  if ((u > MAX_PWM && e > 0) || (u < -MAX_PWM && e < 0)) {
    u = base + w.iTerm;
  } else {
    w.iTerm = iNew;
  }
  if (u > MAX_PWM || u < -MAX_PWM) w.sat = true;
  w.pwm = (int16_t)constrain(u, -MAX_PWM, MAX_PWM);
}
