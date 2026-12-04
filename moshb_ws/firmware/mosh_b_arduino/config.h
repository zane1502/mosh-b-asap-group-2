// MBP bridge firmware settings (MoSH-B firmware v2).

#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

#if !defined(__AVR_ATmega328P__)
  #error "Select Arduino Nano (or Uno): board with an ATmega328P."
#endif

// ==== PART 1: your robot

// ---- encoder counts per WHEEL revolution (4x decoding: every edge of A and B).
#define LEFT_ENC_CPR    3951        // MoSH-B, measured 1 Dec 2026: 39512 counts / 10 hand turns
#define RIGHT_ENC_CPR   3951        // MoSH-B, measured 1 Dec 2026: 39505 counts / 10 hand turns
#define CPR_MEASURED    1

// ---- stall ramp: while a commanded wheel is (nearly) still, its drive rises this fast until it moves, whatever
// the load (floor, carpet, turning on the spot). The PID then keeps the drive it found. 0 = off.
// Ported 3 Dec 2026 from the delivery UGV, where the floor turns stalled without it (values from that robot).
#define STALL_RAMP_PWM_S  200

#define LEFT_MOTOR_INVERT   0       // MoSH-B checked 1 Dec 2026: +PWM rolls forward, counts go up
#define RIGHT_MOTOR_INVERT  0
#define LEFT_ENC_INVERT     0
#define RIGHT_ENC_INVERT    0

// ---- L298N inputs (ENA/ENB jumpers fitted; PWM goes on the IN pins).
#define LEFT_MOTOR_FORWARD    10    // IN1
#define LEFT_MOTOR_BACKWARD    6    // IN2
#define RIGHT_MOTOR_FORWARD    9    // IN3
#define RIGHT_MOTOR_BACKWARD   5    // IN4

// ---- encoder channels A and B.
#define LEFT_ENC_PIN_A   2
#define LEFT_ENC_PIN_B   3
#define RIGHT_ENC_PIN_A  A4
#define RIGHT_ENC_PIN_B  A5

// ---- only used by the legacy terminal monitor ('q'); ROS uses the xacro's values
#define WHEEL_RADIUS_M      0.0325f
#define WHEEL_SEPARATION_M  0.16035f

// ==== PART 2: the controller (leave alone)

#define PROTO_VERSION   1
#define BAUDRATE        115200UL    // must match baud_rate in the xacro
// The link is Serial: the hardware UART on D0 (RX) and D1 (TX).

#define PID_RATE        50          // Hz: PID loop and $S stream rate (must match pid_rate in the xacro)
#define SPEED_WINDOW    3           // frames used for the PID's speed estimate (resolution / 3, ~30 ms lag)
#define WATCHDOG_MS     300UL       // stop if no valid $M/$O for this long (MBP commands)
#define LEGACY_STOP_MS  2000UL      // stop if no legacy m/o for this long (typing in a terminal)
#define MAX_PWM         255

#define I_ZONE_FRAC   0.15f
#define I_ZONE_MIN    0.30f         // rad/s
#define I_ZONE_TIMEOUT_MS  400      // error outside the zone this long: integrate anyway (clipped)
#define I_ZONE_TIMEOUT_FRAMES (I_ZONE_TIMEOUT_MS * PID_RATE / 1000)

#define ACTIVE_STOP        1
#define ACTIVE_STOP_BELOW  0.6f

#define STALL_BELOW        0.4f      // rad/s: slower than this (and than half the target) counts as stuck

#define MAX_TARGET_RAD_S  30.0f     // commands above this are clamped

// Gains used only until autotune has saved measured ones in the EEPROM.
#define DEFAULT_KP       7.5f
#define DEFAULT_KI       70.0f
#define DEFAULT_KD       0.0f
#define DEFAULT_KFF      0.0f
#define DEFAULT_KFF2     0.0f
#define DEFAULT_MIN_PWM  70

// ==== checks (compile time)

#if !CPR_MEASURED
  #warning "LEFT/RIGHT_ENC_CPR are placeholders: run mbp_tune.py bench, paste the values, set CPR_MEASURED 1."
#endif

#define MBP_ENC_PIN_OK(p) ((p) >= 2 && (p) <= A5)
static_assert(digitalPinHasPWM(LEFT_MOTOR_FORWARD) && digitalPinHasPWM(LEFT_MOTOR_BACKWARD) &&
              digitalPinHasPWM(RIGHT_MOTOR_FORWARD) && digitalPinHasPWM(RIGHT_MOTOR_BACKWARD),
              "Motor pins must be PWM pins: 3, 5, 6, 9, 10 or 11.");
static_assert(MBP_ENC_PIN_OK(LEFT_ENC_PIN_A) && MBP_ENC_PIN_OK(LEFT_ENC_PIN_B) &&
              MBP_ENC_PIN_OK(RIGHT_ENC_PIN_A) && MBP_ENC_PIN_OK(RIGHT_ENC_PIN_B),
              "Encoder pins must be 2..13 or A0..A5 (0/1 are the USB serial, A6/A7 are analog-only).");
static_assert(LEFT_ENC_PIN_A != LEFT_ENC_PIN_B && RIGHT_ENC_PIN_A != RIGHT_ENC_PIN_B &&
              LEFT_ENC_PIN_A != RIGHT_ENC_PIN_A && LEFT_ENC_PIN_A != RIGHT_ENC_PIN_B &&
              LEFT_ENC_PIN_B != RIGHT_ENC_PIN_A && LEFT_ENC_PIN_B != RIGHT_ENC_PIN_B,
              "The four encoder pins must all be different.");
#define MBP_NOT_MOTOR(p) ((p) != LEFT_MOTOR_FORWARD && (p) != LEFT_MOTOR_BACKWARD && \
                          (p) != RIGHT_MOTOR_FORWARD && (p) != RIGHT_MOTOR_BACKWARD)
static_assert(MBP_NOT_MOTOR(LEFT_ENC_PIN_A) && MBP_NOT_MOTOR(LEFT_ENC_PIN_B) &&
              MBP_NOT_MOTOR(RIGHT_ENC_PIN_A) && MBP_NOT_MOTOR(RIGHT_ENC_PIN_B),
              "An encoder pin is also used as a motor pin.");
static_assert(LEFT_ENC_CPR > 0 && RIGHT_ENC_CPR > 0, "CPR must be positive.");

#endif
