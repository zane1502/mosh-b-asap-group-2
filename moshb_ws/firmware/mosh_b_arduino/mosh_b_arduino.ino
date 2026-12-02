// MoSH-B firmware v2: two-wheel speed control on an Arduino Nano + L298N, talking MBP v1 to ROS 2.

#include "config.h"
#include "encoders.h"
#include "motors.h"
#include "wheel.h"
#include "gains_store.h"
#include "mbp.h"

// Flag bits in $S
#define F_ENABLED   1
#define F_WATCHDOG  2
#define F_BOOT      4
#define F_RXERR     8
#define F_SAT      16

static const unsigned long FRAME_US = 1000000UL / PID_RATE;

static Wheel wl, wr;
static WheelMode mode = MODE_IDLE;
static int openPwmL = 0, openPwmR = 0;

static bool streaming = false;      // $S lines on (after $H)
static bool tuning = false;         // $D lines on (after $T,1)
static bool bootFlag = true;        // no valid $M/$O since power-up or reset
static bool watchdogTripped = false;
static bool rxErr = false;          // a command line was rejected since the last $S
static uint16_t frameSeq = 0;
static uint16_t ackSeq = 0;
static unsigned long lastCmdMs = 0;
static unsigned long cmdTimeoutMs = WATCHDOG_MS;
static unsigned long lastFrameUs = 0;
static unsigned long sampleUs = 0;
static bool gainsFromEeprom = false;

static LineWriter out;

// ---- helpers

static void stopAll()
{
  mode = MODE_IDLE;
  wheelSetTarget(wl, 0);
  wheelSetTarget(wr, 0);
  openPwmL = openPwmR = 0;
  wheelResetState(wl);
  wheelResetState(wr);
  stopMotors();
}

static void feedWatchdog(unsigned long timeoutMs)
{
  lastCmdMs = millis();
  cmdTimeoutMs = timeoutMs;
  watchdogTripped = false;
}

static void setTargets(float l, float r)   // rad/s
{
  l = constrain(l, -MAX_TARGET_RAD_S, MAX_TARGET_RAD_S);
  r = constrain(r, -MAX_TARGET_RAD_S, MAX_TARGET_RAD_S);
  if (mode != MODE_PID) {               // starting from stop or open loop: clean controller state
    wheelResetState(wl);
    wheelResetState(wr);
  }
  wheelSetTarget(wl, l);
  wheelSetTarget(wr, r);
  if (l == 0 && r == 0 && mode != MODE_PID) mode = MODE_IDLE;
  else if (l != 0 || r != 0) mode = MODE_PID;
}

static void sendGains(uint8_t side)
{
  const Gains &g = (side == LEFT) ? wl.g : wr.g;
  out.begin('K');
  out.addUInt(side);
  out.addInt(lround(g.kp * 1000));
  out.addInt(lround(g.ki * 1000));
  out.addInt(lround(g.kd * 1000));
  out.addInt(lround(g.kff * 1000));
  out.addInt(lround(g.kff2 * 1000));
  out.addInt(g.minPwm);
  out.send();
}

static void sendAck(char what, uint8_t arg)
{
  out.begin('A');
  out.addChar(what);
  out.addUInt(arg);
  out.send();
}

// ---- MBP commands

static void runMbp(const char *line, uint8_t len)
{
  MbpMsg m;
  if (!mbpParse(line, len, m)) { rxErr = true; return; }
  switch (m.type) {
    case 'H':
      streaming = true;
      out.begin('I');
      out.addUInt(PROTO_VERSION);
      out.addUInt(LEFT_ENC_CPR);
      out.addUInt(RIGHT_ENC_CPR);
      out.addUInt(PID_RATE);
      out.send();
      break;
    case 'X':
      streaming = false;
      tuning = false;
      break;
    case 'M':
      setTargets(m.f[1] / 1000.0f, m.f[2] / 1000.0f);
      ackSeq = (uint16_t)m.f[0];
      bootFlag = false;
      feedWatchdog(WATCHDOG_MS);
      break;
    case 'O':
      if (mode != MODE_OPEN) { wheelResetState(wl); wheelResetState(wr); }
      wheelSetTarget(wl, 0);
      wheelSetTarget(wr, 0);
      openPwmL = m.f[1];
      openPwmR = m.f[2];
      mode = (openPwmL == 0 && openPwmR == 0) ? MODE_IDLE : MODE_OPEN;
      ackSeq = (uint16_t)m.f[0];
      bootFlag = false;
      feedWatchdog(WATCHDOG_MS);
      break;
    case 'P': {
      Gains g = {m.f[1] / 1000.0f, m.f[2] / 1000.0f, m.f[3] / 1000.0f, m.f[4] / 1000.0f, m.f[5] / 1000.0f,
                 (int16_t)m.f[6]};
      if (m.f[0] == 0 || m.f[0] == 2) wl.g = g;
      if (m.f[0] == 1 || m.f[0] == 2) wr.g = g;
      sendAck('P', (uint8_t)m.f[0]);
      break;
    }
    case 'G':
      sendGains((uint8_t)m.f[0]);
      break;
    case 'W':
      saveGains(wl.g, wr.g);
      sendAck('W', 0);
      break;
    case 'R':
      resetEncoders();
      wl.enc = wr.enc = 0;
      stopAll();
      sendAck('R', 0);
      break;
    case 'T':
      tuning = m.f[0] != 0;
      break;
  }
}

// ---- legacy terminal commands

static void printHelp()
{
  Serial.println(F("MoSH-B firmware v2 (MBP v1). Legacy commands (CR or LF):"));
  Serial.println(F("  b            baud rate          e          encoder counts L R"));
  Serial.println(F("  r            reset counts, stop m L R      wheel speeds, rad/s (stops after 2 s)"));
  Serial.println(F("  o L R        raw PWM -255..255  q          diagnostics"));
  Serial.println(F("  g            show gains         ?          this help"));
  Serial.println(F("MBP: $H*48 starts the $S stream, $X*58 stops it."));
}

static void printGainsHuman(const char *name, const Gains &g)
{
  Serial.print(name);
  Serial.print(F(" kp ")); Serial.print(g.kp, 3);
  Serial.print(F(" ki ")); Serial.print(g.ki, 3);
  Serial.print(F(" kd ")); Serial.print(g.kd, 3);
  Serial.print(F(" kff ")); Serial.print(g.kff, 3);
  Serial.print(F(" kff2 ")); Serial.print(g.kff2, 3);
  Serial.print(F(" min_pwm ")); Serial.println(g.minPwm);
}

static void runLegacy(char *line)
{
  char *save;
  char *a1 = strtok_r(line + 1, " ", &save);
  char *a2 = a1 ? strtok_r(NULL, " ", &save) : NULL;
  switch (line[0]) {
    case 'b': Serial.println(BAUDRATE); break;
    case 'e':
      Serial.print(readEncoder(LEFT)); Serial.print(' '); Serial.println(readEncoder(RIGHT));
      break;
    case 'r':
      resetEncoders(); wl.enc = wr.enc = 0; stopAll(); Serial.println(F("OK"));
      break;
    case 'm':
      setTargets(a1 ? atof(a1) : 0, a2 ? atof(a2) : 0);
      feedWatchdog(LEGACY_STOP_MS);
      Serial.println(F("OK"));
      break;
    case 'o':
      if (mode != MODE_OPEN) { wheelResetState(wl); wheelResetState(wr); }
      wheelSetTarget(wl, 0); wheelSetTarget(wr, 0);
      openPwmL = a1 ? atoi(a1) : 0;
      openPwmR = a2 ? atoi(a2) : 0;
      mode = (openPwmL == 0 && openPwmR == 0) ? MODE_IDLE : MODE_OPEN;
      feedWatchdog(LEGACY_STOP_MS);
      Serial.println(F("OK"));
      break;
    case 'q':
      Serial.print(F("enc ")); Serial.print(wl.enc); Serial.print(' '); Serial.print(wr.enc);
      Serial.print(F(" | target rad/s ")); Serial.print(wl.target, 2); Serial.print(' '); Serial.print(wr.target, 2);
      Serial.print(F(" | speed rad/s ")); Serial.print(wl.speed, 2); Serial.print(' '); Serial.print(wr.speed, 2);
      Serial.print(F(" | pwm ")); Serial.print(wl.pwm); Serial.print(' '); Serial.print(wr.pwm);
      Serial.print(F(" | mode ")); Serial.print(mode);
      Serial.print(F(" | gains ")); Serial.println(gainsFromEeprom ? F("EEPROM") : F("defaults"));
      break;
    case 'g':
      printGainsHuman("left ", wl.g);
      printGainsHuman("right", wr.g);
      break;
    case '?': printHelp(); break;
    default: Serial.println(F("Invalid Command (? for help)")); break;
  }
}

// ---- serial input

static void pollSerial()
{
  static char line[MBP_MAX_LINE + 1];
  static uint8_t len = 0;
  static bool overflow = false;

  while (Serial.available() > 0) {
    const char c = Serial.read();
    if (c == '$') {                       // '$' always starts a new line (resync)
      line[0] = '$';
      len = 1;
      overflow = false;
      continue;
    }
    const bool mbpLine = len > 0 && line[0] == '$';
    if (c == '\n' || (c == '\r' && !mbpLine)) {
      if (overflow) {
        if (mbpLine) rxErr = true;
      } else if (len > 0) {
        line[len] = '\0';
        if (mbpLine) runMbp(line, len);
        else runLegacy(line);
      }
      len = 0;
      overflow = false;
    } else if (c == '\r') {
      // ignored inside MBP lines
    } else if (len < MBP_MAX_LINE - 1) {
      line[len++] = c;
    } else {
      overflow = true;
    }
  }
}

// ---- one control frame

static void sendState()
{
  uint8_t flags = 0;
  if (mode != MODE_IDLE) flags |= F_ENABLED;
  if (watchdogTripped) flags |= F_WATCHDOG;
  if (bootFlag) flags |= F_BOOT;
  if (rxErr) flags |= F_RXERR;
  if (wl.sat || wr.sat) flags |= F_SAT;
  rxErr = false;

  out.begin('S');
  out.addUInt(frameSeq);
  out.addUInt(sampleUs);
  out.addInt(wl.enc);
  out.addInt(wr.enc);
  out.addInt(lround(wl.speed * 1000));
  out.addInt(lround(wr.speed * 1000));
  out.addUInt(ackSeq);
  out.addUInt(flags);
  out.send();

  if (tuning) {
    out.begin('D');
    out.addUInt(frameSeq);
    out.addUInt(sampleUs);
    out.addInt(lround(wl.target * 1000));
    out.addInt(lround(wr.target * 1000));
    out.addInt(wl.pwm);
    out.addInt(wr.pwm);
    out.addInt(lround(wl.iTerm * 10));
    out.addInt(lround(wr.iTerm * 10));
    out.send();
  }
}

static void frame()
{
  sampleUs = micros();
  wheelMeasure(wl, readEncoder(LEFT));
  wheelMeasure(wr, readEncoder(RIGHT));

  if (mode != MODE_IDLE && millis() - lastCmdMs > cmdTimeoutMs) {
    stopAll();
    watchdogTripped = true;
  }

  if (mode == MODE_PID && wl.target == 0 && wr.target == 0 &&
      fabs(wl.speed) <= ACTIVE_STOP_BELOW && fabs(wr.speed) <= ACTIVE_STOP_BELOW) {
    mode = MODE_IDLE;                     // stopped: back to idle (ENABLED flag clears)
    wheelResetState(wl);
    wheelResetState(wr);
  }

  wheelControl(wl, mode, openPwmL);
  wheelControl(wr, mode, openPwmR);
  setMotor(LEFT, wl.pwm);
  setMotor(RIGHT, wr.pwm);

  if (streaming) sendState();
  frameSeq++;
}

// ---- Arduino entry points

void setup()
{
  initMotors();
  Serial.begin(BAUDRATE);
  initEncoders();
  Gains gl = {DEFAULT_KP, DEFAULT_KI, DEFAULT_KD, DEFAULT_KFF, DEFAULT_KFF2, DEFAULT_MIN_PWM};
  Gains gr = gl;
  gainsFromEeprom = loadGains(gl, gr);
  wheelInit(wl, LEFT, LEFT_ENC_CPR, gl);
  wheelInit(wr, RIGHT, RIGHT_ENC_CPR, gr);
  lastFrameUs = micros();
}

void loop()
{
  pollSerial();
  const unsigned long now = micros();
  if (now - lastFrameUs >= FRAME_US) {
    lastFrameUs += FRAME_US;
    if (now - lastFrameUs >= FRAME_US) lastFrameUs = now;   // fell behind by a whole frame: resync, do not burst
    frame();
  }
}
