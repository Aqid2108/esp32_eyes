// Two animated eyes with emotions, one per SSD1306/SH1106 128x64 OLED, each set separately.
// Screen 1: SDA 21 / SCL 22. Screen 2: found automatically on any two pins of BUS1_PINS
// (currently SDA 18 / SCL 19). Both run on one I2C controller, switched between the two pin
// pairs every frame - the second controller (Wire1) did not get ACKs from screen 2.
//
// Serial commands (115200):
//   0-9  set both eyes:  0 neutral 1 happy 2 sad 3 angry 4 surprised 5 sleepy 6 suspicious 7 love
//                        8 heart eyes (beating) 9 X eyes     e eager   w worried   z dizzy (spiral)
//   l<n> / r<n>  set only the left / right eye     a  toggle auto mode (on at boot)
//   s  swap which screen is left    f  rotate 180    i  invert colours    d  re-detect screens
//   m  print live IMU readings (to find which IMU axis is forward / sideways / up)
//
// IMU (MPU-6050): the eyes react to how the robot is accelerating:
//   speeding up forward      -> eager (wide, bright eyes)      speeding up backward -> worried
//   pushed / turning sideways-> both eyes look that way         sharp stop or bump   -> surprised
//   shaken, hard jolt, lifted-> dizzy (spinning spirals)       otherwise            -> normal auto moods
// The IMU is found at boot on whichever of the pin pairs in IMU_PAIRS answers.
#include <Arduino.h>
#include <Wire.h>

static const int BUS0_SDA = 21, BUS0_SCL = 22;
// Motor PWM pins: held LOW from boot so the motor drivers never see a floating input
// (floating inputs make the motors twitch and the noise breaks I2C). Never scanned.
static const int MOTOR_PWM_PINS[] = {17, 4, 33, 2};
static const int BUS1_PINS[] = {18, 19, 23, 32, 25, 26, 5, 13, 14, 16, 27};
static const uint32_t I2C_HZ = 800000;
static const int W = 128, H = 64;

static bool flipped = true, inverted = false, swapped = false, autoMode = true;

// ---- IMU settings ----
// Pin pairs tried at boot. The IMU is currently wired with SDA/SCL reversed relative to screen 1
// (SDA22/SCL21); if you swap its two wires it will be found on 21/22 instead, no code change.
static const int IMU_PAIRS[][2] = {{22, 21}, {21, 22}, {18, 19}};
// Which IMU axis points where on the robot: 0=X 1=Y 2=Z, sign flips the direction.
// Run 'm' in the serial monitor and push the robot to see which axis responds; adjust here.
// Measured 2026-12-04: at rest gravity is on +Z; nose-down tilt raised X (so +X points to the
// back); right follows from the IMU's right-handed axes.
static const int FWD_AXIS = 0,  FWD_SIGN = -1;     // forward = speeding up forward gives +
static const int SIDE_AXIS = 1, SIDE_SIGN = +1;    // right   = pushed to the right gives +
static const int UP_AXIS = 2;                      // vertical (gravity) axis
// Trigger levels, in g (1 g = 9.8 m/s^2). Raise them if the eyes react too easily.
static const float ACC_G = 0.15f;      // forward / backward / sideways acceleration
static const float BUMP_G = 0.70f;     // sharp stop or bump (instantaneous)
static const float LIFT_G = 0.35f;     // vertical acceleration held for ~0.1 s = lifted
static const int   SHAKE_N = 3;        // this many bumps within 1.6 s = shaken -> dizzy

struct Oled {
  int sda, scl;
  uint8_t addr;
  uint8_t fb[W * H / 8];
};
static Oled oleds[2];
static int noleds = 0;

// ---- I2C on one controller, moved between pin pairs ----
static int curSda = -1, curScl = -1;
static uint32_t curHz = 0;
// Standard I2C bus recovery: 9 clocks with SDA released, then a STOP. Frees any device left
// mid-byte (holding SDA low). Needed because screen 1 and the IMU share GPIO21/22 with
// SDA/SCL the other way round, so traffic for one looks like a garbled message to the other.
static void busRecover(int sda, int scl) {
  pinMode(sda, INPUT_PULLUP);
  pinMode(scl, OUTPUT_OPEN_DRAIN);
  for (int i = 0; i < 9; i++) {
    digitalWrite(scl, LOW); delayMicroseconds(5);
    digitalWrite(scl, HIGH); delayMicroseconds(5);
  }
  pinMode(sda, OUTPUT_OPEN_DRAIN);   // STOP: SDA low -> high while SCL is high
  digitalWrite(sda, LOW); delayMicroseconds(5);
  digitalWrite(sda, HIGH); delayMicroseconds(5);
  pinMode(sda, INPUT); pinMode(scl, INPUT);
}
static void usePins(int sda, int scl, uint32_t hz) {
  if (sda == curSda && scl == curScl && hz == curHz) return;
  Wire.end();
  if (curSda >= 0) { pinMode(curSda, INPUT); pinMode(curScl, INPUT); }   // detach old pins
  if (sda != curSda || scl != curScl) busRecover(sda, scl);
  Wire.begin(sda, scl, hz);
  Wire.setTimeOut(20);
  curSda = sda; curScl = scl; curHz = hz;
}
static bool present(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

// ---- display ----
static bool cmd(Oled &o, uint8_t c) {
  Wire.beginTransmission(o.addr); Wire.write(0x00); Wire.write(c);
  return Wire.endTransmission() == 0;
}
static void applyLook(Oled &o) {
  usePins(o.sda, o.scl, I2C_HZ);
  cmd(o, flipped ? 0xA0 : 0xA1);
  cmd(o, flipped ? 0xC0 : 0xC8);
  cmd(o, inverted ? 0xA7 : 0xA6);
}
static bool oledInit(Oled &o) {
  static const uint8_t init[] = {0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40, 0x8D, 0x14,
                                 0x20, 0x02, 0xDA, 0x12, 0x81, 0xCF, 0xD9, 0xF1, 0xDB, 0x40,
                                 0xA4, 0xAF};
  usePins(o.sda, o.scl, I2C_HZ);
  for (uint8_t c : init)
    if (!cmd(o, c)) return false;
  applyLook(o);
  return true;
}
static void flush(Oled &o) {
  usePins(o.sda, o.scl, I2C_HZ);
  for (int page = 0; page < 8; page++) {
    cmd(o, 0xB0 | page); cmd(o, 0x00); cmd(o, 0x10);
    for (int x = 0; x < W; x += 32) {
      Wire.beginTransmission(o.addr); Wire.write(0x40);
      Wire.write(&o.fb[page * W + x], 32);
      Wire.endTransmission();
    }
  }
}

static void addOleds(int sda, int scl) {
  usePins(sda, scl, 100000);
  for (uint8_t a : {0x3C, 0x3D})
    if (noleds < 2 && present(a)) {
      Oled &o = oleds[noleds];
      o.sda = sda; o.scl = scl; o.addr = a;
      if (oledInit(o)) {
        Serial.printf("eyes: screen %d at 0x%02X on SDA%d/SCL%d\n", noleds + 1, a, sda, scl);
        noleds++;
      }
      usePins(sda, scl, 100000);
    }
}

static void detect() {
  noleds = 0;
  addOleds(BUS0_SDA, BUS0_SCL);
  // The second screen's lines idle HIGH through its pull-ups: try pairs of such pins.
  Wire.end();
  if (curSda >= 0) { pinMode(curSda, INPUT); pinMode(curScl, INPUT); }
  curSda = curScl = -1;
  int up[16], nup = 0;
  for (int pin : BUS1_PINS) {
    pinMode(pin, INPUT_PULLDOWN); delay(2);
    if (digitalRead(pin)) up[nup++] = pin;
    pinMode(pin, INPUT);
  }
  bool found = false;
  for (int a = 0; a < nup && !found; a++)
    for (int b = 0; b < nup && !found; b++) {
      if (a == b) continue;
      usePins(up[a], up[b], 100000);
      if (present(0x3C) || present(0x3D)) { found = true; addOleds(up[a], up[b]); }
    }
  if (noleds == 0) Serial.println("eyes: no screen found");
  if (noleds == 1) Serial.println("eyes: one screen found, showing the left eye only");
  if (noleds == 2) Serial.println("eyes: two screens, left + right eye");
}

// ---- drawing ----
static inline void px(uint8_t *fb, int x, int y, bool on) {
  if (x < 0 || x >= W || y < 0 || y >= H) return;
  uint8_t &b = fb[(y >> 3) * W + x];
  if (on) b |= 1 << (y & 7); else b &= ~(1 << (y & 7));
}
static inline bool inEllipse(float x, float y, float cx, float cy, float rx, float ry) {
  float dx = (x - cx) / rx, dy = (y - cy) / ry;
  return dx * dx + dy * dy <= 1.0f;
}
// Fills an ellipse, optionally only where it overlaps the eye (centred, clipRx x clipRy).
static void ellipse(uint8_t *fb, float cx, float cy, float rx, float ry, bool on,
                    float clipRx = 0, float clipRy = 0) {
  for (int y = (int)(cy - ry); y <= (int)(cy + ry) + 1; y++)
    for (int x = (int)(cx - rx); x <= (int)(cx + rx) + 1; x++)
      if (inEllipse(x, y, cx, cy, rx, ry) &&
          (clipRx == 0 || inEllipse(x, y, W / 2, H / 2, clipRx, clipRy)))
        px(fb, x, y, on);
}
static void heart(uint8_t *fb, float hx, float hy, float r, bool on, float clipRx, float clipRy) {
  for (int y = (int)(hy - r * 1.3f); y <= (int)(hy + r * 1.3f); y++)
    for (int x = (int)(hx - r * 1.3f); x <= (int)(hx + r * 1.3f); x++) {
      float X = (x - hx) / r, Y = -(y - hy) / r + 0.15f;   // implicit heart, y up
      float a = X * X + Y * Y - 1;
      if (a * a * a - X * X * Y * Y * Y <= 0 && inEllipse(x, y, W / 2, H / 2, clipRx, clipRy))
        px(fb, x, y, on);
    }
}

// ---- emotions ----
// top/bot: how far the lids close (0..1); slant: + inner corner of the top lid lower (angry),
// - outer corner lower (sad); smile: bottom lid curves up in the middle (happy "^");
// pupil/scale: size factors; lookY: gaze bias down (+) / up (-); shape: what is drawn.
enum { SHAPE_EYE, SHAPE_HEART_PUPIL, SHAPE_BIG_HEART, SHAPE_X, SHAPE_SPIRAL };
struct Expr { float top, bot, slant, smile, pupil, scale, lookY; uint8_t shape; };
enum { NEUTRAL, HAPPY, SAD, ANGRY, SURPRISED, SLEEPY, SUSPICIOUS, LOVE, HEARTS, X_EYES,
       EAGER, WORRIED, DIZZY, NEXPR };
static const int NAUTO = X_EYES + 1;   // auto mode only picks the original ten; the rest come from the IMU
static const int NSPLIT = LOVE + 1;   // emotions auto mode may give each eye separately
static const char *NAMES[NEXPR] = {"neutral", "happy", "sad", "angry", "surprised", "sleepy",
                                   "suspicious", "love", "heart-eyes", "x-eyes",
                                   "eager", "worried", "dizzy"};
static const Expr EXPR[NEXPR] = {
  {0.00f, 0.00f,  0.00f, 0.00f, 1.00f, 1.00f,  0.0f, SHAPE_EYE},           // neutral
  {0.00f, 0.42f,  0.00f, 0.60f, 1.00f, 1.00f, -0.3f, SHAPE_EYE},           // happy
  {0.28f, 0.00f, -0.45f, 0.00f, 1.00f, 1.00f,  0.6f, SHAPE_EYE},           // sad
  {0.30f, 0.08f,  0.50f, 0.00f, 0.85f, 1.00f,  0.0f, SHAPE_EYE},           // angry
  {0.00f, 0.00f,  0.00f, 0.00f, 0.60f, 1.08f,  0.0f, SHAPE_EYE},           // surprised
  {0.55f, 0.12f,  0.00f, 0.00f, 1.00f, 1.00f,  0.6f, SHAPE_EYE},           // sleepy
  {0.38f, 0.30f,  0.00f, 0.00f, 0.90f, 1.00f,  0.0f, SHAPE_EYE},           // suspicious
  {0.00f, 0.00f,  0.00f, 0.00f, 1.25f, 1.00f,  0.0f, SHAPE_HEART_PUPIL},   // love
  {0.00f, 0.00f,  0.00f, 0.00f, 1.00f, 1.00f,  0.0f, SHAPE_BIG_HEART},     // heart eyes
  {0.00f, 0.00f,  0.00f, 0.00f, 1.00f, 1.00f,  0.0f, SHAPE_X},             // x eyes
  {0.00f, 0.00f, -0.10f, 0.30f, 1.15f, 1.07f, -0.3f, SHAPE_EYE},           // eager: wide, bright, looking ahead
  {0.20f, 0.04f, -0.75f, 0.00f, 0.78f, 1.00f,  0.4f, SHAPE_EYE},           // worried: brows up and in, small pupils
  {0.00f, 0.00f,  0.00f, 0.00f, 1.00f, 1.00f,  0.0f, SHAPE_SPIRAL},        // dizzy: spinning spirals
};
// shape is what is drawn now; it only changes to the target's shape while the eye is shut.
struct Eye { Expr cur; int target; float open; uint8_t shape; };
static Eye eyes[2] = {{EXPR[NEUTRAL], NEUTRAL, 1, SHAPE_EYE}, {EXPR[NEUTRAL], NEUTRAL, 1, SHAPE_EYE}};

static const float EYE_RX = 46, EYE_RY = 29;
static float gx = 0, gy = 0, tgx = 0, tgy = 0;   // shared gaze, -1..1
static float pupilR = 13, tPupilR = 13;
static uint32_t nextGaze = 0, nextBlink = 0, blinkStart = 0, nextMood = 0;
static bool blinking = false, doubleBlink = false;
static int winkEye = -1;                        // -1: both blink, 0/1: only that eye

static void printMood() {
  Serial.printf("eyes: left=%s right=%s%s\n", NAMES[eyes[0].target], NAMES[eyes[1].target],
                autoMode ? " (auto)" : "");
}
static void setMood(int eye, int e) {   // eye: 0 left, 1 right, -1 both
  if (eye != 1) eyes[0].target = e;
  if (eye != 0) eyes[1].target = e;
}

static float blinkCurve(uint32_t t) {   // close fast, open a little slower
  const float close = 70, hold = 40, open = 110;
  if (t < close) return 1 - t / close;
  if (t < close + hold) return 0;
  if (t < close + hold + open) return (t - close - hold) / open;
  return 1;
}

static float heartbeat(uint32_t now) {   // "lub-dub" every 900 ms, 0..~1
  float t = now % 900;
  float a = (t - 80) / 45, b = (t - 260) / 45;
  return expf(-a * a) + 0.7f * expf(-b * b);
}
static void bigHeart(uint8_t *fb, uint32_t now) {
  float r = 22.5f * (1 + 0.12f * heartbeat(now));
  float hx = W / 2 + gx * 10, hy = H / 2 + 1 + gy * 3;
  heart(fb, hx, hy, r, true, 1000, 1000);
  ellipse(fb, hx - r * 0.52f, hy - r * 0.6f, r * 0.17f, r * 0.11f, false);   // glint
}
static float segDist(float x, float y, float ax, float ay, float bx, float by) {
  float dx = bx - ax, dy = by - ay;
  float t = constrain(((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy), 0.0f, 1.0f);
  float ex = ax + t * dx - x, ey = ay + t * dy - y;
  return sqrtf(ex * ex + ey * ey);
}
static void xEyes(uint8_t *fb, uint32_t now) {
  const float L = 34, th = 5.5f;
  float a = 0.785f + 0.12f * sinf(now * 0.006f);   // wobble around 45 deg
  float cx = W / 2 + gx * 6, cy = H / 2;
  float c1 = cosf(a) * L, s1 = sinf(a) * L;
  for (int y = 0; y < H; y++)
    for (int x = (int)(cx - L - th); x <= (int)(cx + L + th); x++)
      if (segDist(x, y, cx - c1, cy - s1, cx + c1, cy + s1) <= th ||
          segDist(x, y, cx + s1, cy - c1, cx - s1, cy + c1) <= th)
        px(fb, x, y, true);
}

static void spiral(uint8_t *fb, int side, uint32_t now, float rx, float ry) {
  const float cx = W / 2, cy = H / 2;
  float spin = -side * now * 0.009f;          // the two eyes spin in opposite directions
  for (int y = (int)(cy - ry); y <= (int)(cy + ry) + 1; y++)
    for (int x = (int)(cx - rx); x <= (int)(cx + rx) + 1; x++) {
      float u = (x - cx) / rx, v = (y - cy) / ry, r2 = u * u + v * v;
      if (r2 > 1.0f) continue;
      float r = sqrtf(r2);
      if (r > 0.9f || sinf(atan2f(v, u) + spin + r * 9.0f) > 0.0f) px(fb, x, y, true);
    }
}

// side: -1 left eye, +1 right eye
static void drawEye(uint8_t *fb, const Eye &e, int side, uint32_t now) {
  memset(fb, 0, W * H / 8);
  const Expr &x = e.cur;
  const float cx = W / 2, cy = H / 2;
  float rx = EYE_RX * x.scale, ry = min(EYE_RY * x.scale, 31.0f);
  if (e.shape == SHAPE_BIG_HEART) {
    bigHeart(fb, now);
  } else if (e.shape == SHAPE_X) {
    xEyes(fb, now);
  } else if (e.shape == SHAPE_SPIRAL) {
    spiral(fb, side, now, rx, ry);
  } else {
    ellipse(fb, cx, cy, rx, ry, true);                            // white of the eye
    float r = pupilR * x.pupil;
    float look = constrain(gy + x.lookY, -1.0f, 1.0f);
    float conv = -side * 0.08f;                                   // slight convergence toward the nose
    float ex = cx + (gx + conv) * max(rx - r - 6, 0.0f), ey = cy + look * max(ry - r - 3, 0.0f);
    if (e.shape == SHAPE_HEART_PUPIL) {
      heart(fb, ex, ey, r * 0.95f, false, rx, ry);
    } else {
      ellipse(fb, ex, ey, r, r, false);                           // pupil
      ellipse(fb, ex - r * 0.4f, ey - r * 0.4f, 3.5f, 3.5f, true, rx, ry);  // glint
    }
  }
  // eyelids: expression shape, closed further by blinking (top lid travels more than bottom)
  float shut = 1 - e.open, innerDir = -side;
  for (int px_ = 0; px_ < W; px_++) {
    float u = constrain((px_ - cx) / rx, -1.0f, 1.0f) * innerDir;   // +1 at the inner corner
    float topY = cy - ry + 2 * ry * max(x.top, 0.62f * shut) + x.slant * ry * 0.6f * u;
    float botY = cy + ry - 2 * ry * max(x.bot, 0.38f * shut) - x.smile * ry * (1 - u * u);
    for (int y = 0; y < H; y++)
      if (y < topY || y > botY) px(fb, px_, y, false);
  }
}

// ---- IMU: reads the MPU-6050 and turns accelerations into eye reactions ----
static int imuSda = -1, imuScl = -1;
static uint8_t imuAddr = 0x68;
static bool imuOk = false, imuDebug = false;
static int imuMood = -1, imuPrio = 0, savedMood[2] = {NEUTRAL, NEUTRAL};
static uint32_t imuUntil = 0, imuGazeUntil = 0;
static float imuGazeX = 0;

static bool imuWrite(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(imuAddr); Wire.write(reg); Wire.write(v);
  return Wire.endTransmission() == 0;
}
static int lastTx = 0, lastRx = 0;   // last I2C result codes, shown if the IMU is not found
static int imuReadReg(uint8_t reg) {
  Wire.beginTransmission(imuAddr); Wire.write(reg);
  lastTx = Wire.endTransmission(true);       // plain stop, then read (no repeated start)
  if (lastTx != 0) return -1;
  lastRx = Wire.requestFrom((int)imuAddr, 1);
  if (lastRx != 1) return -1;
  return Wire.read();
}
static bool imuReadAccel(float *g) {
  usePins(imuSda, imuScl, 400000);
  Wire.beginTransmission(imuAddr); Wire.write(0x3B);
  if (Wire.endTransmission(true) != 0) return false;
  if (Wire.requestFrom((int)imuAddr, 6) != 6) return false;
  for (int k = 0; k < 3; k++) {
    int hi = Wire.read(), lo = Wire.read();
    g[k] = (int16_t)((hi << 8) | lo) / 8192.0f;      // +-4 g range
  }
  return true;
}
static void imuInit() {
  for (const auto &pr : IMU_PAIRS) {
    usePins(pr[0], pr[1], 100000);
    for (uint8_t a : {0x68, 0x69}) {
      imuAddr = a;
      int who = imuReadReg(0x75);
      if (who != 0x68 && who != 0x70 && who != 0x71 && who != 0x73) {
        Serial.printf("imu: SDA%d/SCL%d addr 0x%02X: id=%d (write result %d, read result %d)\n",
                      pr[0], pr[1], a, who, lastTx, lastRx);
        continue;
      }
      imuSda = pr[0]; imuScl = pr[1];
      bool ok = imuWrite(0x6B, 0x01);        // wake up, use the gyro PLL clock
      delay(10);
      ok = imuWrite(0x1C, 0x08) && ok;       // accelerometer +-4 g
      ok = imuWrite(0x1A, 0x03) && ok;       // low-pass filter about 44 Hz
      Serial.printf("imu: %s (id 0x%02X) at 0x%02X on SDA%d/SCL%d%s\n",
                    who == 0x68 ? "MPU-6050" : "MPU-6500/9250", who, a, imuSda, imuScl,
                    ok ? "" : "  WARNING: setup writes were not acknowledged");
      imuOk = true;
      return;
    }
  }
  Serial.println("imu: not found, eyes will not react to movement");
}
static void imuEvent(int mood, int prio, uint32_t hold, uint32_t now, const char *why) {
  if (imuMood >= 0 && now < imuUntil && prio < imuPrio) return;     // a stronger reaction is playing
  if (imuMood < 0) { savedMood[0] = eyes[0].target; savedMood[1] = eyes[1].target; }
  if (imuMood != mood) Serial.printf("imu: %s -> %s\n", why, NAMES[mood]);
  imuUntil = (prio > imuPrio || imuMood < 0) ? now + hold : max(imuUntil, now + hold);
  imuMood = mood; imuPrio = prio;
}
static void imuPoll(uint32_t now) {
  if (!imuOk) return;
  static bool have = false;
  static float base[3], sm[3] = {0, 0, 0};
  static uint32_t spk[SHAKE_N] = {0}, lastSpike = 0, lastPrint = 0;
  static int liftN = 0;
  float g[3], dyn[3];
  if (!imuReadAccel(g)) return;
  if (!have) { for (int k = 0; k < 3; k++) base[k] = g[k]; have = true; }
  for (int k = 0; k < 3; k++) {
    base[k] += (g[k] - base[k]) * 0.02f;     // slow average = gravity and tilt
    dyn[k] = g[k] - base[k];                 // what is left is real acceleration
    sm[k] += (dyn[k] - sm[k]) * 0.4f;
  }
  float fwd = sm[FWD_AXIS] * FWD_SIGN, side = sm[SIDE_AXIS] * SIDE_SIGN, up = sm[UP_AXIS];
  float mag = sqrtf(dyn[0] * dyn[0] + dyn[1] * dyn[1] + dyn[2] * dyn[2]);
  if (imuDebug && now - lastPrint > 200) {
    lastPrint = now;
    Serial.printf("imu: fwd %+5.2f  side %+5.2f  up %+5.2f  | raw x %+5.2f y %+5.2f z %+5.2f g | jolt %4.2f\n",
                  fwd, side, up, g[0], g[1], g[2], mag);
  }
  if (mag > BUMP_G && now - lastSpike > 150) {           // a sharp spike
    lastSpike = now;
    for (int i = 0; i < SHAKE_N - 1; i++) spk[i] = spk[i + 1];
    spk[SHAKE_N - 1] = now;
    if (spk[0] && now - spk[0] < 1600) imuEvent(DIZZY, 3, 3000, now, "shaken");
    else imuEvent(SURPRISED, 2, 1400, now, "sharp stop or bump");
  }
  liftN = fabsf(up) > LIFT_G ? liftN + 1 : 0;
  if (liftN >= 4) imuEvent(DIZZY, 3, 3000, now, "lifted");
  // A sideways push leaks into the forward reading (the IMU sits ~13 deg off level and the robot
  // rocks back afterwards), so for 0.5 s after one only a clearly forward-dominant, strong
  // reading counts as speeding up forward/backward.
  static uint32_t lastSide = 0;
  if (fabsf(side) > ACC_G * 0.7f) lastSide = now;
  bool sideBusy = now - lastSide < 500;
  bool fwdCounts = !sideBusy || (fabsf(fwd) > 2 * ACC_G && fabsf(fwd) > 1.5f * fabsf(side));
  if (fwdCounts && fwd > ACC_G) imuEvent(EAGER, 1, 1300, now, "speeding up forward");
  else if (fwdCounts && fwd < -ACC_G) imuEvent(WORRIED, 1, 1300, now, "speeding up backward");
  if (fabsf(side) > ACC_G) {
    float g = side > 0 ? 1.0f : -1.0f;
    if (g != imuGazeX || now >= imuGazeUntil) Serial.printf("imu: pushed %s -> look %s\n", g > 0 ? "right" : "left", g > 0 ? "right" : "left");
    imuGazeX = g; imuGazeUntil = now + 900;
  }
}

static void update(uint32_t now) {
  if (imuMood >= 0) {                        // an IMU reaction is on screen
    if (now < imuUntil) setMood(-1, imuMood);
    else {                                   // over: go back to whatever was showing
      imuMood = -1; imuPrio = 0;
      setMood(0, savedMood[0]); setMood(1, savedMood[1]);
      nextMood = now + 1200;
    }
  }
  if (autoMode && imuMood < 0 && now >= nextMood) {
    if (random(100) < 45) {                 // each eye its own emotion
      int l = random(NSPLIT), r = random(NSPLIT - 1);
      setMood(0, l); setMood(1, r >= l ? r + 1 : r);
    } else {
      setMood(-1, random(NAUTO));
    }
    printMood();
    nextMood = now + random(3500, 6500);
  }
  if (now < imuGazeUntil) {                  // pushed sideways: look that way
    tgx = imuGazeX; tgy = 0; nextGaze = now + 150;
  } else if (now >= nextGaze) {
    static const float spots[][2] = {{0, 0}, {0, 0}, {-1, 0}, {1, 0}, {-0.8f, -0.7f},
                                     {0.8f, -0.7f}, {-0.7f, 0.7f}, {0.7f, 0.7f}, {0, -0.8f}, {0, 0.6f}};
    const float *s = spots[random(sizeof(spots) / sizeof(spots[0]))];
    tgx = s[0]; tgy = s[1];
    tPupilR = random(11, 15);
    nextGaze = now + random(700, 2800);
  }
  bool reshape = eyes[0].shape != EXPR[eyes[0].target].shape ||
                 eyes[1].shape != EXPR[eyes[1].target].shape;
  if (!blinking && (now >= nextBlink || reshape)) {   // a shape change happens behind a blink
    blinking = true; blinkStart = now;
    winkEye = (!reshape && noleds == 2 && !doubleBlink && random(6) == 0) ? random(2) : -1;
  }
  if (blinking) {
    uint32_t t = now - blinkStart;
    float o = blinkCurve(winkEye >= 0 ? t / 2 : t);   // winks are slower
    for (int i = 0; i < 2; i++) {
      eyes[i].open = (winkEye < 0 || winkEye == i) ? o : 1;
      if (eyes[i].open < 0.35f) eyes[i].shape = EXPR[eyes[i].target].shape;
    }
    if (t > (winkEye >= 0 ? 440u : 220u)) {
      blinking = false;
      if (winkEye < 0 && !doubleBlink && random(5) == 0) { doubleBlink = true; nextBlink = now + 120; }
      else { doubleBlink = false; nextBlink = now + random(2000, 6000); }
    }
  }
  gx += (tgx - gx) * 0.35f;    // quick saccade-like ease
  gy += (tgy - gy) * 0.35f;
  pupilR += (tPupilR - pupilR) * 0.1f;
  for (Eye &e : eyes) {        // blend each eye toward its own expression
    const Expr &t = EXPR[e.target];
    const float k = 0.18f;
    e.cur.top += (t.top - e.cur.top) * k;
    e.cur.bot += (t.bot - e.cur.bot) * k;
    e.cur.slant += (t.slant - e.cur.slant) * k;
    e.cur.smile += (t.smile - e.cur.smile) * k;
    e.cur.pupil += (t.pupil - e.cur.pupil) * k;
    e.cur.scale += (t.scale - e.cur.scale) * k;
    e.cur.lookY += (t.lookY - e.cur.lookY) * k;
  }
}

static void handleSerial() {
  static int pendingEye = -2;   // -2: none, 0 left, 1 right
  while (Serial.available()) {
    char c = Serial.read();
    int m = (c >= '0' && c <= '9') ? c - '0' : c == 'e' ? EAGER : c == 'w' ? WORRIED : c == 'z' ? DIZZY : -1;
    if (m >= 0) {
      setMood(pendingEye == -2 ? -1 : pendingEye, m);
      autoMode = false; pendingEye = -2;
      printMood();
      continue;
    }
    if (c == 'm') { imuDebug = !imuDebug; Serial.printf("imu: debug=%d\n", imuDebug); }
    pendingEye = -2;
    if (c == 'l') pendingEye = 0;
    if (c == 'r') pendingEye = 1;
    if (c == 'a') { autoMode = !autoMode; nextMood = 0; printMood(); }
    if (c == 's') { swapped = !swapped; Serial.printf("eyes: swapped=%d\n", swapped); }
    if (c == 'f') flipped = !flipped;
    if (c == 'i') inverted = !inverted;
    if (c == 'f' || c == 'i') {
      for (int i = 0; i < noleds; i++) applyLook(oleds[i]);
      Serial.printf("eyes: flipped=%d inverted=%d\n", flipped, inverted);
    }
    if (c == 'd') detect();
  }
}

void setup() {
  for (int p : MOTOR_PWM_PINS) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  Serial.begin(115200);
  randomSeed(esp_random());
  Serial.println();
  imuInit();   // before any screen traffic on the shared GPIO21/22 wires
  detect();
  nextBlink = millis() + 1500;
}

void loop() {
  static uint32_t frames = 0, t0 = millis();
  handleSerial();
  update(millis());
  for (int i = 0; i < noleds; i++) {
    int eye = (i == 0) != swapped ? 0 : 1;     // 0 left, 1 right
    drawEye(oleds[i].fb, eyes[eye], eye == 0 ? -1 : 1, millis());
    flush(oleds[i]);
    imuPoll(millis());                         // sample the IMU between screens, about 40 times a second
  }
  if (noleds == 0) { imuPoll(millis()); delay(50); }
  if (++frames == 150) Serial.printf("eyes: %.1f fps\n", 150000.0f / (millis() - t0));
}
