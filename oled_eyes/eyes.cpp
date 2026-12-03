// Two animated eyes with emotions, one per SSD1306/SH1106 128x64 OLED, each set separately.
// Screen 1: SDA 21 / SCL 22. Screen 2: found automatically on any two pins of BUS1_PINS
// (currently SDA 18 / SCL 19). Both run on one I2C controller, switched between the two pin
// pairs every frame - the second controller (Wire1) did not get ACKs from screen 2.
//
// Serial commands (115200):
//   0-9  set both eyes:  0 neutral 1 happy 2 sad 3 angry 4 surprised 5 sleepy 6 suspicious 7 love
//                        8 heart eyes (beating) 9 X eyes
//   l<n> / r<n>  set only the left / right eye     a  toggle auto mode (on at boot)
//   s  swap which screen is left    f  rotate 180    i  invert colours    d  re-detect screens
#include <Arduino.h>
#include <Wire.h>

static const int BUS0_SDA = 21, BUS0_SCL = 22;
static const int BUS1_PINS[] = {18, 19, 23, 32, 33, 25, 26, 4, 5, 13, 14, 16, 17, 27};
static const uint32_t I2C_HZ = 800000;
static const int W = 128, H = 64;

static bool flipped = true, inverted = false, swapped = false, autoMode = true;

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
static void usePins(int sda, int scl, uint32_t hz) {
  if (sda == curSda && scl == curScl && hz == curHz) return;
  Wire.end();
  if (curSda >= 0) { pinMode(curSda, INPUT); pinMode(curScl, INPUT); }   // detach old pins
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
enum { SHAPE_EYE, SHAPE_HEART_PUPIL, SHAPE_BIG_HEART, SHAPE_X };
struct Expr { float top, bot, slant, smile, pupil, scale, lookY; uint8_t shape; };
enum { NEUTRAL, HAPPY, SAD, ANGRY, SURPRISED, SLEEPY, SUSPICIOUS, LOVE, HEARTS, X_EYES, NEXPR };
static const int NSPLIT = LOVE + 1;   // emotions auto mode may give each eye separately
static const char *NAMES[NEXPR] = {"neutral", "happy", "sad", "angry", "surprised", "sleepy",
                                   "suspicious", "love", "heart-eyes", "x-eyes"};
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

static void update(uint32_t now) {
  if (autoMode && now >= nextMood) {
    if (random(100) < 45) {                 // each eye its own emotion
      int l = random(NSPLIT), r = random(NSPLIT - 1);
      setMood(0, l); setMood(1, r >= l ? r + 1 : r);
    } else {
      setMood(-1, random(NEXPR));
    }
    printMood();
    nextMood = now + random(3500, 6500);
  }
  if (now >= nextGaze) {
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
    if (c >= '0' && c < '0' + NEXPR) {
      setMood(pendingEye == -2 ? -1 : pendingEye, c - '0');
      autoMode = false; pendingEye = -2;
      printMood();
      continue;
    }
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
  Serial.begin(115200);
  randomSeed(esp_random());
  Serial.println();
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
  }
  if (noleds == 0) delay(200);
  if (++frames == 150) Serial.printf("eyes: %.1f fps\n", 150000.0f / (millis() - t0));
}
