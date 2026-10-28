/*
  WoodMotors - Drum Test
  ======================

  Test program for the three mounted drums: two number drums (0-9) and the
  weather drum. Everything is controlled from a web page and/or Serial Monitor.

    * live picture of each drum and the face it is assumed to show in the window
    * go to any face, jog by steps / faces / turns, spin, stop
    * homing: finds the magnet and centres on it (0 / sun at the top)
    * magnet-pass checks: every time a homed drum passes its magnet the sketch
      reports how far off the expected position it was (catches skipped steps)
    * live Hall sensor, button and LED readings
    * onboard NeoPixel shows status
    * settings page to choose which motor and Hall sensor belong to each drum,
      which way each motor turns, and the window offset - saved in flash

  Needs the "AccelStepper" library by Mike McCauley (Tools > Manage Libraries).

  1. Fill in your two Wi-Fi networks below, upload, open Serial Monitor at 115200.
     It tries network 1, then network 2.
  2. Open http://woodmotors.local/ (or the IP shown). If both fail it makes its own
     network "WoodMotors-Test" (password woodmotors): join it and open http://192.168.4.1/
  3. Turn on the 12 V supply. Type "help" in Serial Monitor for commands.

  Drum geometry
  -------------
  10 faces, 1600 steps per turn (1/8 microstepping), 160 steps per face.
  Position 0 = magnet centred under its sensor = 0 / sun at the TOP.
  The window is 90 degrees further on, so at position 0 it shows "between 2 and 3"
  (window offset 2.5 faces). "+" moves are defined as the direction that makes the
  window count UP (0 -> 1 -> 2 ..., sun -> partly cloudy -> ...). Use the
  Reverse setting until that is true for each drum.

  NeoPixel status (highest priority first)
  ----------------------------------------
    red blinking   error (homing failed etc.) - shown on the page, short button press clears
    orange         button held
    yellow         homing
    cyan           a drum is moving
    green          idle, all drums homed
    purple         idle, at least one drum not homed (its face is only a guess)
    blue blinking  connecting to Wi-Fi (startup)

  Button: short press = home all drums (also clears an error), hold 1.5 s = stop all.

  Power: the motors are switched OFF (EN pin HIGH) half a second after every move
  finishes, so they stay cool. They switch back on automatically for the next move.

  Hard-coding later: the "Values to hard-code" box on the web page (or type
  "export" in Serial Monitor) prints a ready-to-paste block with which motor and
  sensor belong to each drum, directions and exact home/window positions, plus
  a checklist of what has been confirmed. Hand that block back to Claude.
  LED (auto mode): lights while any Hall sensor sees a magnet or the button is held.
*/

#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <AccelStepper.h>
#include <stdarg.h>

// ============================================================================
// Settings
// ============================================================================
// Tried in order. If neither connects, the board starts its own network (AP_SSID).
// Leave a name as "" to skip it.
const char* WIFI_SSID[2]     = {"YOUR_WIFI_SSID",   "BACKUP_WIFI_SSID"};
const char* WIFI_PASSWORD[2] = {"YOUR_WIFI_PASSWORD", "BACKUP_WIFI_PASSWORD"};
const uint32_t WIFI_TRY_MS   = 15000;             // time allowed for each network
const char* HOSTNAME      = "woodmotors";
const char* AP_SSID       = "WoodMotors-Test";
const char* AP_PASSWORD   = "woodmotors";

const int EN_PIN       = 33;   // shared driver enable, LOW = on
const int LED_PIN      = 26;
const int BUTTON_PIN   = 25;   // to GND, LOW = pressed
const int PIXEL_PIN    = 0;    // onboard NeoPixel
const int PIXEL_POWER  = 2;
const int STEP_PINS[3] = {12, 5, 21};
const int DIR_PINS[3]  = {27, 19, 4};
const int HALL_PINS[3] = {15, 32, 14};   // LOW = magnet

const long  STEPS_PER_REV  = 1600;            // 200 full steps x 1/8 microstepping
const int   FACES          = 10;
const long  STEPS_PER_FACE = STEPS_PER_REV / FACES;
const float DEFAULT_OFFSET = 2.5f;            // window face when the magnet is centred

const float DEFAULT_SPEED    = 600;           // steps/s
const float DEFAULT_ACCEL    = 1200;          // steps/s^2
const float MIN_SPEED        = 50;
const float MAX_SPEED        = 3000;
const float HOME_SPEED       = 300;           // homing is never faster than this
const float HOME_SEARCH_REVS = 2.2f;          // give up homing after this many turns
const long  PASS_WARN_STEPS  = 8;             // magnet pass further off than this = warning

const uint32_t HALL_DEBOUNCE_US = 1000;
const uint32_t IDLE_RELEASE_MS  = 500;        // motors switch off this long after the last move
const uint32_t LONG_PRESS_MS    = 1500;
const int      PIXEL_LEVEL      = 40;         // NeoPixel brightness 0..255

const int   WEATHER_DRUM = 2;
const char* DRUM_NAMES[3] = {"Number 1", "Number 2", "Weather"};
const char* WEATHER_NAMES[10] = {"Sun", "Partly cloudy", "Partly cloudy (night)", "Moon", "Snow",
                                 "Wind", "Fog", "Thunder", "Rain", "Cloudy"};

// ============================================================================
// Types and state
// ============================================================================
struct DrumCfg {
  uint8_t motor;    // 0..2 -> STEP_PINS / DIR_PINS
  uint8_t hall;     // 0..2 -> HALL_PINS
  bool    reverse;  // flip direction so "+" counts the window up
  float   offset;   // window face at position 0
  bool    calibrated;   // offset set with Calibrate (not just the 2.5 default)
  bool    dirOk;        // you ticked "direction checked" for this drum
};

enum Task : uint8_t { T_IDLE, T_MOVE, T_SPIN, T_HOME_SEEK, T_HOME_RETURN };
const char* TASK_NAMES[] = {"idle", "moving", "spinning", "homing: looking for magnet", "homing: centring"};

// Owned by loop() on core 1.
struct Drum {
  DrumCfg  cfg;
  Task     task = T_IDLE;
  bool     homed = false;
  bool     hallRaw = false, hallOn = false;
  uint32_t rawChangeUs = 0;
  bool     enterValid = false;
  long     enterPos = 0;
  uint32_t triggers = 0, passes = 0;
  bool     havePass = false;
  long     lastErr = 0, lastWidth = 0;
  int      targetFace = -1;
};

// Copy of the state for the web/serial side, refreshed by loop() every 50 ms.
struct DrumSnap {
  DrumCfg  cfg;
  long     pos, target;
  bool     running, homed, hall, havePass;
  uint8_t  task;
  uint32_t triggers, passes;
  long     lastErr, lastWidth;
  int      targetFace;
};
struct Snapshot {
  DrumSnap d[3];
  bool     rawHall[3];
  long     motorPos[3];
  bool     motorRun[3];
  bool     drivers;
};

enum CmdType : uint8_t { C_FACE, C_JOG, C_SPIN, C_STOP, C_STOP_ALL, C_HOME, C_ZERO, C_CALIB,
                         C_MOTOR_JOG, C_SPEED, C_ACCEL, C_CONFIG };
struct Cmd {
  CmdType type;
  int8_t  drum;     // 0..2, -1 = all (motor number for C_MOTOR_JOG)
  int32_t i;        // face / steps / direction
  float   f;        // speed / accel
  DrumCfg cfg[3];   // C_CONFIG
};

AccelStepper motors[3] = {
  AccelStepper(AccelStepper::DRIVER, STEP_PINS[0], DIR_PINS[0]),
  AccelStepper(AccelStepper::DRIVER, STEP_PINS[1], DIR_PINS[1]),
  AccelStepper(AccelStepper::DRIVER, STEP_PINS[2], DIR_PINS[2]),
};
Drum drums[3];
Snapshot snap;
portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
QueueHandle_t cmdQueue;
WebServer server(80);
Preferences prefs;

volatile float speed = DEFAULT_SPEED;
volatile float accel = DEFAULT_ACCEL;
volatile bool  forwardOnly = false;
volatile bool  cfgDirty = false;        // loop changed the drum config -> web task saves it
bool  settingsDirty = false;            // web side changed a setting -> save it
bool  driversOn = false;
bool  apMode = false;
const char* staSsid = nullptr;          // the Wi-Fi network we joined

enum LedMode : uint8_t { LED_AUTO, LED_ON, LED_OFF, LED_BLINK };
const char* LED_MODE_NAMES[] = {"auto", "on", "off", "blink"};
LedMode  ledMode = LED_AUTO;
bool     ledOn = false;
bool     buttonPressed = false;
uint32_t buttonCount = 0;
const char* pixelName = "off";
bool     watchMode = false;

char errorText[120] = "";

// ============================================================================
// Log (shared by both cores, printed to Serial by the web task)
// ============================================================================
const int LOG_LINES = 40;
struct LogLine { uint32_t ms; char text[120]; };
LogLine  logBuf[LOG_LINES];
volatile uint32_t logSeq = 0;

void logf(const char* fmt, ...) {
  char buf[120];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  portENTER_CRITICAL(&lock);
  LogLine& l = logBuf[logSeq % LOG_LINES];
  l.ms = millis();
  memcpy(l.text, buf, sizeof(buf));
  logSeq = logSeq + 1;
  portEXIT_CRITICAL(&lock);
}

void setError(const char* fmt, ...) {
  char buf[120];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  portENTER_CRITICAL(&lock);
  memcpy(errorText, buf, sizeof(buf));
  portEXIT_CRITICAL(&lock);
  logf("ERROR: %s", buf);
}

void clearError() {
  portENTER_CRITICAL(&lock);
  errorText[0] = '\0';
  portEXIT_CRITICAL(&lock);
}

bool hasError() { return errorText[0] != '\0'; }

// ============================================================================
// Drum maths
// ============================================================================
long wrapSteps(long p, long m) {
  long r = p % m;
  return r < 0 ? r + m : r;
}

// Face in the window as a number 0.0 .. 9.999 (2.5 = between 2 and 3).
float windowFace(const DrumCfg& c, long pos) {
  float w = fmodf(c.offset + (float)pos / STEPS_PER_FACE, FACES);
  return w < 0 ? w + FACES : w;
}

int nearestFace(float w) { return ((int)lroundf(w)) % FACES; }

void faceName(int drum, int face, char* out, size_t n) {
  if (drum == WEATHER_DRUM) snprintf(out, n, "%s", WEATHER_NAMES[face]);
  else snprintf(out, n, "%d", face);
}

// "7", "between 2 and 3" or "7 (+0.30)"
void describeWindow(int drum, float w, char* out, size_t n) {
  int f = nearestFace(w);
  float off = w - lroundf(w);
  char a[28], b[28];
  if (fabsf(off) < 0.08f) {
    faceName(drum, f, out, n);
  } else if (fabsf(fabsf(off) - 0.5f) < 0.08f) {
    int lo = ((int)floorf(w)) % FACES;
    faceName(drum, lo, a, sizeof(a));
    faceName(drum, (lo + 1) % FACES, b, sizeof(b));
    snprintf(out, n, "between %s and %s", a, b);
  } else {
    faceName(drum, f, a, sizeof(a));
    snprintf(out, n, "%s (%+.2f)", a, off);
  }
}

// ============================================================================
// Motion - everything here runs in loop() on core 1
// ============================================================================
AccelStepper& mot(int d) { return motors[drums[d].cfg.motor]; }

void startMove(int d, long target, float spd, Task t) {
  mot(d).setMaxSpeed(spd);
  mot(d).moveTo(target);
  drums[d].task = t;
}

// Target position that puts `face` in the window (shortest way, or forward only).
long faceTarget(int d, int face) {
  long cur = mot(d).currentPosition();
  long offsetSteps = lroundf(drums[d].cfg.offset * STEPS_PER_FACE);
  long delta = wrapSteps(face * STEPS_PER_FACE - offsetSteps - cur, STEPS_PER_REV);
  if (!forwardOnly && delta > STEPS_PER_REV / 2) delta -= STEPS_PER_REV;
  return cur + delta;
}

void stopDrum(int d) {
  mot(d).stop();   // decelerates
  if (drums[d].task != T_IDLE) drums[d].task = T_MOVE;   // homing (if any) is cancelled
  drums[d].targetFace = -1;
}

void startHome(int d) {
  Drum& dr = drums[d];
  dr.homed = false;
  dr.enterValid = false;   // need a complete magnet pass during this move
  long cur = mot(d).currentPosition();
  startMove(d, cur + lroundf(HOME_SEARCH_REVS * STEPS_PER_REV), min((float)speed, HOME_SPEED), T_HOME_SEEK);
  logf("%s: homing - turning forward to find the magnet (Hall %d)", DRUM_NAMES[d], dr.cfg.hall + 1);
}

void resetHallTracking(int d) {
  Drum& dr = drums[d];
  dr.hallRaw = dr.hallOn = digitalRead(HALL_PINS[dr.cfg.hall]) == LOW;
  dr.enterValid = false;
  dr.havePass = false;
}

void applyConfig(const DrumCfg* c) {
  for (int m = 0; m < 3; m++) motors[m].setCurrentPosition(motors[m].currentPosition());   // stop now
  for (int d = 0; d < 3; d++) {
    Drum& dr = drums[d];
    bool moved = c[d].motor != dr.cfg.motor || c[d].hall != dr.cfg.hall || c[d].reverse != dr.cfg.reverse;
    bool offsetChanged = fabsf(c[d].offset - dr.cfg.offset) > 0.001f;
    portENTER_CRITICAL(&lock);
    bool calibrated = dr.cfg.calibrated && !moved && !offsetChanged;
    dr.cfg = c[d];
    dr.cfg.calibrated = calibrated;
    portEXIT_CRITICAL(&lock);
    dr.task = T_IDLE;
    dr.targetFace = -1;
    if (moved) {
      dr.homed = false;
      resetHallTracking(d);
    }
    motors[dr.cfg.motor].setPinsInverted(dr.cfg.reverse);
    logf("%s: motor %d, Hall %d, %s, window offset %.2f%s", DRUM_NAMES[d], dr.cfg.motor + 1, dr.cfg.hall + 1,
         dr.cfg.reverse ? "reversed" : "normal", dr.cfg.offset, moved ? " - needs homing" : "");
  }
  cfgDirty = true;
}

void processCommands() {
  Cmd c;
  while (xQueueReceive(cmdQueue, &c, 0) == pdTRUE) {
    switch (c.type) {
      case C_STOP_ALL:
        for (int d = 0; d < 3; d++) stopDrum(d);
        logf("STOP all");
        continue;
      case C_SPEED:
        speed = c.f;
        for (int d = 0; d < 3; d++)
          if (drums[d].task == T_MOVE || drums[d].task == T_SPIN) mot(d).setMaxSpeed(speed);
        logf("Speed %.0f steps/s (%.2f turns/s)", (float)speed, speed / STEPS_PER_REV);
        continue;
      case C_ACCEL:
        accel = c.f;
        for (int m = 0; m < 3; m++) motors[m].setAcceleration(accel);
        logf("Acceleration %.0f steps/s^2", (float)accel);
        continue;
      case C_CONFIG:
        applyConfig(c.cfg);
        continue;
      case C_MOTOR_JOG: {
        int m = c.drum;
        motors[m].setMaxSpeed(speed);
        motors[m].move(c.i);
        for (int d = 0; d < 3; d++) if (drums[d].cfg.motor == m) drums[d].task = T_MOVE;
        logf("Motor %d (STEP %d / DIR %d): jog %+ld steps", m + 1, STEP_PINS[m], DIR_PINS[m], (long)c.i);
        continue;
      }
      default:
        break;
    }

    for (int d = 0; d < 3; d++) {
      if (c.drum >= 0 && c.drum != d) continue;
      Drum& dr = drums[d];
      long cur = mot(d).currentPosition();
      char name[28];
      switch (c.type) {
        case C_FACE: {
          long t = faceTarget(d, c.i);
          faceName(d, c.i, name, sizeof(name));
          if (t == cur) {
            logf("%s: already showing %s", DRUM_NAMES[d], name);
          } else {
            startMove(d, t, speed, T_MOVE);
            dr.targetFace = c.i;
            logf("%s: go to %s (%+ld steps)%s", DRUM_NAMES[d], name, t - cur, dr.homed ? "" : "  [not homed]");
          }
          break;
        }
        case C_JOG:
          startMove(d, cur + c.i, speed, T_MOVE);
          dr.targetFace = -1;
          logf("%s: jog %+ld steps", DRUM_NAMES[d], (long)c.i);
          break;
        case C_SPIN:
          startMove(d, cur + (c.i > 0 ? 100000000L : -100000000L), speed, T_SPIN);
          dr.targetFace = -1;
          logf("%s: spin %s", DRUM_NAMES[d], c.i > 0 ? "forward" : "backward");
          break;
        case C_STOP:
          stopDrum(d);
          logf("%s: stop", DRUM_NAMES[d]);
          break;
        case C_HOME:
          startHome(d);
          break;
        case C_ZERO:
          if (mot(d).isRunning()) {
            logf("%s: can't set zero while moving", DRUM_NAMES[d]);
          } else {
            mot(d).setCurrentPosition(0);
            dr.homed = true;
            dr.havePass = false;
            logf("%s: position set to 0 by hand (0 / sun at the top)", DRUM_NAMES[d]);
          }
          break;
        case C_CALIB: {
          float off = fmodf(c.i - (float)cur / STEPS_PER_FACE, FACES);
          if (off < 0) off += FACES;
          portENTER_CRITICAL(&lock);
          dr.cfg.offset = off;
          dr.cfg.calibrated = true;
          portEXIT_CRITICAL(&lock);
          cfgDirty = true;
          faceName(d, c.i, name, sizeof(name));
          logf("%s: calibrated - window shows %s here, offset now %.2f faces", DRUM_NAMES[d], name, off);
          break;
        }
        default:
          break;
      }
    }
  }
}

// Debounced Hall reading, magnet-pass measurement and homing.
void updateHall(int d, uint32_t nowUs) {
  Drum& dr = drums[d];
  bool raw = digitalRead(HALL_PINS[dr.cfg.hall]) == LOW;
  if (raw != dr.hallRaw) {
    dr.hallRaw = raw;
    dr.rawChangeUs = nowUs;
  }
  if (raw == dr.hallOn || nowUs - dr.rawChangeUs < HALL_DEBOUNCE_US) return;
  dr.hallOn = raw;

  long p = mot(d).currentPosition();
  if (raw) {
    dr.triggers++;
    dr.enterPos = p;
    dr.enterValid = true;
    return;
  }
  if (!dr.enterValid) return;
  dr.enterValid = false;
  long width = labs(p - dr.enterPos);
  if (width < 2) return;   // drum wasn't turning (magnet moved by hand)
  long centre = (p + dr.enterPos) / 2;
  dr.passes++;
  dr.lastWidth = width;

  if (dr.task == T_HOME_SEEK) {
    mot(d).setCurrentPosition(p - centre);   // magnet centre becomes position 0 (also stops the motor)
    startMove(d, 0, min((float)speed, HOME_SPEED), T_HOME_RETURN);
    dr.homed = true;
    dr.havePass = false;
    logf("%s: magnet found (%ld steps wide) - centring on it", DRUM_NAMES[d], width);
  } else if (dr.homed) {
    long err = wrapSteps(centre + STEPS_PER_REV / 2, STEPS_PER_REV) - STEPS_PER_REV / 2;
    dr.lastErr = err;
    dr.havePass = true;
    logf("%s: magnet pass %+ld steps from expected (width %ld)%s", DRUM_NAMES[d], err, width,
         labs(err) > PASS_WARN_STEPS ? "  <-- check for skipped steps" : "");
  }
}

void updateTasks() {
  for (int d = 0; d < 3; d++) {
    Drum& dr = drums[d];
    if (dr.task == T_IDLE || mot(d).isRunning()) continue;
    Task done = dr.task;
    dr.task = T_IDLE;
    dr.targetFace = -1;
    long pos = mot(d).currentPosition();
    char desc[48];
    describeWindow(d, windowFace(dr.cfg, pos), desc, sizeof(desc));

    switch (done) {
      case T_HOME_SEEK:
        setError("%s: no magnet within %.1f turns - check Hall %d (GPIO%d), the magnet and that motor %d turns",
                 DRUM_NAMES[d], HOME_SEARCH_REVS, dr.cfg.hall + 1, HALL_PINS[dr.cfg.hall], dr.cfg.motor + 1);
        break;
      case T_HOME_RETURN:
        logf("%s: HOMED - magnet centred (0 / sun at the top), window shows %s", DRUM_NAMES[d], desc);
        break;
      default:
        logf("%s: stopped at %ld steps, window shows %s%s", DRUM_NAMES[d], pos, desc, dr.homed ? "" : " (not homed)");
        break;
    }
  }
}

void updateDrivers(bool anyRun) {
  static uint32_t lastRunMs = 0;
  uint32_t now = millis();
  if (anyRun) lastRunMs = now;
  bool want = anyRun || now - lastRunMs < IDLE_RELEASE_MS;
  if (want == driversOn) return;
  digitalWrite(EN_PIN, want ? LOW : HIGH);
  driversOn = want;
  if (!want) logf("Motors switched off (idle)");
}

void updateSnapshot(bool force = false) {
  static uint32_t last = 0;
  uint32_t now = millis();
  if (!force && now - last < 50) return;
  last = now;
  Snapshot s;
  for (int d = 0; d < 3; d++) {
    const Drum& dr = drums[d];
    DrumSnap& o = s.d[d];
    o.cfg = dr.cfg;
    o.pos = mot(d).currentPosition();
    o.target = mot(d).targetPosition();
    o.running = mot(d).isRunning();
    o.homed = dr.homed;
    o.hall = dr.hallOn;
    o.havePass = dr.havePass;
    o.task = dr.task;
    o.triggers = dr.triggers;
    o.passes = dr.passes;
    o.lastErr = dr.lastErr;
    o.lastWidth = dr.lastWidth;
    o.targetFace = dr.targetFace;
  }
  for (int i = 0; i < 3; i++) {
    s.rawHall[i] = digitalRead(HALL_PINS[i]) == LOW;
    s.motorPos[i] = motors[i].currentPosition();
    s.motorRun[i] = motors[i].isRunning();
  }
  s.drivers = driversOn;
  portENTER_CRITICAL(&lock);
  snap = s;
  portEXIT_CRITICAL(&lock);
}

Snapshot getSnapshot() {
  Snapshot s;
  portENTER_CRITICAL(&lock);
  s = snap;
  portEXIT_CRITICAL(&lock);
  return s;
}

// ============================================================================
// Settings (flash)
// ============================================================================
bool validMapping(const DrumCfg* c) {
  for (int a = 0; a < 3; a++) {
    if (c[a].motor > 2 || c[a].hall > 2) return false;
    for (int b = a + 1; b < 3; b++)
      if (c[a].motor == c[b].motor || c[a].hall == c[b].hall) return false;
  }
  return true;
}

void loadSettings() {
  prefs.begin("drumtest", false);
  DrumCfg c[3];
  char k[4];
  for (int d = 0; d < 3; d++) {
    snprintf(k, sizeof(k), "m%d", d); c[d].motor   = prefs.getUChar(k, d);
    snprintf(k, sizeof(k), "h%d", d); c[d].hall    = prefs.getUChar(k, d);
    snprintf(k, sizeof(k), "r%d", d); c[d].reverse = prefs.getBool(k, false);
    snprintf(k, sizeof(k), "o%d", d); c[d].offset  = prefs.getFloat(k, DEFAULT_OFFSET);
    snprintf(k, sizeof(k), "c%d", d); c[d].calibrated = prefs.getBool(k, false);
    snprintf(k, sizeof(k), "v%d", d); c[d].dirOk   = prefs.getBool(k, false);
  }
  if (!validMapping(c)) {
    for (int d = 0; d < 3; d++) c[d] = {(uint8_t)d, (uint8_t)d, false, DEFAULT_OFFSET, false, false};
  }
  for (int d = 0; d < 3; d++) drums[d].cfg = c[d];
  speed       = constrain(prefs.getFloat("speed", DEFAULT_SPEED), MIN_SPEED, MAX_SPEED);
  accel       = constrain(prefs.getFloat("accel", DEFAULT_ACCEL), 100.0f, 20000.0f);
  forwardOnly = prefs.getBool("fwd", false);
  ledMode     = (LedMode)min<uint8_t>(prefs.getUChar("led", LED_AUTO), LED_BLINK);
}

void saveSettings() {
  DrumCfg c[3];
  portENTER_CRITICAL(&lock);
  for (int d = 0; d < 3; d++) c[d] = drums[d].cfg;
  portEXIT_CRITICAL(&lock);
  char k[4];
  for (int d = 0; d < 3; d++) {
    snprintf(k, sizeof(k), "m%d", d); prefs.putUChar(k, c[d].motor);
    snprintf(k, sizeof(k), "h%d", d); prefs.putUChar(k, c[d].hall);
    snprintf(k, sizeof(k), "r%d", d); prefs.putBool(k, c[d].reverse);
    snprintf(k, sizeof(k), "o%d", d); prefs.putFloat(k, c[d].offset);
    snprintf(k, sizeof(k), "c%d", d); prefs.putBool(k, c[d].calibrated);
    snprintf(k, sizeof(k), "v%d", d); prefs.putBool(k, c[d].dirOk);
  }
  prefs.putFloat("speed", speed);
  prefs.putFloat("accel", accel);
  prefs.putBool("fwd", forwardOnly);
  prefs.putUChar("led", ledMode);
  logf("Settings saved");
}

// Writing flash briefly pauses both cores, so only save while nothing is moving.
void saveIfDirty() {
  if (!cfgDirty && !settingsDirty) return;
  Snapshot s = getSnapshot();
  for (int m = 0; m < 3; m++) if (s.motorRun[m]) return;
  cfgDirty = false;
  settingsDirty = false;
  saveSettings();
}

// ============================================================================
// Values to hard-code (web page "Values to hard-code" box and Serial "export")
// ============================================================================
String buildExport() {
  Snapshot s = getSnapshot();
  bool ready = true;
  for (int d = 0; d < 3; d++) ready = ready && s.d[d].homed && s.d[d].cfg.dirOk && s.d[d].cfg.calibrated;

  String o;
  o.reserve(2600);
  char line[220];
  o += "// ===== WoodMotors drum settings (from DrumTest) =====\n";
  o += ready ? "// STATUS: READY - every check below is yes.\n"
             : "// STATUS: NOT READY - some checks below are still \"no\".\n";
  snprintf(line, sizeof(line),
           "// Geometry: %ld steps/turn (200 full steps x 1/8), %d faces, %ld steps/face.\n", STEPS_PER_REV, FACES,
           STEPS_PER_FACE);
  o += line;
  o += "// Home = centre of the magnet, found from both magnet edges while turning \"+\".\n";
  o += "// \"+\" = the direction that makes the window count up. EN pin 33 is shared (LOW = on).\n";
  o += "// Face f is centred in the window at:  home + face0Steps + f * steps/face.\n";
  o += "//\n// Checks:\n";
  for (int d = 0; d < 3; d++) {
    const DrumSnap& x = s.d[d];
    char pass[24];
    if (x.havePass) snprintf(pass, sizeof(pass), "%+ld steps", x.lastErr);
    else snprintf(pass, sizeof(pass), "none yet");
    snprintf(line, sizeof(line),
             "//   %-8s direction checked: %-3s | homed: %-3s | window calibrated: %-3s | magnet %ld steps wide | last pass %s\n",
             DRUM_NAMES[d], x.cfg.dirOk ? "yes" : "no", x.homed ? "yes" : "no", x.cfg.calibrated ? "yes" : "no",
             x.lastWidth, pass);
    o += line;
  }
  o += "\nstruct DrumConfig {\n"
       "  const char* name;\n"
       "  uint8_t stepPin, dirPin, hallPin;\n"
       "  bool    reverse;       // flip DIR so \"+\" counts the window up\n"
       "  float   windowAtHome;  // face in the window when the magnet is centred\n"
       "  long    face0Steps;    // steps from home to face 0 centred in the window\n"
       "};\n\n"
       "const DrumConfig DRUMS[3] = {\n";
  for (int d = 0; d < 3; d++) {
    const DrumCfg& c = s.d[d].cfg;
    long face0 = wrapSteps(-lroundf(c.offset * STEPS_PER_FACE) + STEPS_PER_REV / 2, STEPS_PER_REV) - STEPS_PER_REV / 2;
    char nm[16];
    snprintf(nm, sizeof(nm), "\"%s\",", DRUM_NAMES[d]);
    snprintf(line, sizeof(line), "  {%-11s %2d, %2d, %2d, %-5s, %.2ff, %5ld},   // motor %d, Hall %d\n", nm,
             STEP_PINS[c.motor], DIR_PINS[c.motor], HALL_PINS[c.hall], c.reverse ? "true" : "false", c.offset, face0,
             c.motor + 1, c.hall + 1);
    o += line;
  }
  o += "};\n";
  o += "const char* WEATHER_FACES[10] = {\"Sun\", \"Partly cloudy\", \"Partly cloudy (night)\", \"Moon\", \"Snow\",\n"
       "                                 \"Wind\", \"Fog\", \"Thunder\", \"Rain\", \"Cloudy\"};   // drum 3, face 0..9\n";
  snprintf(line, sizeof(line), "const float SPEED = %.0f;   // steps/s that worked in testing\nconst float ACCEL = %.0f;   // steps/s^2\n",
           (float)speed, (float)accel);
  o += line;
  o += "// ===== end =====\n";
  return o;
}

// ============================================================================
// Button, LED, NeoPixel (web task, core 0)
// ============================================================================
bool pushCmd(CmdType type, int drum = -1, int32_t i = 0, float f = 0) {
  Cmd c = {};
  c.type = type;
  c.drum = drum;
  c.i = i;
  c.f = f;
  return xQueueSend(cmdQueue, &c, 0) == pdTRUE;
}

bool blinkPhase(uint32_t periodMs) { return (millis() % periodMs) < periodMs / 2; }

bool anyRawHall() {
  for (int i = 0; i < 3; i++) if (digitalRead(HALL_PINS[i]) == LOW) return true;
  return false;
}

void updateButton() {
  static bool lastRaw = false, stable = false, longFired = false;
  static uint32_t changeMs = 0, pressMs = 0;
  uint32_t now = millis();
  bool raw = digitalRead(BUTTON_PIN) == LOW;
  if (raw != lastRaw) {
    lastRaw = raw;
    changeMs = now;
  }
  if (raw != stable && now - changeMs >= 30) {
    stable = raw;
    buttonPressed = stable;
    if (stable) {
      buttonCount++;
      pressMs = now;
      longFired = false;
      logf("Button pressed (#%lu)", (unsigned long)buttonCount);
    } else if (!longFired) {
      logf("Button short press: home all drums");
      clearError();
      pushCmd(C_HOME, -1);
    }
  }
  if (stable && !longFired && now - pressMs >= LONG_PRESS_MS) {
    longFired = true;
    logf("Button long press: stop all");
    pushCmd(C_STOP_ALL);
  }
}

void updateLed() {
  bool on;
  switch (ledMode) {
    case LED_ON:    on = true; break;
    case LED_OFF:   on = false; break;
    case LED_BLINK: on = blinkPhase(1000); break;
    default:        on = buttonPressed || anyRawHall(); break;
  }
  if (on != ledOn) {
    ledOn = on;
    digitalWrite(LED_PIN, on ? HIGH : LOW);
  }
}

void setPixel(const char* name, int r, int g, int b) {
  static int lr = -1, lg = -1, lb = -1;
  pixelName = name;
  if (r == lr && g == lg && b == lb) return;
  lr = r; lg = g; lb = b;
  rgbLedWrite(PIXEL_PIN, r * PIXEL_LEVEL / 255, g * PIXEL_LEVEL / 255, b * PIXEL_LEVEL / 255);
}

void updatePixel() {
  static uint32_t last = 0;
  if (millis() - last < 30) return;
  last = millis();
  Snapshot s = getSnapshot();
  bool homing = false, moving = false, allHomed = true;
  for (int d = 0; d < 3; d++) {
    if (s.d[d].task == T_HOME_SEEK || s.d[d].task == T_HOME_RETURN) homing = true;
    if (s.d[d].running) moving = true;
    if (!s.d[d].homed) allHomed = false;
  }
  if (hasError())          setPixel("red (error)", blinkPhase(500) ? 255 : 0, 0, 0);
  else if (buttonPressed)  setPixel("orange (button)", 255, 100, 0);
  else if (homing)         setPixel("yellow (homing)", 255, 200, 0);
  else if (moving)         setPixel("cyan (moving)", 0, 200, 255);
  else if (allHomed)       setPixel("green (idle, homed)", 0, 255, 0);
  else                     setPixel("purple (idle, not homed)", 140, 0, 255);
}

// ============================================================================
// Serial Monitor
// ============================================================================
void flushLogToSerial() {
  static uint32_t printed = 0;
  while (printed != logSeq) {
    if (logSeq - printed > LOG_LINES) printed = logSeq - LOG_LINES;
    LogLine l;
    portENTER_CRITICAL(&lock);
    l = logBuf[printed % LOG_LINES];
    portEXIT_CRITICAL(&lock);
    Serial.printf("[%9.3f] %s\n", l.ms / 1000.0f, l.text);
    printed++;
  }
}

void printStatus() {
  Snapshot s = getSnapshot();
  Serial.println("------------------------------------------------------------------------------");
  for (int d = 0; d < 3; d++) {
    const DrumSnap& o = s.d[d];
    char desc[48];
    describeWindow(d, windowFace(o.cfg, o.pos), desc, sizeof(desc));
    Serial.printf("%-8s | window: %-26s | %s | pos %6ld (%+.2f turns)\n", DRUM_NAMES[d], desc,
                  o.homed ? "homed    " : "NOT homed", o.pos, (float)o.pos / STEPS_PER_REV);
    Serial.printf("         | motor %d%s, Hall %d (GPIO%d) %-9s | offset %.2f | %s",
                  o.cfg.motor + 1, o.cfg.reverse ? " (rev)" : "", o.cfg.hall + 1, HALL_PINS[o.cfg.hall],
                  o.hall ? "MAGNET" : "no magnet", o.cfg.offset, TASK_NAMES[o.task]);
    if (o.havePass) Serial.printf(" | last pass %+ld steps", o.lastErr);
    Serial.println();
  }
  Serial.printf("Raw halls: 1=%s 2=%s 3=%s | button %s (%lu presses) | LED %s (%s) | NeoPixel %s\n",
                s.rawHall[0] ? "MAGNET" : "-", s.rawHall[1] ? "MAGNET" : "-", s.rawHall[2] ? "MAGNET" : "-",
                buttonPressed ? "PRESSED" : "released", (unsigned long)buttonCount, ledOn ? "on" : "off",
                LED_MODE_NAMES[ledMode], pixelName);
  Serial.printf("Speed %.0f steps/s | accel %.0f | face moves: %s | motors %s\n",
                (float)speed, (float)accel, forwardOnly ? "forward only" : "shortest way",
                s.drivers ? "ON" : "off (idle)");
  if (hasError()) Serial.printf("ERROR: %s\n", errorText);
  Serial.println("------------------------------------------------------------------------------");
}

void printWatchLine() {
  static uint32_t last = 0;
  if (!watchMode || millis() - last < 1000) return;
  last = millis();
  Snapshot s = getSnapshot();
  for (int d = 0; d < 3; d++) {
    char desc[48];
    describeWindow(d, windowFace(s.d[d].cfg, s.d[d].pos), desc, sizeof(desc));
    Serial.printf("%s: %s%s%s | ", DRUM_NAMES[d], desc, s.d[d].homed ? "" : "?", s.d[d].hall ? " [M]" : "");
  }
  Serial.printf("halls %d%d%d | btn %d\n", s.rawHall[0], s.rawHall[1], s.rawHall[2], buttonPressed);
}

void printHelp() {
  Serial.println(
    "Commands (drum = 1, 2, 3 or all; 1/2 = number drums, 3 = weather):\n"
    "  status                 full status          watch    toggle 1 s status line\n"
    "  home <drum>            find magnet          stop     stop everything\n"
    "  face <drum> <0-9>      show a face          jog <drum> <steps>   (160 = 1 face, 1600 = 1 turn)\n"
    "  spin <drum> <+|->      turn until stopped   zero <drum>          0 / sun is at the top now\n"
    "  calib <drum> <0-9>     the window shows this face exactly now (sets the offset)\n"
    "  motor <1-3> <steps>    jog a raw motor (to find out which drum it turns)\n"
    "  map <drum> <motor 1-3> <hall 1-3> <reverse 0|1>   assign motor/sensor (swaps with the other drum)\n"
    "  export                 print the values to hard-code (copy them back to Claude)\n"
    "  speed <steps/s>   accel <steps/s2>   led auto|on|off|blink   clear (error)   help");
}

int parseDrum(const char* s) {
  if (!strcmp(s, "all")) return -1;
  if (s[0] >= '1' && s[0] <= '3' && s[1] == '\0') return s[0] - '1';
  return -2;
}

void handleSerialLine(char* line) {
  for (char* p = line; *p; p++) *p = tolower(*p);
  char w0[12] = "", w1[12] = "", w2[12] = "", w3[12] = "", w4[12] = "";
  int n = sscanf(line, "%11s %11s %11s %11s %11s", w0, w1, w2, w3, w4);
  if (n <= 0) return;
  int d = n > 1 ? parseDrum(w1) : -2;

  if (!strcmp(w0, "help") || !strcmp(w0, "?")) printHelp();
  else if (!strcmp(w0, "status")) printStatus();
  else if (!strcmp(w0, "export")) Serial.print(buildExport());
  else if (!strcmp(w0, "watch")) { watchMode = !watchMode; Serial.printf("watch %s\n", watchMode ? "on" : "off"); }
  else if (!strcmp(w0, "stop")) pushCmd(C_STOP_ALL);
  else if (!strcmp(w0, "clear")) { clearError(); Serial.println("error cleared"); }
  else if (!strcmp(w0, "home") && d != -2) { clearError(); pushCmd(C_HOME, d); }
  else if (!strcmp(w0, "face") && d != -2 && n >= 3 && atoi(w2) >= 0 && atoi(w2) < FACES) pushCmd(C_FACE, d, atoi(w2));
  else if (!strcmp(w0, "jog") && d != -2 && n >= 3 && atol(w2) != 0) pushCmd(C_JOG, d, atol(w2));
  else if (!strcmp(w0, "spin") && d != -2 && n >= 3) pushCmd(C_SPIN, d, w2[0] == '-' ? -1 : 1);
  else if (!strcmp(w0, "zero") && d >= 0) pushCmd(C_ZERO, d);
  else if (!strcmp(w0, "calib") && d >= 0 && n >= 3 && atoi(w2) >= 0 && atoi(w2) < FACES) pushCmd(C_CALIB, d, atoi(w2));
  else if (!strcmp(w0, "motor") && n >= 3 && d >= 0 && atol(w2) != 0) pushCmd(C_MOTOR_JOG, d, atol(w2));
  else if (!strcmp(w0, "speed") && n >= 2) {
    pushCmd(C_SPEED, -1, 0, constrain(atof(w1), MIN_SPEED, MAX_SPEED));
    settingsDirty = true;
  } else if (!strcmp(w0, "accel") && n >= 2) {
    pushCmd(C_ACCEL, -1, 0, constrain(atof(w1), 100.0f, 20000.0f));
    settingsDirty = true;
  } else if (!strcmp(w0, "led") && n >= 2) {
    for (int k = 0; k < 4; k++) if (!strcmp(w1, LED_MODE_NAMES[k])) { ledMode = (LedMode)k; settingsDirty = true; }
    Serial.printf("LED mode %s\n", LED_MODE_NAMES[ledMode]);
  } else if (!strcmp(w0, "map") && d >= 0 && n >= 5) {
    int m = atoi(w2) - 1, h = atoi(w3) - 1;
    if (m < 0 || m > 2 || h < 0 || h > 2) { Serial.println("motor and hall must be 1-3"); return; }
    Cmd c = {};
    c.type = C_CONFIG;
    portENTER_CRITICAL(&lock);
    for (int k = 0; k < 3; k++) c.cfg[k] = drums[k].cfg;
    portEXIT_CRITICAL(&lock);
    for (int k = 0; k < 3; k++) {   // swap with whichever drum had this motor / sensor
      if (k != d && c.cfg[k].motor == m) c.cfg[k].motor = c.cfg[d].motor;
      if (k != d && c.cfg[k].hall == h) c.cfg[k].hall = c.cfg[d].hall;
    }
    c.cfg[d].motor = m;
    c.cfg[d].hall = h;
    bool rev = atoi(w4) != 0;
    if (rev != c.cfg[d].reverse) c.cfg[d].dirOk = false;
    c.cfg[d].reverse = rev;
    xQueueSend(cmdQueue, &c, 0);
  } else {
    Serial.printf("Unknown command \"%s\" - type help\n", line);
  }
}

void handleSerialInput() {
  static char line[64];
  static int len = 0;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') {
      line[len] = '\0';
      len = 0;
      handleSerialLine(line);
    } else if (len < (int)sizeof(line) - 1) {
      line[len++] = ch;
    }
  }
}

// ============================================================================
// Web page
// ============================================================================
const char PAGE[] = R"html(<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>WoodMotors Drum Test</title>
<style>
:root{--bg:#17130f;--card:#231d17;--line:#3b3229;--ink:#f1e7da;--mute:#a7988a;--acc:#d9a25f;--ok:#62c46d;--bad:#e2564b;--warn:#e6bd4f;--wood:#8a5a2f;--wood2:#a8733f}
*{box-sizing:border-box}
body{margin:0;font:14px/1.4 system-ui,-apple-system,Segoe UI,sans-serif;background:var(--bg);color:var(--ink)}
header{position:sticky;top:0;z-index:5;background:var(--bg);padding:10px 16px;border-bottom:1px solid var(--line);display:flex;flex-wrap:wrap;gap:8px;align-items:center;justify-content:space-between}
h1{font-size:19px;margin:0}
main{padding:16px;display:grid;gap:14px;grid-template-columns:repeat(auto-fit,minmax(330px,1fr));max-width:1400px;margin:0 auto}
.card{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:14px;min-width:0}
.wide{grid-column:1/-1}
h2{font-size:13px;margin:0 0 10px;color:var(--acc);text-transform:uppercase;letter-spacing:.07em;display:flex;justify-content:space-between;gap:8px}
h2 small{color:var(--mute);text-transform:none;letter-spacing:0;font-weight:400}
.row{display:flex;justify-content:space-between;gap:10px;padding:3px 0;border-bottom:1px dashed #2f2821}
.row span:first-child{color:var(--mute)}
.row span:last-child{text-align:right}
button{background:#3a3128;color:var(--ink);border:1px solid #58493a;border-radius:6px;padding:6px 9px;margin:2px 2px 2px 0;font:inherit;cursor:pointer}
button:hover{border-color:var(--acc)}
button.stop{background:var(--bad);border-color:var(--bad);color:#fff;font-weight:700;padding:8px 18px}
button.pri{background:var(--acc);border-color:var(--acc);color:#1b150f;font-weight:600}
input,select{background:#17130f;color:var(--ink);border:1px solid #58493a;border-radius:6px;padding:5px;font:inherit}
input[type=number]{width:80px}
input[type=range]{width:100%}
.btns{margin-top:6px;display:flex;flex-wrap:wrap;align-items:center;gap:2px}
.viz{display:flex;align-items:center;gap:10px}
.viz svg{width:190px;height:190px;flex:none}
.show{flex:1;text-align:center;min-width:0}
.show .lbl{color:var(--mute);font-size:12px;text-transform:uppercase;letter-spacing:.06em}
.show .big{font-size:54px;font-weight:700;line-height:1.1}
.show .sub{color:var(--mute);font-size:13px}
.drumc{fill:var(--wood);stroke:#4d3219;stroke-width:3}
.seg{stroke:#5b3b1d;stroke-width:1.5}
.fl{fill:#f7e7cf;font-size:24px;font-weight:700}
.fl.w{font-size:19px}
.fl.cur{fill:#fff2a8}
.rot{transition:transform .3s linear}
.hub{fill:#4d3219}
.win{fill:none;stroke:var(--acc);stroke-width:4}
.top{fill:#58493a}.top.on{fill:var(--ok)}
.mk{fill:var(--mute);font-size:11px}
.faces{display:grid;grid-template-columns:repeat(5,1fr);gap:3px;margin:8px 0}
.faces button{margin:0;padding:5px 2px;font-size:12px;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
.faces button.cur{background:var(--acc);color:#1b150f;border-color:var(--acc);font-weight:700}
.faces button.tgt{border-color:var(--ok)}
.dot{display:inline-block;width:11px;height:11px;border-radius:50%;background:#4a4038;vertical-align:-1px;margin-right:5px}
.dot.on{background:var(--ok);box-shadow:0 0 7px var(--ok)}
.dot.hot{background:var(--warn);box-shadow:0 0 7px var(--warn)}
.ok{color:var(--ok)}.bad{color:var(--bad)}.warn{color:var(--warn)}
table{border-collapse:collapse;width:100%}td,th{padding:5px 6px;border-bottom:1px solid var(--line);text-align:left;font-size:13px}
th{color:var(--mute);font-weight:500}
ol{margin:6px 0 0;padding-left:20px;color:var(--mute);font-size:13px}
#err{display:none;background:#4a1d19;border:1px solid var(--bad);color:#ffd9d4;padding:10px 14px;border-radius:8px;grid-column:1/-1}
#err button{float:right;margin:-3px 0 0 8px}
#conn{font-size:12px;padding:3px 9px;border-radius:99px;background:#2d4a2f;color:#cfe9d1}
#conn.off{background:#4a1d19;color:#ffd9d4}
#swatch{display:inline-block;width:16px;height:16px;border-radius:4px;border:1px solid #58493a;vertical-align:-3px;margin-right:6px}
#log{font:12px/1.5 ui-monospace,Menlo,Consolas,monospace;background:#120f0c;border-radius:6px;padding:8px;max-height:320px;overflow:auto;white-space:pre-wrap;margin:0}
#toast{position:fixed;left:50%;bottom:16px;transform:translateX(-50%);background:#3a3128;border:1px solid var(--acc);padding:8px 14px;border-radius:8px;opacity:0;transition:opacity .2s;pointer-events:none;max-width:90vw;z-index:9}
#toast.show{opacity:1}#toast.bad{border-color:var(--bad)}
</style></head><body>
<header>
  <h1>WoodMotors drum test</h1>
  <div><span id="conn">connecting...</span>
    <button class="pri" onclick="cmd('a=home&d=all')">Home all</button>
    <button class="stop" onclick="cmd('a=stop&d=all')">STOP ALL</button></div>
</header>
<main>
  <div id="err"><button onclick="cmd('a=clearerr')">Clear</button><b>Error:</b> <span id="errtxt"></span></div>
  <div id="drums" style="display:contents"></div>

  <section class="card">
    <h2>Motion <small id="drv"></small></h2>
    <label>Speed: <b id="spdv"></b></label>
    <input type="range" id="spd" min="50" max="3000" step="50" oninput="spdText(this.value)" onchange="cmd('a=speed&v='+this.value)">
    <div class="row"><span>Acceleration (steps/s&sup2;)</span><span><input type="number" id="acc" min="100" max="20000" step="100" onchange="cmd('a=accel&v='+this.value)"></span></div>
    <div class="row"><span>Face moves</span><span><select id="fm" onchange="cmd('a=facemode&v='+this.value)"><option value="shortest">shortest way</option><option value="forward">forward only</option></select></span></div>
    <div class="row"><span>Motors</span><span><span class="dot" id="pwrd"></span><b id="pwr">-</b></span></div>
    <div class="btns"><button onclick="cmd('a=face&d=all&f=0')">All to face 0</button><button onclick="allFace()">All to face&hellip;</button>
      <button onclick="cmd('a=jog&d=all&steps='+R())">All +1 turn</button></div>
    <p style="color:var(--mute);font-size:12px;margin:8px 0 0">Motors switch off half a second after each move to stay cool. While off, the drums can be turned by hand, which makes the assumed face wrong until you home again.</p>
  </section>

  <section class="card">
    <h2>Button, LED &amp; NeoPixel</h2>
    <div class="row"><span>Button (GPIO25)</span><span><span class="dot" id="btnd"></span><b id="btns">-</b></span></div>
    <div class="row"><span>Presses counted</span><span id="btnc">0</span></div>
    <div class="row"><span>LED (GPIO26)</span><span><span class="dot" id="ledd"></span><b id="leds">-</b></span></div>
    <div class="row"><span>LED mode</span><span><select id="ledm" onchange="cmd('a=led&v='+this.value)">
      <option value="auto">auto (magnet / button)</option><option value="on">on</option><option value="off">off</option><option value="blink">blink</option></select></span></div>
    <div class="row"><span>NeoPixel</span><span><span id="swatch"></span><b id="pix">-</b></span></div>
    <p style="color:var(--mute);font-size:12px;margin:8px 0 0">Red blink = error, orange = button, yellow = homing, cyan = moving, green = idle &amp; homed, purple = idle, not homed.<br>
    Button: short press = home all, hold 1.5 s = stop all.</p>
  </section>

  <section class="card wide">
    <h2>Setup: which motor &amp; sensor belongs to each drum <small>saved in flash</small></h2>
    <table id="cfgt"></table>
    <div class="btns"><button class="pri" onclick="saveCfg()">Apply &amp; save</button><button onclick="cfgLoaded=false">Reload from board</button></div>
    <div style="display:grid;grid-template-columns:repeat(auto-fit,minmax(280px,1fr));gap:14px;margin-top:12px">
      <div><b>Find the motors</b> &ndash; wiggle each one and see which drum turns
        <table id="idm"></table></div>
      <div><b>Find the sensors</b> &ndash; turn a drum to its magnet (or hold a magnet) and see which lights
        <table id="idh"></table></div>
    </div>
    <ol>
      <li>Wiggle Motor 1, 2, 3 and pick the right motor for each drum.</li>
      <li>Use the sensor list to pick the right Hall sensor for each drum.</li>
      <li>Apply, then press <b>+1 face</b> on each drum: the window must count <b>up</b> (3 &rarr; 4, sun &rarr; partly cloudy). If it counts down, tick Reverse and apply again.</li>
      <li>Home each drum. 0 / sun should end up centred at the top and the window should show between 2 and 3.</li>
      <li>If the window is a little off, jog until a face is exactly centred and use <b>Calibrate</b> on that drum.</li>
      <li>When +1 face counts up correctly, tick <b>Direction checked</b> and apply.</li>
    </ol>
  </section>

  <section class="card wide">
    <h2>Values to hard-code <small>copy this block back to Claude</small></h2>
    <div id="ready" style="font-weight:600;margin-bottom:6px"></div>
    <table id="chk"></table>
    <div class="btns" style="margin:8px 0"><button class="pri" onclick="copyExport()">Copy block</button>
      <span style="color:var(--mute);font-size:12px">&nbsp;Also available by typing <b>export</b> in Serial Monitor.</span></div>
    <textarea id="exp" readonly spellcheck="false" style="width:100%;height:330px;font:12px/1.45 ui-monospace,Menlo,Consolas,monospace;background:#120f0c;color:var(--ink);border:1px solid var(--line);border-radius:6px;padding:8px"></textarea>
  </section>

  <section class="card">
    <h2>System</h2>
    <div class="row"><span>Network</span><span id="net">-</span></div>
    <div class="row"><span>Address</span><span id="ip">-</span></div>
    <div class="row"><span>Signal</span><span id="rssi">-</span></div>
    <div class="row"><span>Uptime</span><span id="up">-</span></div>
    <div class="row"><span>Free memory</span><span id="heap">-</span></div>
    <div class="row"><span>Steps per turn / face</span><span id="spr">-</span></div>
  </section>

  <section class="card wide">
    <h2>Event log <small>(also on Serial Monitor - type help there)</small></h2>
    <pre id="log"></pre>
  </section>
</main>
<div id="toast"></div>
<script>
const WX=['☀️','⛅','\u{1F319}☁️','\u{1F319}','❄️','\u{1F4A8}','\u{1F32B}️','⛈️','\u{1F327}️','☁️'];
const WXN=['Sun','Partly cloudy','Partly cloudy (night)','Moon','Snow','Wind','Fog','Thunder','Rain','Cloudy'];
const HALLGPIO=[15,32,14],STEPP=[12,5,21],DIRP=[27,19,4];
let S=null,built=false,cfgLoaded=false,first=true,logSeq=-1,tt,busy=false;
const $=id=>document.getElementById(id);
const R=()=>S?S.stepsPerRev:1600,F=()=>S?S.stepsPerFace:160;
const isWx=i=>S&&S.drums[i].weather;
function label(i,f){return isWx(i)?WX[f]:String(f)}
function fullName(i,f){return isWx(i)?WX[f]+' '+WXN[f]:String(f)}
function toast(m,ok){const t=$('toast');t.textContent=m;t.className='show'+(ok?'':' bad');clearTimeout(tt);tt=setTimeout(()=>t.className='',2200)}
function cmd(q){return fetch('/cmd?'+q).then(r=>r.json()).then(j=>{toast(j.msg,j.ok);poll()}).catch(()=>toast('Request failed',false))}
function spdText(v){$('spdv').textContent=v+' steps/s ('+(v/R()).toFixed(2)+' turns/s)'}
function allFace(){const f=prompt('Face number 0-9 for all drums (weather: 0 = sun ... 9 = cloudy)','0');if(f!==null)cmd('a=face&d=all&f='+f)}
function opts(n,pre,sel){let s='';for(let k=0;k<n;k++)s+=`<option value="${k}"${k==sel?' selected':''}>${pre(k)}</option>`;return s}

function svg(i){
  let g='';
  for(let k=0;k<10;k++){
    g+=`<line class="seg" x1="0" y1="-48" x2="0" y2="-100" transform="rotate(${(k+.5)*36})"/>`;
    g+=`<g transform="rotate(${k*36})"><text id="fl${i}_${k}" class="fl${isWx(i)?' w':''}" x="0" y="-74" text-anchor="middle" dominant-baseline="central">${label(i,k)}</text></g>`;
  }
  return `<svg viewBox="-130 -130 260 260">
  <g id="rot${i}" class="rot"><circle class="drumc" r="100"/>${g}<circle class="hub" r="18"/></g>
  <path id="top${i}" class="top" d="M-9,-126 L9,-126 L0,-106 Z"/><text class="mk" x="14" y="-114">top / magnet</text>
  <path class="win" d="M104,-24 L120,-24 L120,24 L104,24"/><text class="mk" x="96" y="40" text-anchor="middle">window</text></svg>`;
}

function build(){
  let h='';
  S.drums.forEach((d,i)=>{
    let fb='';for(let k=0;k<10;k++)fb+=`<button id="fb${i}_${k}" title="${fullName(i,k)}" onclick="cmd('a=face&d=${i}&f=${k}')">${d.weather?WX[k]+' '+WXN[k]:k}</button>`;
    h+=`<section class="card"><h2>${d.name} drum <small id="task${i}"></small></h2>
    <div class="viz">${svg(i)}<div class="show"><div class="lbl">Window shows</div><div class="big" id="show${i}">?</div><div class="sub" id="sub${i}"></div><div class="sub" id="hm${i}"></div></div></div>
    <div class="faces">${fb}</div>
    <div class="btns"><button onclick="jog(${i},-R())">&minus;1 turn</button><button onclick="jog(${i},-F())">&minus;1 face</button>
      <button onclick="jog(${i},-10)">&minus;10</button><button onclick="jog(${i},-1)">&minus;1</button>
      <button onclick="jog(${i},1)">+1</button><button onclick="jog(${i},10)">+10</button>
      <button onclick="jog(${i},F())">+1 face</button><button onclick="jog(${i},R())">+1 turn</button></div>
    <div class="btns"><button onclick="cmd('a=spin&d=${i}&v=-1')">&#9664; Spin</button><button onclick="cmd('a=stop&d=${i}')">Stop</button>
      <button onclick="cmd('a=spin&d=${i}&v=1')">Spin &#9654;</button><button class="pri" onclick="cmd('a=home&d=${i}')">Home</button>
      <input type="number" id="st${i}" value="80"><button onclick="jog(${i},+$('st${i}').value)">Move steps</button></div>
    <div style="margin-top:8px">
      <div class="row"><span>Position</span><span id="pos${i}"></span></div>
      <div class="row"><span>Motor / Hall sensor</span><span id="map${i}"></span></div>
      <div class="row"><span>Hall sensor</span><span><span class="dot" id="hd${i}"></span><b id="hs${i}"></b></span></div>
      <div class="row"><span>Magnet triggers / full passes</span><span id="hc${i}"></span></div>
      <div class="row"><span>Last magnet pass vs expected</span><span id="pe${i}"></span></div>
      <div class="row"><span>Window offset</span><span id="off${i}"></span></div>
    </div>
    <div class="btns">Calibrate: window shows exactly <select id="cal${i}">${opts(10,k=>fullName(i,k),0)}</select>
      <button onclick="cmd('a=calib&d=${i}&f='+$('cal${i}').value)">Set</button>
      <button onclick="if(confirm('Set position 0 here? Only do this if 0 / sun is exactly at the top.'))cmd('a=zero&d=${i}')">Zero here</button></div>
    </section>`;
  });
  $('drums').innerHTML=h;
  let t='<tr><th>Drum</th><th>Motor</th><th>Hall sensor</th><th>Reverse</th><th>Window face at home</th><th>Direction checked</th></tr>';
  S.drums.forEach((d,i)=>{t+=`<tr><td><b>${d.name}</b></td>
    <td><select id="cm${i}">${opts(3,k=>'Motor '+(k+1)+' (STEP '+STEPP[k]+')',0)}</select></td>
    <td><select id="ch${i}">${opts(3,k=>'Hall '+(k+1)+' (GPIO'+HALLGPIO[k]+')',0)}</select></td>
    <td><input type="checkbox" id="cr${i}"></td><td><input type="number" id="co${i}" step="0.05" min="0" max="9.99"></td>
    <td><input type="checkbox" id="cv${i}"> <small style="color:var(--mute)">+1 face counts up</small></td></tr>`});
  $('cfgt').innerHTML=t;
  let m='';for(let k=0;k<3;k++)m+=`<tr><td>Motor ${k+1} <small style="color:var(--mute)">STEP ${STEPP[k]} / DIR ${DIRP[k]}</small></td><td id="mp${k}"></td>
    <td><button onclick="cmd('a=motor&m=${k}&steps=-'+F())">&minus;1 face</button><button onclick="cmd('a=motor&m=${k}&steps='+F())">+1 face</button></td></tr>`;
  $('idm').innerHTML=m;
  let hh='';for(let k=0;k<3;k++)hh+=`<tr><td>Hall ${k+1} <small style="color:var(--mute)">GPIO${HALLGPIO[k]}</small></td><td><span class="dot" id="rh${k}"></span><b id="rhs${k}"></b></td><td id="rhd${k}"></td></tr>`;
  $('idh').innerHTML=hh;
  built=true;
}
function jog(i,s){cmd('a=jog&d='+i+'&steps='+Math.round(s))}
function saveCfg(){
  let p=[];for(let i=0;i<3;i++)p.push([$('cm'+i).value,$('ch'+i).value,$('cr'+i).checked?1:0,$('co'+i).value||2.5,$('cv'+i).checked?1:0].join(','));
  cmd('a=config&cfg='+encodeURIComponent(p.join(';'))).then(()=>cfgLoaded=false);
}
function dot(id,on,cls){$(id).className='dot'+(on?' '+(cls||'on'):'')}
function describe(i,w){
  const wm=((w%10)+10)%10,n=Math.round(wm)%10,off=wm-Math.round(wm);
  if(Math.abs(off)<0.08)return[label(i,n),isWx(i)?WXN[n]:'centred'];
  if(Math.abs(Math.abs(off)-0.5)<0.08){const lo=Math.floor(wm)%10;return[label(i,lo)+' | '+label(i,(lo+1)%10),'between '+fullName(i,lo)+' and '+fullName(i,(lo+1)%10)]}
  return[label(i,n),(isWx(i)?WXN[n]+', ':'')+(off>0?'+':'')+off.toFixed(2)+' face from centre'];
}
function render(){
  if(!built)build();
  $('err').style.display=S.error?'block':'none';$('errtxt').textContent=S.error;
  $('drv').textContent='drivers '+(S.drivers?'ENABLED':'off');
  if(first){$('spd').value=S.speed;$('acc').value=S.accel;first=false}
  spdText($('spd').value);
  dot('pwrd',S.drivers,'hot');$('pwr').textContent=S.drivers?'ON (moving)':'off (idle, saving power)';
  if(document.activeElement!==$('fm'))$('fm').value=S.forwardOnly?'forward':'shortest';
  if(document.activeElement!==$('ledm'))$('ledm').value=S.led.mode;
  S.drums.forEach((d,i)=>{
    const w=d.offset+d.pos/S.stepsPerFace, n=((Math.round(w)%10)+10)%10;
    $('rot'+i).style.transform=`rotate(${90-w*36}deg)`;
    for(let k=0;k<10;k++){$(`fl${i}_${k}`).classList.toggle('cur',k==n);
      const b=$(`fb${i}_${k}`);b.classList.toggle('cur',k==n&&!d.running);b.classList.toggle('tgt',k==d.targetFace)}
    $('top'+i).classList.toggle('on',d.hallOn);
    const [big,sub]=describe(i,w);$('show'+i).textContent=big;$('sub'+i).textContent=sub;
    const hm=$('hm'+i);hm.textContent=d.homed?'homed':'NOT homed - face is a guess';hm.className='sub '+(d.homed?'ok':'warn');
    $('task'+i).textContent=d.task+(d.targetFace>=0?' → '+fullName(i,d.targetFace):'');
    $('pos'+i).textContent=d.pos+' steps ('+(d.pos/S.stepsPerRev).toFixed(2)+' turns)';
    $('map'+i).textContent='Motor '+(d.motor+1)+(d.reverse?' (reversed)':'')+' / Hall '+(d.hall+1)+' (GPIO'+HALLGPIO[d.hall]+')';
    dot('hd'+i,d.hallOn,'hot');$('hs'+i).textContent=d.hallOn?'MAGNET':'no magnet';
    $('hc'+i).textContent=d.triggers+' / '+d.passes;
    const pe=$('pe'+i);
    if(d.lastErr===null){pe.textContent=d.homed?'no pass yet (do +1 turn)':'-';pe.className=''}
    else{pe.textContent=(d.lastErr>0?'+':'')+d.lastErr+' steps (magnet '+d.lastWidth+' steps wide)';pe.className=Math.abs(d.lastErr)>8?'bad':'ok'}
    $('off'+i).textContent=d.offset.toFixed(2)+' faces';
    if(!cfgLoaded){$('cm'+i).value=d.motor;$('ch'+i).value=d.hall;$('cr'+i).checked=d.reverse;$('co'+i).value=d.offset.toFixed(2);$('cv'+i).checked=d.dirOk}
  });
  cfgLoaded=true;
  const yn=v=>v?'<span class="ok">yes</span>':'<span class="bad">no</span>';
  let c='<tr><th>Drum</th><th>Motor &amp; sensor set</th><th>Direction checked</th><th>Homed (magnet found)</th><th>Window calibrated</th></tr>',all=true;
  S.drums.forEach(d=>{all=all&&d.dirOk&&d.homed&&d.calibrated;
    c+=`<tr><td><b>${d.name}</b></td><td>Motor ${d.motor+1} / Hall ${d.hall+1}</td><td>${yn(d.dirOk)}</td><td>${yn(d.homed)}</td><td>${yn(d.calibrated)}</td></tr>`});
  $('chk').innerHTML=c;
  const rd=$('ready');rd.textContent=all?'READY: all checks done - copy the block below.':'Not ready yet: finish the checks marked "no" (block below shows current values).';rd.className=all?'ok':'warn';
  for(let k=0;k<3;k++){
    $('mp'+k).textContent=S.motorPos[k]+(S.motorRun[k]?' (moving)':'');
    dot('rh'+k,S.rawHall[k],'hot');$('rhs'+k).textContent=S.rawHall[k]?'MAGNET':'-';
    const used=S.drums.findIndex(d=>d.hall==k);$('rhd'+k).textContent=used>=0?'set to '+S.drums[used].name:'';
  }
  dot('btnd',S.button.pressed,'hot');$('btns').textContent=S.button.pressed?'PRESSED':'released';$('btnc').textContent=S.button.count;
  dot('ledd',S.led.on,'hot');$('leds').textContent=S.led.on?'ON':'off';
  $('pix').textContent=S.pixel;
  const pc={red:'#e2564b',orange:'#ff8c00',yellow:'#ffd000',cyan:'#00c8ff',green:'#3ccf4e',purple:'#8a2be2'};
  $('swatch').style.background=pc[S.pixel.split(' ')[0]]||'#333';
  $('net').textContent=S.net.mode+(S.net.ssid?' - '+S.net.ssid:'');
  $('ip').textContent='http://'+S.net.ip+'/  ('+S.net.host+'.local)';
  $('rssi').textContent=S.net.mode=='Wi-Fi'?S.net.rssi+' dBm':'-';
  const u=S.uptime;$('up').textContent=Math.floor(u/3600)+'h '+Math.floor(u%3600/60)+'m '+u%60+'s';
  $('heap').textContent=(S.heap/1024).toFixed(0)+' KB';
  $('spr').textContent=S.stepsPerRev+' / '+S.stepsPerFace;
  if(S.logSeq!==logSeq){logSeq=S.logSeq;const l=$('log'),b=l.scrollTop+l.clientHeight>=l.scrollHeight-5;l.textContent=S.log.join('\n');if(b)l.scrollTop=l.scrollHeight}
}
function poll(){
  if(busy)return;busy=true;
  fetch('/status').then(r=>r.json()).then(j=>{S=j;render();$('conn').textContent='live';$('conn').className=''})
  .catch(()=>{$('conn').textContent='no connection';$('conn').className='off'}).finally(()=>busy=false);
}
function loadExport(){if(document.activeElement!==$('exp'))fetch('/export').then(r=>r.text()).then(t=>{if($('exp').value!==t)$('exp').value=t}).catch(()=>{})}
function copyExport(){const e=$('exp');e.focus();e.select();let ok=false;try{ok=document.execCommand('copy')}catch(x){}
  toast(ok?'Copied - paste it back to Claude':'Select the text and press Ctrl/Cmd+C',ok);e.blur()}
poll();setInterval(poll,300);loadExport();setInterval(loadExport,2000);
</script></body></html>)html";

// ============================================================================
// Web handlers (core 0)
// ============================================================================
void appendEscaped(String& out, const char* s) {
  for (; *s; s++) {
    char c = *s;
    if (c == '"' || c == '\\') { out += '\\'; out += c; }
    else if ((uint8_t)c < 0x20) out += ' ';
    else out += c;
  }
}

void reply(bool ok, const String& msg) {
  String j = "{\"ok\":";
  j += ok ? "true" : "false";
  j += ",\"msg\":\"";
  appendEscaped(j, msg.c_str());
  j += "\"}";
  server.send(200, "application/json", j);
}

// d=0..2 -> drum, d=all -> -1, anything else -> -2
int drumArg() {
  String s = server.arg("d");
  if (s == "all") return -1;
  if (s.length() == 1 && s[0] >= '0' && s[0] <= '2') return s[0] - '0';
  return -2;
}

void handleCmd() {
  String a = server.arg("a");
  int d = drumArg();
  long v = server.arg("v").toInt();

  if (a == "stop") {
    if (d == -1) pushCmd(C_STOP_ALL); else if (d >= 0) pushCmd(C_STOP, d);
    return reply(true, "Stopping");
  }
  if (a == "home" && d != -2) {
    clearError();
    pushCmd(C_HOME, d);
    return reply(true, "Homing");
  }
  if (a == "face" && d != -2) {
    long f = server.arg("f").toInt();
    if (f < 0 || f >= FACES || !server.hasArg("f")) return reply(false, "Face must be 0-9");
    clearError();
    pushCmd(C_FACE, d, f);
    return reply(true, "Going to face " + String(f));
  }
  if (a == "jog" && d != -2) {
    long s = server.arg("steps").toInt();
    if (s == 0 || labs(s) > 50L * STEPS_PER_REV) return reply(false, "Steps must be non-zero (max 50 turns)");
    pushCmd(C_JOG, d, s);
    return reply(true, "Jog " + String(s) + " steps");
  }
  if (a == "spin" && d != -2) {
    pushCmd(C_SPIN, d, v < 0 ? -1 : 1);
    return reply(true, "Spinning - press Stop");
  }
  if (a == "zero" && d >= 0) {
    pushCmd(C_ZERO, d);
    return reply(true, "Zero set");
  }
  if (a == "calib" && d >= 0) {
    long f = server.arg("f").toInt();
    if (f < 0 || f >= FACES) return reply(false, "Face must be 0-9");
    pushCmd(C_CALIB, d, f);
    return reply(true, "Calibrated");
  }
  if (a == "motor") {
    long m = server.arg("m").toInt(), s = server.arg("steps").toInt();
    if (m < 0 || m > 2 || s == 0) return reply(false, "Need m=0..2 and steps");
    pushCmd(C_MOTOR_JOG, m, s);
    return reply(true, "Motor " + String(m + 1) + " jog");
  }
  if (a == "speed") {
    float s = constrain(server.arg("v").toFloat(), MIN_SPEED, MAX_SPEED);
    pushCmd(C_SPEED, -1, 0, s);
    settingsDirty = true;
    return reply(true, "Speed " + String((int)s) + " steps/s");
  }
  if (a == "accel") {
    float s = constrain(server.arg("v").toFloat(), 100.0f, 20000.0f);
    pushCmd(C_ACCEL, -1, 0, s);
    settingsDirty = true;
    return reply(true, "Acceleration " + String((int)s));
  }
  if (a == "facemode") {
    forwardOnly = server.arg("v") == "forward";
    settingsDirty = true;
    logf("Face moves: %s", forwardOnly ? "forward only" : "shortest way");
    return reply(true, forwardOnly ? "Face moves forward only" : "Face moves take the shortest way");
  }
  if (a == "led") {
    String m = server.arg("v");
    for (int k = 0; k < 4; k++) {
      if (m == LED_MODE_NAMES[k]) {
        ledMode = (LedMode)k;
        settingsDirty = true;
        return reply(true, "LED " + m);
      }
    }
    return reply(false, "LED mode must be auto, on, off or blink");
  }
  if (a == "clearerr") {
    clearError();
    return reply(true, "Error cleared");
  }
  if (a == "config") {
    // cfg=motor,hall,reverse,offset,dirOk;... x3  (motor/hall 0-based)
    Cmd c = {};
    c.type = C_CONFIG;
    String s = server.arg("cfg");
    int start = 0;
    for (int k = 0; k < 3; k++) {
      int end = s.indexOf(';', start);
      String part = end < 0 ? s.substring(start) : s.substring(start, end);
      start = end + 1;
      int m, h, r, v = 0;
      float o;
      if (sscanf(part.c_str(), "%d,%d,%d,%f,%d", &m, &h, &r, &o, &v) < 4 || m < 0 || m > 2 || h < 0 || h > 2)
        return reply(false, "Bad settings");
      o = fmodf(o, FACES);
      if (o < 0) o += FACES;
      c.cfg[k] = {(uint8_t)m, (uint8_t)h, r != 0, o, false, v != 0};
      if (end < 0 && k < 2) return reply(false, "Bad settings");
    }
    if (!validMapping(c.cfg)) return reply(false, "Each drum needs a different motor and a different Hall sensor");
    xQueueSend(cmdQueue, &c, 0);
    return reply(true, "Settings applied and saved");
  }
  reply(false, "Unknown command");
}

void handleStatus() {
  Snapshot s = getSnapshot();
  String j;
  j.reserve(6000);
  j += "{\"uptime\":"; j += millis() / 1000;
  j += ",\"heap\":"; j += ESP.getFreeHeap();
  j += ",\"net\":{\"mode\":\""; j += apMode ? "Access point" : "Wi-Fi";
  j += "\",\"ssid\":\""; appendEscaped(j, apMode ? AP_SSID : (staSsid ? staSsid : ""));
  j += "\",\"ip\":\""; j += (apMode ? WiFi.softAPIP() : WiFi.localIP()).toString();
  j += "\",\"rssi\":"; j += apMode ? 0 : WiFi.RSSI();
  j += ",\"host\":\""; j += HOSTNAME; j += "\"}";
  j += ",\"speed\":"; j += (int)speed;
  j += ",\"accel\":"; j += (int)accel;
  j += ",\"forwardOnly\":"; j += forwardOnly ? "true" : "false";
  j += ",\"drivers\":"; j += s.drivers ? "true" : "false";
  j += ",\"stepsPerRev\":"; j += STEPS_PER_REV;
  j += ",\"stepsPerFace\":"; j += STEPS_PER_FACE;
  j += ",\"button\":{\"pressed\":"; j += buttonPressed ? "true" : "false";
  j += ",\"count\":"; j += buttonCount; j += "}";
  j += ",\"led\":{\"mode\":\""; j += LED_MODE_NAMES[ledMode];
  j += "\",\"on\":"; j += ledOn ? "true" : "false"; j += "}";
  j += ",\"pixel\":\""; j += pixelName; j += "\"";
  char err[120];
  portENTER_CRITICAL(&lock);
  memcpy(err, errorText, sizeof(err));
  portEXIT_CRITICAL(&lock);
  j += ",\"error\":\""; appendEscaped(j, err); j += "\"";

  j += ",\"drums\":[";
  for (int d = 0; d < 3; d++) {
    const DrumSnap& o = s.d[d];
    if (d) j += ",";
    j += "{\"name\":\""; j += DRUM_NAMES[d];
    j += "\",\"weather\":"; j += d == WEATHER_DRUM ? "true" : "false";
    j += ",\"motor\":"; j += o.cfg.motor;
    j += ",\"hall\":"; j += o.cfg.hall;
    j += ",\"reverse\":"; j += o.cfg.reverse ? "true" : "false";
    j += ",\"offset\":"; j += String(o.cfg.offset, 3);
    j += ",\"calibrated\":"; j += o.cfg.calibrated ? "true" : "false";
    j += ",\"dirOk\":"; j += o.cfg.dirOk ? "true" : "false";
    j += ",\"pos\":"; j += o.pos;
    j += ",\"target\":"; j += o.target;
    j += ",\"running\":"; j += o.running ? "true" : "false";
    j += ",\"homed\":"; j += o.homed ? "true" : "false";
    j += ",\"task\":\""; j += TASK_NAMES[o.task]; j += "\"";
    j += ",\"targetFace\":"; j += o.targetFace;
    j += ",\"hallOn\":"; j += o.hall ? "true" : "false";
    j += ",\"triggers\":"; j += o.triggers;
    j += ",\"passes\":"; j += o.passes;
    j += ",\"lastErr\":"; if (o.havePass) j += o.lastErr; else j += "null";
    j += ",\"lastWidth\":"; j += o.lastWidth;
    j += ",\"window\":"; j += String(windowFace(o.cfg, o.pos), 3);
    j += "}";
  }
  j += "],\"rawHall\":[";
  for (int i = 0; i < 3; i++) { if (i) j += ","; j += s.rawHall[i] ? "true" : "false"; }
  j += "],\"motorPos\":[";
  for (int i = 0; i < 3; i++) { if (i) j += ","; j += s.motorPos[i]; }
  j += "],\"motorRun\":[";
  for (int i = 0; i < 3; i++) { if (i) j += ","; j += s.motorRun[i] ? "true" : "false"; }
  j += "]";

  uint32_t seq = logSeq;
  uint32_t n = min<uint32_t>(seq, LOG_LINES);
  j += ",\"logSeq\":"; j += seq;
  j += ",\"log\":[";
  for (uint32_t k = 0; k < n; k++) {
    LogLine l;
    portENTER_CRITICAL(&lock);
    l = logBuf[(seq - n + k) % LOG_LINES];
    portEXIT_CRITICAL(&lock);
    char ts[16];
    snprintf(ts, sizeof(ts), "%9.3fs  ", l.ms / 1000.0f);
    if (k) j += ",";
    j += "\""; j += ts; appendEscaped(j, l.text); j += "\"";
  }
  j += "]}";
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", j);
}

// Web page, Serial Monitor, button, LED and NeoPixel all live on core 0 so they
// never interrupt the motor stepping in loop() on core 1.
void webTask(void*) {
  for (;;) {
    server.handleClient();
    updateButton();
    updateLed();
    updatePixel();
    flushLogToSerial();
    handleSerialInput();
    printWatchLine();
    saveIfDirty();
    delay(2);
  }
}

// ============================================================================
// Setup / loop
// ============================================================================
bool tryWifi(int n) {
  if (WIFI_SSID[n][0] == '\0') return false;
  WiFi.disconnect(true);
  delay(100);
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID[n], WIFI_PASSWORD[n]);
  Serial.printf("Connecting to Wi-Fi %d \"%s\"", n + 1, WIFI_SSID[n]);
  uint32_t start = millis();
  for (int i = 0; WiFi.status() != WL_CONNECTED && millis() - start < WIFI_TRY_MS; i++) {
    if (i % 2) setPixel("blue", 0, 0, 0);
    else       setPixel("blue (connecting)", 0, 0, 255);
    delay(250);
    Serial.print(".");
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) return true;
  logf("Wi-Fi %d \"%s\" failed", n + 1, WIFI_SSID[n]);
  return false;
}

void setupWifi() {
  WiFi.persistent(false);
  WiFi.setHostname(HOSTNAME);
  for (int n = 0; n < 2 && !apMode && staSsid == nullptr; n++) {
    if (tryWifi(n)) staSsid = WIFI_SSID[n];
  }
  if (staSsid) {
    logf("Wi-Fi connected to \"%s\". Open http://%s/  or  http://%s.local/", staSsid,
         WiFi.localIP().toString().c_str(), HOSTNAME);
  } else {
    WiFi.disconnect(true);
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASSWORD);
    apMode = true;
    logf("Wi-Fi failed. Join \"%s\" (password %s) and open http://%s/", AP_SSID, AP_PASSWORD,
         WiFi.softAPIP().toString().c_str());
  }
  MDNS.begin(HOSTNAME);
  MDNS.addService("http", "tcp", 80);
}

void setup() {
  pinMode(EN_PIN, OUTPUT);
  digitalWrite(EN_PIN, HIGH);   // drivers off until the loop decides
  Serial.begin(115200);
  delay(200);

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  for (int i = 0; i < 3; i++) pinMode(HALL_PINS[i], INPUT_PULLUP);
  pinMode(PIXEL_POWER, OUTPUT);
  digitalWrite(PIXEL_POWER, HIGH);

  cmdQueue = xQueueCreate(24, sizeof(Cmd));
  loadSettings();
  logf("WoodMotors drum test - %ld steps/turn, %ld steps/face", STEPS_PER_REV, STEPS_PER_FACE);

  for (int m = 0; m < 3; m++) {
    motors[m].setMaxSpeed(speed);
    motors[m].setAcceleration(accel);
    motors[m].setMinPulseWidth(5);
  }
  for (int d = 0; d < 3; d++) {
    motors[drums[d].cfg.motor].setPinsInverted(drums[d].cfg.reverse);
    resetHallTracking(d);
    logf("%s: motor %d, Hall %d (GPIO%d)%s, offset %.2f - not homed (assuming 0 / sun at the top)",
         DRUM_NAMES[d], drums[d].cfg.motor + 1, drums[d].cfg.hall + 1, HALL_PINS[drums[d].cfg.hall],
         drums[d].cfg.reverse ? ", reversed" : "", drums[d].cfg.offset);
  }
  updateSnapshot(true);
  flushLogToSerial();

  setupWifi();
  server.on("/", []() { server.send(200, "text/html", PAGE); });
  server.on("/status", handleStatus);
  server.on("/cmd", handleCmd);
  server.on("/export", []() { server.send(200, "text/plain; charset=utf-8", buildExport()); });
  server.begin();
  logf("Ready. Press the button (or click Home all) to home the drums. Type help in Serial Monitor.");
  flushLogToSerial();
  printHelp();
  xTaskCreatePinnedToCore(webTask, "web", 10240, nullptr, 1, nullptr, 0);
}

void loop() {
  processCommands();
  bool anyRun = false;
  for (int m = 0; m < 3; m++) if (motors[m].isRunning()) anyRun = true;
  updateDrivers(anyRun);   // enable before the first step
  for (int m = 0; m < 3; m++) motors[m].run();
  uint32_t nowUs = micros();
  for (int d = 0; d < 3; d++) updateHall(d, nowUs);
  updateTasks();
  updateSnapshot();
}
