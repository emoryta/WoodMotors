/*
  WoodMotors - Hardware Test Sketch
  =================================

  Exercises every part of the weather-drum build so you can confirm the wiring
  before writing the real firmware:

    * 3 x TMC2209 + NEMA 11 steppers (STEP/DIR, shared EN, 1/8 microstepping)
    * 3 x Hall sensors (A3144-style, open collector, LOW = magnet)
    * 1 x LED on GPIO26, 1 x button on GPIO25
    * Onboard NeoPixel (GPIO0 data, GPIO2 power)
    * Wi-Fi + a web dashboard you open from your laptop

  Board:   Adafruit Feather ESP32 V2   (Arduino IDE, Espressif esp32 core 3.3.x)
  Libs:    none beyond the esp32 core (WiFi, WebServer, ESPmDNS)

  How to use
  ----------
  1. Put your Wi-Fi name/password in WIFI_SSID / WIFI_PASSWORD below
     (2.4 GHz only). Leave them as-is to skip straight to access-point mode.
  2. Upload, open Serial Monitor at 115200 to see the address.
  3. On your laptop open  http://woodmotors.local/  or the IP printed on Serial.
     If Wi-Fi fails the Feather starts its own network "WoodMotors-Test"
     (password "woodmotors"); join it and open http://192.168.4.1/
  4. Turn on the 12 V supply before moving motors.

  Button (no laptop needed)
  -------------------------
    short press : run the full self-test (or clear an error / abort a running test)
    hold 1.5 s  : STOP everything and release the motors

  LED (auto mode): lights while the button is pressed or any Hall sensor sees a magnet.

  NeoPixel colours
  ----------------
    blue blink     connecting to Wi-Fi / Wi-Fi lost
    green (dim)    idle, on your Wi-Fi
    purple (dim)   idle, access-point mode
    cyan           motor(s) moving
    yellow         homing (searching for a magnet)
    white          a Hall sensor sees a magnet
    orange         button held
    red blink      error (see web page / Serial) - short press clears it
    R-G-B-W cycle  NeoPixel colour test
*/

#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <stdarg.h>
#include "soc/soc.h"
#include "soc/gpio_reg.h"

// ============================================================================
// User settings
// ============================================================================
const char* WIFI_SSID     = "YOUR_WIFI_SSID";
const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";
const char* HOSTNAME      = "woodmotors";        // -> http://woodmotors.local/
const char* AP_SSID       = "WoodMotors-Test";   // fallback access point
const char* AP_PASSWORD   = "woodmotors";        // at least 8 characters
const uint32_t WIFI_TIMEOUT_MS = 20000;

// ============================================================================
// Pins (matches the wiring notes)
// ============================================================================
const uint8_t LED_PIN         = 26;   // A0, LED via 330R to GND
const uint8_t BUTTON_PIN      = 25;   // A1, button to GND
const uint8_t DRIVER_EN_PIN   = 33;   // shared EN, active LOW
const uint8_t PIXEL_DATA_PIN  = 0;    // onboard NeoPixel data
const uint8_t PIXEL_POWER_PIN = 2;    // onboard NeoPixel power enable

const uint8_t STEP_PINS[3] = {12, 5, 21};
const uint8_t DIR_PINS[3]  = {27, 19, 4};
const uint8_t HALL_PINS[3] = {15, 32, 14};

// Flip one of these if a motor turns the "wrong" way for "+" moves.
const bool DIR_INVERT[3] = {false, false, false};

// ============================================================================
// Motion settings
// ============================================================================
const int32_t FULL_STEPS_PER_REV = 200;   // 1.8 deg motor
const int32_t MICROSTEPS         = 8;     // MS1 = MS2 = GND on TMC2209
const float   GEAR_RATIO         = 1.0f;  // drum turns per motor turn = 1 / GEAR_RATIO
const int32_t STEPS_PER_REV      = (int32_t)(FULL_STEPS_PER_REV * MICROSTEPS * GEAR_RATIO);
const int32_t FACES              = 10;
const int32_t STEPS_PER_FACE     = STEPS_PER_REV / FACES;

const float DEFAULT_SPEED     = 800.0f;    // microsteps/s (0.5 rev/s)
const float DEFAULT_ACCEL     = 2000.0f;   // microsteps/s^2
const float MIN_SPEED         = 50.0f;
const float MAX_SPEED         = 4000.0f;
const float HOME_SPEED        = 400.0f;    // slower while hunting for a magnet
const float HOME_SEARCH_REVS  = 1.25f;     // give up after this many turns
const int32_t MEASURE_TOLERANCE = STEPS_PER_REV * 3 / 100;   // +/-3 % for self-test

const uint32_t TICK_HZ           = 20000;  // step-generator interrupt rate
const uint32_t DRIVER_IDLE_OFF_MS = 1000;  // release motors this long after stopping (hold off)
const uint32_t LONG_PRESS_MS     = 1500;
const uint8_t  PIXEL_BRIGHTNESS  = 40;     // 0..255

// ============================================================================
// State
// ============================================================================
enum Task : uint8_t { TASK_IDLE, TASK_MOVE, TASK_HOME_CLEAR, TASK_HOME_SEEK, TASK_MEASURE };
const char* TASK_NAMES[] = {"idle", "moving", "homing: leaving magnet", "homing: seeking magnet", "measuring 1 rev"};

struct Motor {
  uint8_t stepPin, dirPin, hallPin;

  // Shared with the step interrupt - only touch inside motionMux critical sections.
  int32_t  pos = 0;
  int32_t  remaining = 0;
  int8_t   dir = 1;
  uint32_t sps = 0;           // current step rate, set by updateMotion()
  uint32_t acc = 0;           // rate accumulator
  bool     pulseHigh = false;
  bool     hallLast = false;
  bool     homing = false;    // stop at the next magnet edge
  bool     homeFound = false;
  int32_t  hallPos = 0, hallPrevPos = 0;  // positions of the last two magnet edges while moving
  uint32_t hallEdges = 0;

  // Main-loop only.
  Task     task = TASK_IDLE;
  float    curSpeed = 0, maxSpeed = 0;
  bool     homed = false;
  bool     hallLive = false;
  uint32_t hallTriggers = 0;
  uint32_t measureEdgeStart = 0;
  String   result = "not run";
};

Motor motors[3];
portMUX_TYPE motionMux = portMUX_INITIALIZER_UNLOCKED;
hw_timer_t* stepTimer = nullptr;

float maxSpeed = DEFAULT_SPEED;
float accel    = DEFAULT_ACCEL;
bool  holdTorque = false;
bool  driversEnabled = false;
uint32_t lastMotionMs = 0;

bool     buttonPressed = false;
uint32_t buttonCount = 0;

enum LedMode : uint8_t { LED_AUTO, LED_ON, LED_OFF, LED_BLINK };
const char* LED_MODE_NAMES[] = {"auto", "on", "off", "blink"};
LedMode  ledMode = LED_AUTO;
bool     ledOn = false;
uint32_t ledBlinkUntil = 0;

uint32_t pixelColor = 0;          // logical colour before brightness scaling
uint32_t pixelSent = 0xFFFFFFFF;
uint32_t pixelTestStart = 0, pixelTestUntil = 0;

enum NetMode : uint8_t { NET_CONNECTING, NET_STA, NET_AP };
NetMode netMode = NET_CONNECTING;
bool staWasConnected = false;

char lastError[120] = "";

enum StStage : uint8_t { ST_OFF, ST_FWD, ST_BACK, ST_HOME, ST_MEASURE, ST_ALL_FWD, ST_ALL_ZERO, ST_OUTPUTS };
struct SelfTest {
  StStage  stage = ST_OFF;
  int      motor = 0;
  uint32_t waitUntil = 0;
  uint32_t idleSince = 0;
} st;

WebServer server(80);

// ============================================================================
// Event log (Serial + web page)
// ============================================================================
const int LOG_LINES = 30;
struct LogLine { uint32_t ms; char text[110]; };
LogLine  logBuf[LOG_LINES];
int      logHead = 0;
uint32_t logSeq = 0;

void logf(const char* fmt, ...) {
  LogLine& l = logBuf[logHead];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(l.text, sizeof(l.text), fmt, ap);
  va_end(ap);
  l.ms = millis();
  Serial.printf("[%9.3f] %s\n", l.ms / 1000.0f, l.text);
  logHead = (logHead + 1) % LOG_LINES;
  logSeq++;
}

void setError(const char* fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(lastError, sizeof(lastError), fmt, ap);
  va_end(ap);
  logf("ERROR: %s", lastError);
}

void clearError() { lastError[0] = '\0'; }

// ============================================================================
// Step generator (hardware timer interrupt)
// ============================================================================
static inline bool IRAM_ATTR fastRead(uint8_t pin) {
  if (pin < 32) return (REG_READ(GPIO_IN_REG) >> pin) & 1;
  return (REG_READ(GPIO_IN1_REG) >> (pin - 32)) & 1;
}

static inline void IRAM_ATTR fastWrite(uint8_t pin, bool high) {
  if (pin < 32) REG_WRITE(high ? GPIO_OUT_W1TS_REG : GPIO_OUT_W1TC_REG, 1UL << pin);
  else          REG_WRITE(high ? GPIO_OUT1_W1TS_REG : GPIO_OUT1_W1TC_REG, 1UL << (pin - 32));
}

// Each tick ends any STEP pulse from the previous tick and, when the rate
// accumulator overflows, starts a new one. Pulses are one tick (50 us) wide -
// far above the TMC2209 minimum. MAX_SPEED is well under TICK_HZ / 2, so the
// accumulator can never overflow on two ticks in a row.
void ARDUINO_ISR_ATTR onStepTick() {
  portENTER_CRITICAL_ISR(&motionMux);
  for (int i = 0; i < 3; i++) {
    Motor& m = motors[i];
    if (m.pulseHigh) {
      fastWrite(m.stepPin, false);
      m.pulseHigh = false;
    }
    if (m.remaining <= 0) continue;
    m.acc += m.sps;
    if (m.acc < TICK_HZ) continue;
    m.acc -= TICK_HZ;

    fastWrite(m.stepPin, true);
    m.pulseHigh = true;
    m.pos += m.dir;
    m.remaining--;

    bool magnet = !fastRead(m.hallPin);
    if (magnet && !m.hallLast) {
      m.hallPrevPos = m.hallPos;
      m.hallPos = m.pos;
      m.hallEdges++;
      if (m.homing) {
        m.homing = false;
        m.homeFound = true;
        m.remaining = 0;
      }
    }
    m.hallLast = magnet;
  }
  portEXIT_CRITICAL_ISR(&motionMux);
}

// ============================================================================
// Motion helpers
// ============================================================================
bool motorBusy(int i) {
  portENTER_CRITICAL(&motionMux);
  bool busy = motors[i].remaining > 0 || motors[i].pulseHigh;
  portEXIT_CRITICAL(&motionMux);
  return busy;
}

bool anyMotorBusy() {
  for (int i = 0; i < 3; i++) if (motorBusy(i)) return true;
  return false;
}

bool anyTaskActive() {
  for (int i = 0; i < 3; i++) if (motors[i].task != TASK_IDLE) return true;
  return false;
}

int32_t motorPos(int i) {
  portENTER_CRITICAL(&motionMux);
  int32_t p = motors[i].pos;
  portEXIT_CRITICAL(&motionMux);
  return p;
}

int32_t wrapRev(int32_t p) {
  int32_t r = p % STEPS_PER_REV;
  return r < 0 ? r + STEPS_PER_REV : r;
}

int faceOf(int32_t p) {
  return ((wrapRev(p) + STEPS_PER_FACE / 2) / STEPS_PER_FACE) % FACES;
}

void setDrivers(bool on) {
  if (on == driversEnabled) return;
  digitalWrite(DRIVER_EN_PIN, on ? LOW : HIGH);
  driversEnabled = on;
  if (on) delay(2);   // let the driver wake before the first step
  logf("Drivers %s (EN pin %s)", on ? "ENABLED" : "disabled", on ? "LOW" : "HIGH");
}

float homeSpeed() { return min(maxSpeed, HOME_SPEED); }

bool startMove(int i, int32_t steps, float speed, Task task, bool homing = false) {
  Motor& m = motors[i];
  if (steps == 0) return false;
  if (motorBusy(i)) {
    logf("Motor %d is busy - ignoring command", i + 1);
    return false;
  }
  setDrivers(true);
  bool fwd = steps > 0;
  digitalWrite(m.dirPin, (fwd != DIR_INVERT[i]) ? HIGH : LOW);
  delayMicroseconds(5);                       // DIR setup time before the first STEP
  bool magnet = digitalRead(m.hallPin) == LOW;

  portENTER_CRITICAL(&motionMux);
  m.dir = fwd ? 1 : -1;
  m.acc = 0;
  m.sps = (uint32_t)MIN_SPEED;
  m.hallLast = magnet;
  m.homing = homing;
  m.homeFound = false;
  m.remaining = fwd ? steps : -steps;
  portEXIT_CRITICAL(&motionMux);

  m.curSpeed = MIN_SPEED;
  m.maxSpeed = speed;
  m.task = task;
  lastMotionMs = millis();
  return true;
}

bool startHome(int i) {
  if (motorBusy(i)) return false;
  motors[i].homed = false;
  if (digitalRead(motors[i].hallPin) == LOW) {
    // Already on the magnet: step off it first so we catch a clean edge.
    return startMove(i, STEPS_PER_REV / 8, homeSpeed(), TASK_HOME_CLEAR);
  }
  return startMove(i, (int32_t)(STEPS_PER_REV * HOME_SEARCH_REVS), homeSpeed(), TASK_HOME_SEEK, true);
}

// Shortest path to a face; returns false if already there.
bool gotoFace(int i, int face) {
  int32_t d = face * STEPS_PER_FACE - wrapRev(motorPos(i));
  if (d > STEPS_PER_REV / 2) d -= STEPS_PER_REV;
  if (d <= -STEPS_PER_REV / 2) d += STEPS_PER_REV;
  if (d == 0) return false;
  return startMove(i, d, maxSpeed, TASK_MOVE);
}

void startMeasure(int i) {
  portENTER_CRITICAL(&motionMux);
  motors[i].measureEdgeStart = motors[i].hallEdges;
  portEXIT_CRITICAL(&motionMux);
  startMove(i, STEPS_PER_REV + STEPS_PER_REV / 8, maxSpeed, TASK_MEASURE);
}

void stopAll(const char* why) {
  portENTER_CRITICAL(&motionMux);
  for (int i = 0; i < 3; i++) {
    motors[i].remaining = 0;
    motors[i].homing = false;
  }
  portEXIT_CRITICAL(&motionMux);
  for (int i = 0; i < 3; i++) motors[i].task = TASK_IDLE;
  if (st.stage != ST_OFF) {
    st.stage = ST_OFF;
    logf("Self-test aborted");
  }
  logf("STOP (%s)", why);
}

// Trapezoidal speed profile: ramp up at `accel`, and never go faster than we
// can stop from in the steps that are left.
void updateMotion() {
  static uint32_t lastUs = micros();
  uint32_t now = micros();
  float dt = (now - lastUs) * 1e-6f;
  lastUs = now;
  if (dt > 0.05f) dt = 0.05f;

  bool moving = false;
  for (int i = 0; i < 3; i++) {
    Motor& m = motors[i];
    portENTER_CRITICAL(&motionMux);
    int32_t rem = m.remaining;
    portEXIT_CRITICAL(&motionMux);
    if (rem <= 0) {
      m.curSpeed = 0;
      continue;
    }
    moving = true;
    float target = fminf(m.maxSpeed, sqrtf(2.0f * accel * rem));
    if (m.curSpeed < target) m.curSpeed = fminf(target, m.curSpeed + accel * dt);
    else                     m.curSpeed = target;
    if (m.curSpeed < MIN_SPEED) m.curSpeed = MIN_SPEED;
    portENTER_CRITICAL(&motionMux);
    m.sps = (uint32_t)m.curSpeed;
    portEXIT_CRITICAL(&motionMux);
  }
  if (moving) lastMotionMs = millis();
}

// Runs when a motor's move finishes and decides what happens next.
void updateTasks() {
  for (int i = 0; i < 3; i++) {
    Motor& m = motors[i];
    if (m.task == TASK_IDLE || motorBusy(i)) continue;
    Task done = m.task;
    m.task = TASK_IDLE;

    switch (done) {
      case TASK_MOVE:
        logf("Motor %d: move done, position %ld (face %d)", i + 1, (long)motorPos(i), faceOf(motorPos(i)));
        break;

      case TASK_HOME_CLEAR:
        startMove(i, (int32_t)(STEPS_PER_REV * HOME_SEARCH_REVS), homeSpeed(), TASK_HOME_SEEK, true);
        break;

      case TASK_HOME_SEEK: {
        portENTER_CRITICAL(&motionMux);
        bool found = m.homeFound;
        m.homing = false;
        if (found) {
          m.pos = 0;
          m.hallPos = 0;
        }
        portEXIT_CRITICAL(&motionMux);
        m.homed = found;
        if (found) logf("Motor %d: magnet found - position zeroed (face 0)", i + 1);
        else setError("Motor %d: no magnet within %.2f rev - check Hall %d (GPIO%d) and magnet",
                      i + 1, HOME_SEARCH_REVS, i + 1, m.hallPin);
        break;
      }

      case TASK_MEASURE: {
        portENTER_CRITICAL(&motionMux);
        uint32_t edges = m.hallEdges;
        int32_t spacing = m.hallPos - m.hallPrevPos;
        portEXIT_CRITICAL(&motionMux);
        char buf[96];
        if (edges == m.measureEdgeStart) {
          snprintf(buf, sizeof(buf), "FAIL: magnet not seen again after 1 rev");
          setError("Motor %d: magnet not seen again after 1 rev (skipped steps or wrong GEAR_RATIO?)", i + 1);
        } else if (abs(spacing - STEPS_PER_REV) <= MEASURE_TOLERANCE) {
          snprintf(buf, sizeof(buf), "PASS: 1 rev = %ld steps (expected %ld)", (long)spacing, (long)STEPS_PER_REV);
        } else {
          snprintf(buf, sizeof(buf), "FAIL: 1 rev = %ld steps (expected %ld)", (long)spacing, (long)STEPS_PER_REV);
          setError("Motor %d: measured %ld steps per rev, expected %ld", i + 1, (long)spacing, (long)STEPS_PER_REV);
        }
        m.result = buf;
        logf("Motor %d: %s", i + 1, buf);
        break;
      }

      default:
        break;
    }
  }
}

// Release the motors when idle unless "hold torque" is on (keeps them cool).
void updateDriverPower() {
  if (holdTorque) {
    setDrivers(true);
    return;
  }
  if (driversEnabled && !anyMotorBusy() && !anyTaskActive() && millis() - lastMotionMs > DRIVER_IDLE_OFF_MS) {
    setDrivers(false);
  }
}

// ============================================================================
// Self-test sequence
// ============================================================================
const char* selfTestStageName() {
  switch (st.stage) {
    case ST_FWD:      return "forward 1 rev";
    case ST_BACK:     return "reverse 1 rev";
    case ST_HOME:     return "finding magnet";
    case ST_MEASURE:  return "measuring 1 rev with Hall sensor";
    case ST_ALL_FWD:  return "all motors together";
    case ST_ALL_ZERO: return "returning to face 0";
    case ST_OUTPUTS:  return "LED + NeoPixel test";
    default:          return "";
  }
}

void stBeginMotor() {
  int i = st.motor;
  logf("Self-test: motor %d forward 1 rev", i + 1);
  motors[i].result = "running...";
  startMove(i, STEPS_PER_REV, maxSpeed, TASK_MOVE);
  st.stage = ST_FWD;
}

void stNextMotor() {
  st.motor++;
  if (st.motor < 3) {
    stBeginMotor();
    return;
  }
  logf("Self-test: all motors +1 rev together");
  for (int i = 0; i < 3; i++) startMove(i, STEPS_PER_REV, maxSpeed, TASK_MOVE);
  st.stage = ST_ALL_FWD;
}

void startSelfTest() {
  stopAll("starting self-test");
  clearError();
  logf("===== Self-test started =====");
  for (int i = 0; i < 3; i++) motors[i].result = "pending";
  st.motor = 0;
  st.waitUntil = 0;
  st.idleSince = 0;
  stBeginMotor();
}

void updateSelfTest() {
  if (st.stage == ST_OFF) return;
  uint32_t now = millis();
  if (anyMotorBusy() || anyTaskActive()) {
    st.idleSince = 0;
    return;
  }
  if (st.idleSince == 0) st.idleSince = now;
  if (now - st.idleSince < 400 || now < st.waitUntil) return;   // short pause between steps
  st.idleSince = 0;

  int i = st.motor;
  switch (st.stage) {
    case ST_FWD:
      logf("Self-test: motor %d reverse 1 rev", i + 1);
      startMove(i, -STEPS_PER_REV, maxSpeed, TASK_MOVE);
      st.stage = ST_BACK;
      break;

    case ST_BACK:
      logf("Self-test: motor %d find magnet", i + 1);
      startHome(i);
      st.stage = ST_HOME;
      break;

    case ST_HOME:
      if (!motors[i].homed) {
        motors[i].result = "FAIL: no magnet found (did the motor turn?)";
        stNextMotor();
      } else {
        logf("Self-test: motor %d one full turn, magnet should return", i + 1);
        startMeasure(i);
        st.stage = ST_MEASURE;
      }
      break;

    case ST_MEASURE:
      stNextMotor();
      break;

    case ST_ALL_FWD:
      logf("Self-test: all motors to face 0");
      for (int m = 0; m < 3; m++) gotoFace(m, 0);
      st.stage = ST_ALL_ZERO;
      break;

    case ST_ALL_ZERO:
      logf("Self-test: LED blink + NeoPixel R/G/B/W");
      ledBlinkUntil = now + 3200;
      pixelTestStart = now;
      pixelTestUntil = now + 3200;
      st.waitUntil = now + 3300;
      st.stage = ST_OUTPUTS;
      break;

    case ST_OUTPUTS: {
      int pass = 0;
      for (int m = 0; m < 3; m++) {
        if (motors[m].result.startsWith("PASS")) pass++;
        logf("Self-test result motor %d: %s", m + 1, motors[m].result.c_str());
      }
      logf("===== Self-test finished: %d/3 motors passed =====", pass);
      st.stage = ST_OFF;
      break;
    }

    default:
      st.stage = ST_OFF;
      break;
  }
}

// ============================================================================
// Inputs and outputs
// ============================================================================
bool blinkPhase(uint32_t periodMs) { return (millis() % periodMs) < periodMs / 2; }

bool anyHallLive() {
  for (int i = 0; i < 3; i++) if (motors[i].hallLive) return true;
  return false;
}

void onShortPress() {
  if (lastError[0]) {
    clearError();
    logf("Error cleared by button");
  } else if (st.stage != ST_OFF) {
    stopAll("button");
  } else {
    startSelfTest();
  }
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
    } else {
      logf("Button released after %lu ms", (unsigned long)(now - pressMs));
      if (!longFired) onShortPress();
    }
  }
  if (stable && !longFired && now - pressMs >= LONG_PRESS_MS) {
    longFired = true;
    stopAll("button long-press");
    clearError();
    holdTorque = false;
    setDrivers(false);
  }
}

void updateHallLive() {
  for (int i = 0; i < 3; i++) {
    Motor& m = motors[i];
    bool magnet = digitalRead(m.hallPin) == LOW;
    if (magnet == m.hallLive) continue;
    m.hallLive = magnet;
    if (magnet) {
      m.hallTriggers++;
      logf("Hall %d: magnet ON  (motor pos %ld)", i + 1, (long)motorPos(i));
    } else {
      logf("Hall %d: magnet off", i + 1);
    }
  }
}

void updateLed() {
  bool on;
  if (millis() < ledBlinkUntil) {
    on = blinkPhase(250);
  } else {
    switch (ledMode) {
      case LED_ON:    on = true; break;
      case LED_OFF:   on = false; break;
      case LED_BLINK: on = blinkPhase(1000); break;
      default:        on = buttonPressed || anyHallLive(); break;
    }
  }
  if (on != ledOn) {
    ledOn = on;
    digitalWrite(LED_PIN, on ? HIGH : LOW);
  }
}

void setPixel(uint8_t r, uint8_t g, uint8_t b) {
  pixelColor = ((uint32_t)r << 16) | ((uint32_t)g << 8) | b;
  uint8_t sr = r * PIXEL_BRIGHTNESS / 255, sg = g * PIXEL_BRIGHTNESS / 255, sb = b * PIXEL_BRIGHTNESS / 255;
  uint32_t scaled = ((uint32_t)sr << 16) | ((uint32_t)sg << 8) | sb;
  if (scaled == pixelSent) return;
  pixelSent = scaled;
  rgbLedWrite(PIXEL_DATA_PIN, sr, sg, sb);
}

void updatePixel() {
  static uint32_t lastMs = 0;
  uint32_t now = millis();
  if (now - lastMs < 20) return;
  lastMs = now;

  if (now < pixelTestUntil) {
    static const uint32_t seq[4] = {0xFF0000, 0x00FF00, 0x0000FF, 0xFFFFFF};
    uint32_t c = seq[((now - pixelTestStart) / 800) % 4];
    setPixel(c >> 16, (c >> 8) & 0xFF, c & 0xFF);
    return;
  }
  bool homing = false;
  for (int i = 0; i < 3; i++)
    if (motors[i].task == TASK_HOME_CLEAR || motors[i].task == TASK_HOME_SEEK) homing = true;

  if (lastError[0])                                      setPixel(blinkPhase(500) ? 255 : 0, 0, 0);
  else if (buttonPressed)                                setPixel(255, 100, 0);
  else if (anyHallLive())                                setPixel(255, 255, 255);
  else if (homing)                                       setPixel(255, 200, 0);
  else if (anyMotorBusy())                               setPixel(0, 200, 255);
  else if (netMode == NET_AP)                            setPixel(120, 0, 160);
  else if (netMode == NET_STA && WiFi.isConnected())     setPixel(0, 120, 0);
  else                                                   setPixel(0, 0, blinkPhase(800) ? 255 : 0);
}

// ============================================================================
// Wi-Fi
// ============================================================================
void setupWifi() {
  WiFi.persistent(false);
  WiFi.setHostname(HOSTNAME);
  bool haveCreds = strlen(WIFI_SSID) > 0 && strcmp(WIFI_SSID, "YOUR_WIFI_SSID") != 0;

  if (haveCreds) {
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    logf("Connecting to Wi-Fi \"%s\" ...", WIFI_SSID);
    uint32_t start = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - start < WIFI_TIMEOUT_MS) {
      updatePixel();
      delay(20);
    }
  } else {
    logf("No Wi-Fi credentials set in the sketch");
  }

  if (WiFi.status() == WL_CONNECTED) {
    netMode = NET_STA;
    staWasConnected = true;
    logf("Wi-Fi connected. Open http://%s/  or  http://%s.local/", WiFi.localIP().toString().c_str(), HOSTNAME);
  } else {
    if (haveCreds) {
      logf("Wi-Fi connection failed - starting access point instead");
      WiFi.disconnect(true);
    }
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASSWORD);
    netMode = NET_AP;
    logf("Join Wi-Fi \"%s\" (password \"%s\") and open http://%s/", AP_SSID, AP_PASSWORD,
         WiFi.softAPIP().toString().c_str());
  }
  if (MDNS.begin(HOSTNAME)) MDNS.addService("http", "tcp", 80);
}

void checkWifi() {
  if (netMode != NET_STA) return;
  bool c = WiFi.isConnected();
  if (c == staWasConnected) return;
  staWasConnected = c;
  if (c) logf("Wi-Fi reconnected: http://%s/", WiFi.localIP().toString().c_str());
  else   logf("Wi-Fi connection lost - retrying");
}

// ============================================================================
// Web server
// ============================================================================
const char INDEX_HTML[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>WoodMotors Test</title>
<style>
:root{--bg:#17130f;--card:#231d17;--line:#3b3229;--ink:#f1e7da;--mute:#a7988a;--acc:#d9a25f;--ok:#62c46d;--bad:#e2564b;--warn:#e6bd4f}
*{box-sizing:border-box}
body{margin:0;font:14px/1.4 system-ui,-apple-system,Segoe UI,sans-serif;background:var(--bg);color:var(--ink)}
header{position:sticky;top:0;z-index:2;background:var(--bg);padding:12px 16px;border-bottom:1px solid var(--line);display:flex;flex-wrap:wrap;gap:10px;align-items:center;justify-content:space-between}
h1{font-size:19px;margin:0}
h1 small{color:var(--mute);font-weight:400;font-size:13px}
main{padding:16px;display:grid;gap:14px;grid-template-columns:repeat(auto-fit,minmax(290px,1fr));max-width:1250px;margin:0 auto}
.card{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:14px}
.wide{grid-column:1/-1}
h2{font-size:13px;margin:0 0 10px;color:var(--acc);text-transform:uppercase;letter-spacing:.07em;display:flex;justify-content:space-between;gap:8px}
h2 small{color:var(--mute);text-transform:none;letter-spacing:0;font-weight:400}
.row{display:flex;justify-content:space-between;gap:10px;padding:3px 0;border-bottom:1px dashed #2f2821}
.row:last-of-type{border-bottom:0}
.row span:first-child{color:var(--mute)}
.row span:last-child{text-align:right;overflow-wrap:anywhere}
button{background:#3a3128;color:var(--ink);border:1px solid #58493a;border-radius:6px;padding:7px 10px;margin:3px 3px 3px 0;font:inherit;cursor:pointer}
button:hover{border-color:var(--acc)}
button.stop{background:var(--bad);border-color:var(--bad);color:#fff;font-weight:700;padding:9px 22px;font-size:15px}
input,select{background:#17130f;color:var(--ink);border:1px solid #58493a;border-radius:6px;padding:6px;font:inherit}
input[type=number]{width:90px}
input[type=range]{width:100%}
.btns{margin-top:8px;display:flex;flex-wrap:wrap;align-items:center}
.dot{display:inline-block;width:12px;height:12px;border-radius:50%;background:#4a4038;vertical-align:-1px;margin-right:6px}
.dot.on{background:var(--ok);box-shadow:0 0 8px var(--ok)}
.dot.hot{background:var(--warn);box-shadow:0 0 8px var(--warn)}
.big{display:flex;align-items:center;gap:8px;font-size:15px;margin:2px 0 8px}
.faces{display:grid;grid-template-columns:repeat(10,1fr);gap:3px;margin:6px 0 10px}
.faces button{margin:0;padding:6px 0;font-size:12px}
.faces button.cur{background:var(--acc);color:#1b150f;border-color:var(--acc);font-weight:700}
.pass{color:var(--ok)}.fail{color:var(--bad)}
#err{display:none;background:#4a1d19;border:1px solid var(--bad);color:#ffd9d4;padding:10px 14px;border-radius:8px;grid-column:1/-1}
#err button{float:right;margin:-3px 0 0 8px}
#conn{font-size:12px;padding:3px 9px;border-radius:99px;background:#2d4a2f;color:#cfe9d1}
#conn.off{background:#4a1d19;color:#ffd9d4}
#swatch{display:inline-block;width:18px;height:18px;border-radius:4px;border:1px solid #58493a;vertical-align:-4px;margin-right:6px}
#log{font:12px/1.5 ui-monospace,Menlo,Consolas,monospace;background:#120f0c;border-radius:6px;padding:8px;max-height:300px;overflow:auto;white-space:pre-wrap;margin:0}
#toast{position:fixed;left:50%;bottom:16px;transform:translateX(-50%);background:#3a3128;border:1px solid var(--acc);padding:8px 14px;border-radius:8px;opacity:0;transition:opacity .2s;pointer-events:none;max-width:90vw}
#toast.show{opacity:1}
#toast.bad{border-color:var(--bad)}
</style></head><body>
<header>
  <h1>WoodMotors <small>hardware test</small></h1>
  <div><span id="conn">connecting...</span> <button class="stop" onclick="post('/api/stop')">STOP</button></div>
</header>
<main>
  <div id="err"><button onclick="post('/api/clearerror')">Clear</button><b>Error:</b> <span id="errtxt"></span></div>

  <section class="card">
    <h2>Motion <small id="drv"></small></h2>
    <label>Speed: <b id="spdv"></b></label>
    <input type="range" id="spd" min="50" max="4000" step="50" onchange="post('/api/speed?sps='+this.value)" oninput="spdLabel(this.value)">
    <div class="row"><span>Acceleration</span><span><input type="number" id="acc" min="100" max="20000" step="100" onchange="post('/api/speed?accel='+this.value)"> steps/s&sup2;</span></div>
    <div class="row"><span>Hold torque when idle</span><span><input type="checkbox" id="hold" onchange="post('/api/hold?on='+(this.checked?1:0))"></span></div>
    <div class="btns">
      <button onclick="mv('all',-R())">All &minus;1 rev</button>
      <button onclick="mv('all',R())">All +1 rev</button>
      <button onclick="post('/api/home?m=all')">Home all</button>
      <button onclick="post('/api/face?m=all&f=0')">All to face 0</button>
    </div>
    <div class="btns"><button onclick="post('/api/selftest')"><b>Run full self-test</b></button></div>
    <div class="row"><span>Self-test</span><span id="stt">-</span></div>
  </section>

  <section class="card">
    <h2>Inputs &amp; outputs</h2>
    <div class="big"><span class="dot" id="btnd"></span>Button (GPIO25): <b id="btns">-</b></div>
    <div class="row"><span>Presses counted</span><span id="btnc">0</span></div>
    <div class="big" style="margin-top:12px"><span class="dot" id="ledd"></span>LED (GPIO26): <b id="leds">-</b></div>
    <div class="btns">Mode:&nbsp;
      <select id="ledm" onchange="post('/api/led?mode='+this.value)">
        <option value="auto">auto (button / magnet)</option><option value="on">on</option>
        <option value="off">off</option><option value="blink">blink</option>
      </select>
    </div>
    <div class="big" style="margin-top:12px"><span id="swatch"></span>NeoPixel: <b id="pix">-</b></div>
    <div class="btns"><button onclick="post('/api/pixeltest')">NeoPixel colour test</button></div>
  </section>

  <section class="card">
    <h2>System</h2>
    <div class="row"><span>Network</span><span id="net">-</span></div>
    <div class="row"><span>Address</span><span id="ip">-</span></div>
    <div class="row"><span>Signal</span><span id="rssi">-</span></div>
    <div class="row"><span>Uptime</span><span id="up">-</span></div>
    <div class="row"><span>Free memory</span><span id="heap">-</span></div>
    <div class="row"><span>Steps per rev / face</span><span id="spr">-</span></div>
    <p style="color:var(--mute);margin:10px 0 0;font-size:12px">Button: short press = self-test, hold 1.5 s = stop.</p>
  </section>

  <div id="motors" style="display:contents"></div>

  <section class="card wide">
    <h2>Event log</h2>
    <pre id="log"></pre>
  </section>
</main>
<div id="toast"></div>
<script>
let S=null,logSeq=-1,built=false,firstStatus=true,tt;
const $=id=>document.getElementById(id);
const R=()=>S?S.stepsPerRev:1600, F=()=>S?S.stepsPerFace:160;
function toast(msg,ok){const t=$('toast');t.textContent=msg;t.className='show'+(ok?'':' bad');clearTimeout(tt);tt=setTimeout(()=>t.className='',2200)}
function post(p){return fetch(p,{method:'POST'}).then(r=>r.json()).then(j=>{toast(j.msg,j.ok);poll()}).catch(e=>toast('Request failed',false))}
function mv(m,s){post('/api/move?m='+m+'&steps='+Math.round(s))}
function spdLabel(v){$('spdv').textContent=v+' steps/s ('+(v/R()).toFixed(2)+' rev/s)'}
function build(){
  let h='';
  for(let i=0;i<3;i++){
    let f='';for(let k=0;k<10;k++)f+=`<button onclick="post('/api/face?m=${i}&f=${k}')">${k}</button>`;
    h+=`<section class="card"><h2>Motor ${i+1} <small id="mt${i}"></small></h2>
    <div class="big"><span class="dot" id="hd${i}"></span>Hall ${i+1} (GPIO${S.motors[i].hallGpio}): <b id="hs${i}">-</b></div>
    <div class="faces" id="fc${i}">${f}</div>
    <div class="row"><span>Position (steps)</span><span id="p${i}"></span></div>
    <div class="row"><span>Drum face</span><span id="f${i}"></span></div>
    <div class="row"><span>Magnet triggers</span><span id="hc${i}"></span></div>
    <div class="row"><span>Steps between last 2 magnet hits</span><span id="hsp${i}"></span></div>
    <div class="row"><span>Self-test</span><span id="r${i}"></span></div>
    <div class="btns">
      <button onclick="mv(${i},-R())">&minus;1 rev</button><button onclick="mv(${i},-F())">&minus;1 face</button>
      <button onclick="mv(${i},F())">+1 face</button><button onclick="mv(${i},R())">+1 rev</button>
    </div>
    <div class="btns"><input type="number" id="st${i}" value="200"><button onclick="mv(${i},+$('st${i}').value)">Move steps</button></div>
    <div class="btns"><button onclick="post('/api/home?m=${i}')">Find magnet (home)</button><button onclick="post('/api/zero?m=${i}')">Set zero here</button></div>
    </section>`;
  }
  $('motors').innerHTML=h;built=true;
}
function dot(id,on,cls){$(id).className='dot'+(on?' '+(cls||'on'):'')}
function render(){
  if(!built)build();
  $('err').style.display=S.error?'block':'none';$('errtxt').textContent=S.error;
  $('drv').textContent='drivers '+(S.drivers?'ENABLED':'off');
  if(firstStatus){$('spd').value=S.speed;$('acc').value=S.accel;firstStatus=false}
  spdLabel($('spd').value);
  $('hold').checked=S.hold;
  $('stt').textContent=S.selftest.running?('motor '+(S.selftest.motor+1)+': '+S.selftest.stage):'idle';
  dot('btnd',S.button.pressed,'hot');$('btns').textContent=S.button.pressed?'PRESSED':'released';$('btnc').textContent=S.button.count;
  dot('ledd',S.led.on,'hot');$('leds').textContent=S.led.on?'ON':'off';
  if(document.activeElement!==$('ledm'))$('ledm').value=S.led.mode;
  $('swatch').style.background=S.pixel;$('pix').textContent=S.pixel;
  $('net').textContent=S.net.mode+(S.net.ssid?' - '+S.net.ssid:'');
  $('ip').textContent='http://'+S.net.ip+'/  ('+S.net.host+'.local)';
  $('rssi').textContent=S.net.mode=='Wi-Fi'?S.net.rssi+' dBm':'-';
  const u=S.uptime;$('up').textContent=Math.floor(u/3600)+'h '+Math.floor(u%3600/60)+'m '+u%60+'s';
  $('heap').textContent=(S.heap/1024).toFixed(0)+' KB';
  $('spr').textContent=S.stepsPerRev+' / '+S.stepsPerFace;
  S.motors.forEach((m,i)=>{
    $('mt'+i).textContent=m.task;
    dot('hd'+i,m.hall,'hot');$('hs'+i).textContent=m.hall?'MAGNET':'no magnet';
    $('p'+i).textContent=m.pos;
    $('f'+i).textContent=m.face+(m.homed?'':'  (not homed)');
    [...$('fc'+i).children].forEach((b,k)=>b.className=k==m.face?'cur':'');
    $('hc'+i).textContent=m.triggers;
    $('hsp'+i).textContent=m.spacing===null?'-':m.spacing+' (1 rev = '+S.stepsPerRev+')';
    const r=$('r'+i);r.textContent=m.result;r.className=m.result.startsWith('PASS')?'pass':m.result.startsWith('FAIL')?'fail':'';
  });
  if(S.logSeq!==logSeq){logSeq=S.logSeq;const l=$('log');const bottom=l.scrollTop+l.clientHeight>=l.scrollHeight-5;l.textContent=S.log.join('\n');if(bottom)l.scrollTop=l.scrollHeight}
}
let busy=false;
function poll(){
  if(busy)return;busy=true;
  fetch('/api/status').then(r=>r.json()).then(j=>{S=j;render();$('conn').textContent='live';$('conn').className=''})
  .catch(()=>{$('conn').textContent='no connection';$('conn').className='off'}).finally(()=>busy=false);
}
poll();setInterval(poll,400);
</script></body></html>)rawliteral";

void appendEscaped(String& out, const char* s) {
  for (; *s; s++) {
    char c = *s;
    if (c == '"' || c == '\\') { out += '\\'; out += c; }
    else if (c == '\n') out += "\\n";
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
  server.send(ok ? 200 : 400, "application/json", j);
}

// m=0..2 -> that motor, m=all -> -1, anything else -> -2
int motorArg() {
  String s = server.arg("m");
  if (s == "all") return -1;
  if (s.length() == 1 && s[0] >= '0' && s[0] <= '2') return s[0] - '0';
  return -2;
}

bool rejectDuringSelfTest() {
  if (st.stage == ST_OFF) return false;
  reply(false, "Self-test is running - press STOP first");
  return true;
}

void handleStatus() {
  String j;
  j.reserve(4096);
  j += "{\"uptime\":"; j += millis() / 1000;
  j += ",\"heap\":"; j += ESP.getFreeHeap();

  j += ",\"net\":{\"mode\":\"";
  j += netMode == NET_AP ? "Access point" : "Wi-Fi";
  j += "\",\"ssid\":\"";
  appendEscaped(j, netMode == NET_AP ? AP_SSID : WIFI_SSID);
  j += "\",\"ip\":\"";
  j += (netMode == NET_AP ? WiFi.softAPIP() : WiFi.localIP()).toString();
  j += "\",\"rssi\":"; j += netMode == NET_STA ? WiFi.RSSI() : 0;
  j += ",\"host\":\""; j += HOSTNAME; j += "\"}";

  j += ",\"drivers\":"; j += driversEnabled ? "true" : "false";
  j += ",\"hold\":"; j += holdTorque ? "true" : "false";
  j += ",\"speed\":"; j += (int)maxSpeed;
  j += ",\"accel\":"; j += (int)accel;
  j += ",\"stepsPerRev\":"; j += STEPS_PER_REV;
  j += ",\"stepsPerFace\":"; j += STEPS_PER_FACE;

  j += ",\"button\":{\"pressed\":"; j += buttonPressed ? "true" : "false";
  j += ",\"count\":"; j += buttonCount; j += "}";

  j += ",\"led\":{\"mode\":\""; j += LED_MODE_NAMES[ledMode];
  j += "\",\"on\":"; j += ledOn ? "true" : "false"; j += "}";

  char hex[8];
  snprintf(hex, sizeof(hex), "#%06lX", (unsigned long)pixelColor);
  j += ",\"pixel\":\""; j += hex; j += "\"";

  j += ",\"error\":\""; appendEscaped(j, lastError); j += "\"";

  j += ",\"selftest\":{\"running\":"; j += st.stage != ST_OFF ? "true" : "false";
  j += ",\"motor\":"; j += st.motor;
  j += ",\"stage\":\""; j += selfTestStageName(); j += "\"}";

  j += ",\"motors\":[";
  for (int i = 0; i < 3; i++) {
    Motor& m = motors[i];
    portENTER_CRITICAL(&motionMux);
    int32_t pos = m.pos, spacing = m.hallPos - m.hallPrevPos;
    uint32_t edges = m.hallEdges;
    portEXIT_CRITICAL(&motionMux);
    if (i) j += ",";
    j += "{\"pos\":"; j += pos;
    j += ",\"face\":"; j += faceOf(pos);
    j += ",\"homed\":"; j += m.homed ? "true" : "false";
    j += ",\"task\":\""; j += TASK_NAMES[m.task]; j += "\"";
    j += ",\"hall\":"; j += m.hallLive ? "true" : "false";
    j += ",\"hallGpio\":"; j += m.hallPin;
    j += ",\"triggers\":"; j += m.hallTriggers;
    j += ",\"spacing\":";
    if (edges >= 2) j += spacing; else j += "null";
    j += ",\"result\":\""; appendEscaped(j, m.result.c_str()); j += "\"}";
  }
  j += "]";

  j += ",\"logSeq\":"; j += logSeq;
  j += ",\"log\":[";
  uint32_t n = min<uint32_t>(logSeq, LOG_LINES);
  for (uint32_t k = 0; k < n; k++) {
    const LogLine& l = logBuf[(logHead - n + k + LOG_LINES) % LOG_LINES];
    char ts[16];
    snprintf(ts, sizeof(ts), "%9.3fs  ", l.ms / 1000.0f);
    if (k) j += ",";
    j += "\""; j += ts; appendEscaped(j, l.text); j += "\"";
  }
  j += "]}";

  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", j);
}

void setupServer() {
  server.on("/", HTTP_GET, []() { server.send(200, "text/html", INDEX_HTML); });
  server.on("/api/status", HTTP_GET, handleStatus);

  server.on("/api/move", HTTP_POST, []() {
    if (rejectDuringSelfTest()) return;
    int m = motorArg();
    long steps = server.arg("steps").toInt();
    if (m == -2 || steps == 0 || labs(steps) > 50L * STEPS_PER_REV)
      return reply(false, "Need m=0..2 or all, and steps (non-zero, at most 50 revs)");
    clearError();
    int started = 0;
    for (int i = 0; i < 3; i++) {
      if (m != -1 && m != i) continue;
      if (startMove(i, steps, maxSpeed, TASK_MOVE)) {
        logf("Motor %d: move %+ld steps", i + 1, steps);
        started++;
      }
    }
    reply(started > 0, started ? "Moving" : "Motor busy");
  });

  server.on("/api/face", HTTP_POST, []() {
    if (rejectDuringSelfTest()) return;
    int m = motorArg();
    long f = server.arg("f").toInt();
    if (m == -2 || f < 0 || f >= FACES) return reply(false, "Need m=0..2 or all, and f=0..9");
    clearError();
    for (int i = 0; i < 3; i++) {
      if (m != -1 && m != i) continue;
      if (gotoFace(i, f)) logf("Motor %d: go to face %ld", i + 1, f);
    }
    reply(true, "Going to face " + String(f));
  });

  server.on("/api/home", HTTP_POST, []() {
    if (rejectDuringSelfTest()) return;
    int m = motorArg();
    if (m == -2) return reply(false, "Need m=0..2 or all");
    clearError();
    int started = 0;
    for (int i = 0; i < 3; i++) {
      if (m != -1 && m != i) continue;
      if (startHome(i)) {
        logf("Motor %d: searching for magnet", i + 1);
        started++;
      }
    }
    reply(started > 0, started ? "Homing" : "Motor busy");
  });

  server.on("/api/zero", HTTP_POST, []() {
    int m = motorArg();
    if (m == -2) return reply(false, "Need m=0..2 or all");
    for (int i = 0; i < 3; i++) {
      if (m != -1 && m != i) continue;
      if (motorBusy(i)) return reply(false, "Motor is moving");
      portENTER_CRITICAL(&motionMux);
      motors[i].pos = 0;
      portEXIT_CRITICAL(&motionMux);
      motors[i].homed = true;
      logf("Motor %d: position set to zero (face 0)", i + 1);
    }
    reply(true, "Zeroed");
  });

  server.on("/api/stop", HTTP_POST, []() {
    stopAll("web");
    reply(true, "Stopped");
  });

  server.on("/api/speed", HTTP_POST, []() {
    if (server.hasArg("sps")) maxSpeed = constrain(server.arg("sps").toFloat(), MIN_SPEED, MAX_SPEED);
    if (server.hasArg("accel")) accel = constrain(server.arg("accel").toFloat(), 100.0f, 20000.0f);
    logf("Speed %d steps/s, accel %d steps/s^2", (int)maxSpeed, (int)accel);
    reply(true, "Speed " + String((int)maxSpeed) + " steps/s, accel " + String((int)accel));
  });

  server.on("/api/hold", HTTP_POST, []() {
    holdTorque = server.arg("on") == "1";
    lastMotionMs = millis();
    logf("Hold torque %s", holdTorque ? "ON" : "off");
    reply(true, holdTorque ? "Holding torque" : "Motors released when idle");
  });

  server.on("/api/led", HTTP_POST, []() {
    String mode = server.arg("mode");
    for (int k = 0; k < 4; k++) {
      if (mode == LED_MODE_NAMES[k]) {
        ledMode = (LedMode)k;
        logf("LED mode: %s", LED_MODE_NAMES[k]);
        return reply(true, "LED " + mode);
      }
    }
    reply(false, "mode must be auto, on, off or blink");
  });

  server.on("/api/pixeltest", HTTP_POST, []() {
    pixelTestStart = millis();
    pixelTestUntil = pixelTestStart + 3200;
    logf("NeoPixel test: red, green, blue, white");
    reply(true, "NeoPixel: red, green, blue, white");
  });

  server.on("/api/selftest", HTTP_POST, []() {
    startSelfTest();
    reply(true, "Self-test started");
  });

  server.on("/api/clearerror", HTTP_POST, []() {
    clearError();
    reply(true, "Error cleared");
  });

  server.onNotFound([]() { server.send(404, "text/plain", "Not found"); });
  server.begin();
}

// ============================================================================
// Setup / loop
// ============================================================================
void setup() {
  // Disable the drivers before anything else.
  pinMode(DRIVER_EN_PIN, OUTPUT);
  digitalWrite(DRIVER_EN_PIN, HIGH);

  Serial.begin(115200);
  delay(300);
  logf("WoodMotors hardware test starting");

  pinMode(PIXEL_POWER_PIN, OUTPUT);
  digitalWrite(PIXEL_POWER_PIN, HIGH);
  setPixel(0, 0, 255);

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  pinMode(BUTTON_PIN, INPUT_PULLUP);

  for (int i = 0; i < 3; i++) {
    Motor& m = motors[i];
    m.stepPin = STEP_PINS[i];
    m.dirPin = DIR_PINS[i];
    m.hallPin = HALL_PINS[i];
    pinMode(m.stepPin, OUTPUT);
    digitalWrite(m.stepPin, LOW);
    pinMode(m.dirPin, OUTPUT);
    digitalWrite(m.dirPin, LOW);
    pinMode(m.hallPin, INPUT_PULLUP);
  }
  delay(5);
  for (int i = 0; i < 3; i++) {
    motors[i].hallLive = digitalRead(motors[i].hallPin) == LOW;
    logf("Hall %d (GPIO%d) at boot: %s", i + 1, motors[i].hallPin,
         motors[i].hallLive ? "MAGNET (if none is near, check wiring)" : "no magnet");
  }
  if (digitalRead(BUTTON_PIN) == LOW) logf("Button reads PRESSED at boot - check wiring if you aren't holding it");

  // Quick LED blink so you can see it works.
  for (int k = 0; k < 3; k++) {
    digitalWrite(LED_PIN, HIGH); delay(120);
    digitalWrite(LED_PIN, LOW);  delay(120);
  }

  stepTimer = timerBegin(1000000);                 // 1 MHz timer clock
  if (stepTimer) {
    timerAttachInterrupt(stepTimer, &onStepTick);
    timerAlarm(stepTimer, 1000000 / TICK_HZ, true, 0);
  } else {
    setError("Could not start the step timer - motors will not move");
  }
  logf("Motion: %ld steps/rev, %ld steps/face", (long)STEPS_PER_REV, (long)STEPS_PER_FACE);

  setupWifi();
  setupServer();
  logf("Ready. Short-press the button for the self-test, hold 1.5 s to stop.");
}

void loop() {
  server.handleClient();
  updateButton();
  updateHallLive();
  updateMotion();
  updateTasks();
  updateSelfTest();
  updateDriverPower();
  updateLed();
  updatePixel();
  checkWifi();
  delay(1);
}
