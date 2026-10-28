/*
  WoodMotors - Weather Drums
  ==========================

  Shows the current temperature and conditions of a chosen city on three wooden
  drums: two number drums (tens and ones of the temperature) and a weather drum.

    * Weather from OpenWeatherMap (current weather API), refreshed on an
      adjustable interval.
    * 8 cities. Pick one on the web page, in Serial Monitor, or step through
      them with the button.
    * Web page at http://woodmotors.local/ shows the weather, what each drum
      shows, settings, drum health, system status and an event log.
    * The onboard NeoPixel shows status (colours below).
    * Motors switch off between moves to stay cool and save power (a setting on
      the web page - turn it off to keep them holding the drums instead).

  Board:     Adafruit Feather ESP32 V2 (Espressif esp32 core 3.3.x)
  Libraries: AccelStepper (Mike McCauley), ArduinoJson 7.x (Benoit Blanchon)
             - both from Tools > Manage Libraries

  Setup
  -----
  1. Get a free API key at https://openweathermap.org/api (new keys can take an
     hour or two to start working). Put it in OWM_API_KEY below, or paste it into
     the web page later.
  2. Put your two Wi-Fi networks below. It tries network 1, then network 2; if
     both fail it starts its own network "WoodMotors" (password woodmotors) at
     http://192.168.4.1/ - the drums still work, but the weather can't update.
  3. Upload and open http://woodmotors.local/ (or the IP shown in Serial Monitor
     at 115200, where "help" lists the commands).

  Button: press = next city, hold 2 s = re-home the drums.

  NeoPixel (highest priority first)
  ---------------------------------
    red blinking   error - the web page says what
    orange         button held
    yellow         homing the drums
    cyan           drums moving
    white          fetching the weather
    blue blinking  no Wi-Fi (connecting or lost)
    purple         own network mode - no internet, weather can't update
    green          showing the current weather

  How the drums are driven
  ------------------------
  Each drum has a magnet. Homing turns the drum forward until the magnet has
  fully passed its Hall sensor and centres on it (0 / sun at the top). The window
  is 90 degrees on, so it shows "windowAtHome" faces from there. All moves go
  forward only. Every time a drum passes its magnet the sketch checks how far its
  step count has drifted: small drifts are corrected, big ones trigger a re-home.
*/

#include <WiFi.h>
#include <NetworkClientSecure.h>
#include <HTTPClient.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <AccelStepper.h>
#include <ArduinoJson.h>
#include <stdarg.h>
#include <time.h>

// ============================================================================
// Settings
// ============================================================================
// Tried in order. Leave a name as "" to skip it.
const char* WIFI_SSID[2]     = {"YOUR_WIFI_SSID",     "BACKUP_WIFI_SSID"};
const char* WIFI_PASSWORD[2] = {"YOUR_WIFI_PASSWORD", "BACKUP_WIFI_PASSWORD"};
const uint32_t WIFI_TRY_MS   = 15000;     // time allowed for each network
const char* HOSTNAME         = "woodmotors";
const char* AP_SSID          = "WoodMotors";
const char* AP_PASSWORD      = "woodmotors";

// OpenWeatherMap API key. A key entered on the web page is stored in flash and
// takes priority over this one.
const char* OWM_API_KEY = "YOUR_OPENWEATHERMAP_API_KEY";

struct City { const char* name; float lat, lon; };
const City CITIES[] = {
  {"San Francisco",   37.7749f, -122.4194f},
  {"New York City",   40.7128f,  -74.0060f},
  {"London",          51.5074f,   -0.1278f},
  {"West Palm Beach", 26.7153f,  -80.0534f},
  {"Seattle",         47.6062f, -122.3321f},
  {"Chicago",         41.8781f,  -87.6298f},
  {"Tokyo",           35.6762f,  139.6503f},
  {"Beijing",         39.9042f,  116.4074f},
};
const int NUM_CITIES = sizeof(CITIES) / sizeof(CITIES[0]);

// Defaults until changed on the web page (then remembered in flash).
const int      DEFAULT_CITY         = 0;      // San Francisco
const bool     DEFAULT_FAHRENHEIT   = true;
const int      DEFAULT_INTERVAL_MIN = 10;     // minutes between weather updates
const uint32_t RETRY_MS             = 60000;  // retry this soon after a failed update

// "Wind" is shown instead of sun / clouds when it is this windy.
const float WINDY_MS = 11.0f;   // sustained wind, m/s (about 25 mph)
const float GUSTY_MS = 17.0f;   // gusts, m/s (about 38 mph)

// ============================================================================
// Hardware
// ============================================================================
const int EN_PIN       = 33;   // shared driver enable, LOW = on
const int LED_PIN      = 26;
const int BUTTON_PIN   = 25;   // to GND, LOW = pressed
const int PIXEL_PIN    = 0;    // onboard NeoPixel
const int PIXEL_POWER  = 2;
const int STEP_PINS[3] = {12, 5, 21};
const int DIR_PINS[3]  = {27, 19, 4};
const int HALL_PINS[3] = {15, 32, 14};   // LOW = magnet

const long STEPS_PER_REV  = 1600;        // 200 full steps x 1/8 microstepping
const int  FACES          = 10;
const long STEPS_PER_FACE = STEPS_PER_REV / FACES;

// Measured with DrumTest.
// Home = centre of the magnet, found from both magnet edges while turning "+".
// "+" = the direction that makes the window count up.
// Face f is centred in the window at:  home + face0Steps + f * STEPS_PER_FACE.
struct DrumConfig {
  const char* name;
  uint8_t stepPin, dirPin, hallPin;
  bool    reverse;       // flip DIR so "+" counts the window up
  float   windowAtHome;  // face in the window when the magnet is centred
  long    face0Steps;    // steps from home to face 0 centred in the window
};

const DrumConfig DRUMS[3] = {
  {"Number 1", 21,  4, 15, true , 2.50f,  -400},   // motor 3, Hall 1
  {"Number 2", 12, 27, 14, true , 2.50f,  -400},   // motor 1, Hall 3
  {"Weather",   5, 19, 32, true , 1.96f,  -314},   // motor 2, Hall 2
};

// Which drum shows what. Swap TENS_DRUM and ONES_DRUM if the digits read backwards.
const int TENS_DRUM    = 0;
const int ONES_DRUM    = 1;
const int WEATHER_DRUM = 2;

// Weather drum faces, in order from the magnet.
enum WeatherFace : uint8_t { W_SUN, W_PARTLY, W_PARTLY_NIGHT, W_MOON, W_SNOW, W_WIND, W_FOG, W_THUNDER, W_RAIN, W_CLOUDY };
const char* WEATHER_FACES[10] = {"Sun", "Partly cloudy", "Partly cloudy (night)", "Moon", "Snow",
                                 "Wind", "Fog", "Thunder", "Rain", "Cloudy"};

const float SPEED            = 600;    // steps/s
const float ACCEL            = 1200;   // steps/s^2
const float HOME_SPEED       = 300;    // steps/s while homing
const float HOME_SEARCH_REVS = 2.2f;   // give up homing after this many turns
const long  DRIFT_FIX_MIN    = 3;      // magnet-pass drift (steps) worth correcting
const long  DRIFT_FIX_MAX    = 60;     // bigger than this = don't trust it, re-home

const uint32_t HALL_DEBOUNCE_US = 1000;
const uint32_t IDLE_RELEASE_MS  = 500;    // motors switch off (EN HIGH) this long after the last move
const uint32_t LONG_PRESS_MS    = 2000;
const int      PIXEL_LEVEL      = 40;     // NeoPixel brightness 0..255

// ============================================================================
// Types and shared state
// ============================================================================
struct DrumCfg { uint8_t motor, hall; bool reverse; float offset; };

enum Task : uint8_t { T_IDLE, T_MOVE, T_HOME_SEEK, T_HOME_RETURN };
const char* TASK_NAMES[] = {"idle", "moving", "homing", "homing"};

// Owned by loop() on core 1.
struct Drum {
  DrumCfg  cfg;
  Task     task = T_IDLE;
  bool     homed = false;
  bool     hallRaw = false, hallOn = false;
  uint32_t rawChangeUs = 0;
  bool     enterValid = false;
  long     enterPos = 0;
  bool     havePass = false, passSeen = false, moveForward = true;
  long     lastErr = 0, lastWidth = 0;
  int      desiredFace = -1;   // what this drum should show
  bool     needsMove = false;  // move to desiredFace when idle
};

// Copy of the drum state for the web / serial side, refreshed every 50 ms.
struct DrumSnap {
  long  pos;
  float offset;
  bool  running, homed, hall, havePass;
  uint8_t task;
  long  lastErr, lastWidth;
  int   desiredFace;
};
struct Snapshot { DrumSnap d[3]; bool motorsOn; };

enum CmdType : uint8_t { C_SHOW, C_FACE, C_JOG, C_HOME, C_STOP_ALL };
struct Cmd {
  CmdType type;
  int8_t  drum;       // 0..2, -1 = all
  int32_t i;          // face / steps
  int8_t  faces[3];   // C_SHOW
};

struct Weather {
  bool     valid;
  int      city;
  int      id;              // OpenWeatherMap condition code
  char     main[16], desc[48], icon[4];
  float    tempC, feelsC, windMs, gustMs;
  int      humidity;
  long     dt, tz;          // observation time (unix) and city UTC offset (s)
  uint32_t fetchedMs;
};

struct Display {            // what the drums should show for a Weather
  int   shown;              // temperature on the number drums, 0..99
  int   face;               // weather drum face
  float temp, feels, wind, gust;   // in the selected units (wind: mph or km/h)
  bool  clamped;
  const char* reason;
};

AccelStepper motors[3] = {
  AccelStepper(AccelStepper::DRIVER, STEP_PINS[0], DIR_PINS[0]),
  AccelStepper(AccelStepper::DRIVER, STEP_PINS[1], DIR_PINS[1]),
  AccelStepper(AccelStepper::DRIVER, STEP_PINS[2], DIR_PINS[2]),
};
Drum drums[3];
Snapshot snap;
Weather wx = {};
portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;   // guards snap, wx, log, error texts, apiKey
QueueHandle_t cmdQueue;
WebServer server(80);
Preferences prefs;

volatile int      cityIdx = DEFAULT_CITY;
volatile bool     useF = DEFAULT_FAHRENHEIT;
volatile int      intervalMin = DEFAULT_INTERVAL_MIN;
char              apiKey[64] = "";
bool              keyFromWeb = false;
volatile bool     fetchNow = true;
volatile bool     fetching = false;
volatile uint32_t nextFetchMs = 0;
volatile uint32_t fetchOk = 0, fetchFail = 0;
bool              settingsDirty = false;
volatile bool     releaseIdle = true;    // switch the motors off between moves

bool        driversOn = false;
bool        apMode = false;
const char* staSsid = nullptr;

enum LedMode : uint8_t { LED_ACTIVITY, LED_ON, LED_OFF };
const char* LED_MODE_NAMES[] = {"activity", "on", "off"};
LedMode  ledMode = LED_ACTIVITY;
bool     ledOn = false;
bool     buttonPressed = false;
uint32_t buttonCount = 0;
const char* pixelName = "off";

char hwError[120] = "";   // drums (homing)
char wxError[120] = "";   // weather updates

// ============================================================================
// Log (both cores write; the web task prints it to Serial)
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

void setErrorText(char* dest, const char* fmt, va_list ap) {
  char buf[120];
  vsnprintf(buf, sizeof(buf), fmt, ap);
  portENTER_CRITICAL(&lock);
  memcpy(dest, buf, sizeof(buf));
  portEXIT_CRITICAL(&lock);
  logf("ERROR: %s", buf);
}

void setHwError(const char* fmt, ...) { va_list ap; va_start(ap, fmt); setErrorText(hwError, fmt, ap); va_end(ap); }
void setWxError(const char* fmt, ...) { va_list ap; va_start(ap, fmt); setErrorText(wxError, fmt, ap); va_end(ap); }

void clearErrorText(char* dest) {
  portENTER_CRITICAL(&lock);
  dest[0] = '\0';
  portEXIT_CRITICAL(&lock);
}

void copyText(char* out, const char* src, size_t n) {
  portENTER_CRITICAL(&lock);
  strlcpy(out, src, n);
  portEXIT_CRITICAL(&lock);
}

bool hasError() { return hwError[0] || wxError[0]; }

// ============================================================================
// Drum maths
// ============================================================================
long wrapSteps(long p, long m) {
  long r = p % m;
  return r < 0 ? r + m : r;
}

// Face in the window as 0.0 .. 9.999 (2.5 = between 2 and 3).
float windowFace(float offset, long pos) {
  float w = fmodf(offset + (float)pos / STEPS_PER_FACE, FACES);
  return w < 0 ? w + FACES : w;
}

int nearestFace(float w) { return ((int)lroundf(w)) % FACES; }

const char* faceLabel(int drum, int face, char* buf, size_t n) {
  if (face < 0) return "-";
  if (drum == WEATHER_DRUM) return WEATHER_FACES[face];
  snprintf(buf, n, "%d", face);
  return buf;
}

// ============================================================================
// Motion - runs in loop() on core 1
// ============================================================================
AccelStepper& mot(int d) { return motors[drums[d].cfg.motor]; }

void startMove(int d, long target, float spd, Task t) {
  Drum& dr = drums[d];
  dr.moveForward = target >= mot(d).currentPosition();
  dr.passSeen = false;
  mot(d).setMaxSpeed(spd);
  mot(d).moveTo(target);
  dr.task = t;
}

// Target that puts `face` in the window. Always forward, except when the drum is
// only a few steps past the face (e.g. after a drift correction): then it steps back.
long faceTarget(int d, int face) {
  long cur = mot(d).currentPosition();
  long offsetSteps = lroundf(drums[d].cfg.offset * STEPS_PER_FACE);
  long delta = wrapSteps(face * STEPS_PER_FACE - offsetSteps - cur, STEPS_PER_REV);
  if (delta > STEPS_PER_REV - STEPS_PER_FACE / 2) delta -= STEPS_PER_REV;
  return cur + delta;
}

void startHome(int d) {
  Drum& dr = drums[d];
  dr.homed = false;
  dr.enterValid = false;   // need a complete magnet pass during this move
  long cur = mot(d).currentPosition();
  startMove(d, cur + lroundf(HOME_SEARCH_REVS * STEPS_PER_REV), HOME_SPEED, T_HOME_SEEK);
  logf("%s: homing", DRUMS[d].name);
}

void processCommands() {
  Cmd c;
  while (xQueueReceive(cmdQueue, &c, 0) == pdTRUE) {
    if (c.type == C_STOP_ALL) {
      for (int d = 0; d < 3; d++) {
        mot(d).stop();
        drums[d].needsMove = false;
        if (drums[d].task != T_IDLE) drums[d].task = T_MOVE;   // cancels homing
      }
      logf("Stop");
      continue;
    }
    for (int d = 0; d < 3; d++) {
      if (c.drum >= 0 && c.drum != d) continue;
      Drum& dr = drums[d];
      switch (c.type) {
        case C_SHOW:
          if (dr.desiredFace != c.faces[d] || mot(d).isRunning() || dr.task != T_IDLE) {
            dr.desiredFace = c.faces[d];
            dr.needsMove = true;
          }
          break;
        case C_FACE:
          dr.desiredFace = c.i;
          dr.needsMove = true;
          break;
        case C_JOG:
          startMove(d, mot(d).currentPosition() + c.i, SPEED, T_MOVE);
          dr.needsMove = false;
          dr.desiredFace = -1;   // so "show weather again" moves it back
          break;
        case C_HOME:
          startHome(d);
          break;
        default:
          break;
      }
    }
  }
}

// Move idle drums to the face they should show.
void updateMoves() {
  for (int d = 0; d < 3; d++) {
    Drum& dr = drums[d];
    if (!dr.needsMove || dr.task != T_IDLE || mot(d).isRunning()) continue;
    dr.needsMove = false;
    if (dr.desiredFace < 0) continue;
    long t = faceTarget(d, dr.desiredFace);
    if (t != mot(d).currentPosition()) startMove(d, t, SPEED, T_MOVE);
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
    dr.enterPos = p;
    dr.enterValid = true;
    return;
  }
  if (!dr.enterValid) return;
  dr.enterValid = false;
  long width = labs(p - dr.enterPos);
  if (width < 2) return;   // drum wasn't turning
  long centre = (p + dr.enterPos) / 2;
  dr.lastWidth = width;

  if (dr.task == T_HOME_SEEK) {
    mot(d).setCurrentPosition(p - centre);   // magnet centre = position 0 (also stops the motor)
    startMove(d, 0, HOME_SPEED, T_HOME_RETURN);
    dr.homed = true;
    dr.havePass = false;
  } else if (dr.homed) {
    dr.lastErr = wrapSteps(centre + STEPS_PER_REV / 2, STEPS_PER_REV) - STEPS_PER_REV / 2;
    dr.havePass = true;
    dr.passSeen = true;
  }
}

void updateTasks() {
  for (int d = 0; d < 3; d++) {
    Drum& dr = drums[d];
    if (dr.task == T_IDLE || mot(d).isRunning()) continue;
    Task done = dr.task;
    dr.task = T_IDLE;
    long pos = mot(d).currentPosition();
    char buf[8];

    switch (done) {
      case T_HOME_SEEK:
        setHwError("%s drum: magnet not found - check Hall sensor GPIO%d and the magnet", DRUMS[d].name,
                   HALL_PINS[dr.cfg.hall]);
        dr.needsMove = true;   // still try to show something
        break;

      case T_HOME_RETURN: {
        logf("%s: homed (magnet %ld steps wide)", DRUMS[d].name, dr.lastWidth);
        dr.needsMove = true;
        bool all = true;
        for (int k = 0; k < 3; k++) all = all && drums[k].homed;
        if (all) clearErrorText(hwError);
        break;
      }

      case T_MOVE:
        // Drift check: a forward move that passed the magnet tells us how far off we are.
        if (dr.homed && dr.passSeen && dr.moveForward) {
          long e = dr.lastErr;
          if (labs(e) > DRIFT_FIX_MAX) {
            logf("%s: off by %+ld steps at the magnet - re-homing", DRUMS[d].name, e);
            startHome(d);
            break;
          }
          if (labs(e) >= DRIFT_FIX_MIN) {
            mot(d).setCurrentPosition(pos - e);
            dr.needsMove = true;
            logf("%s: corrected %+ld steps of drift", DRUMS[d].name, e);
            break;
          }
        }
        logf("%s: showing %s", DRUMS[d].name,
             faceLabel(d, nearestFace(windowFace(dr.cfg.offset, pos)), buf, sizeof(buf)));
        break;

      default:
        break;
    }
  }
}

void updateDrivers(bool anyRun) {
  static uint32_t lastRunMs = 0;
  uint32_t now = millis();
  if (anyRun) lastRunMs = now;
  bool want = anyRun || !releaseIdle || now - lastRunMs < IDLE_RELEASE_MS;
  if (want == driversOn) return;
  digitalWrite(EN_PIN, want ? LOW : HIGH);
  driversOn = want;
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
    o.pos = mot(d).currentPosition();
    o.offset = dr.cfg.offset;
    o.running = mot(d).isRunning();
    o.homed = dr.homed;
    o.hall = dr.hallOn;
    o.havePass = dr.havePass;
    o.task = dr.task;
    o.lastErr = dr.lastErr;
    o.lastWidth = dr.lastWidth;
    o.desiredFace = dr.desiredFace;
  }
  s.motorsOn = driversOn;
  portENTER_CRITICAL(&lock);
  snap = s;
  portEXIT_CRITICAL(&lock);
}

Snapshot getSnapshot() {
  portENTER_CRITICAL(&lock);
  Snapshot s = snap;
  portEXIT_CRITICAL(&lock);
  return s;
}

// ============================================================================
// Weather
// ============================================================================
Weather getWeather() {
  portENTER_CRITICAL(&lock);
  Weather w = wx;
  portEXIT_CRITICAL(&lock);
  return w;
}

// OpenWeatherMap condition codes -> our 10 weather faces.
// https://openweathermap.org/weather-conditions
int weatherFace(const Weather& w, const char** reason) {
  int id = w.id;
  bool night = w.icon[2] == 'n';
  bool windy = w.windMs >= WINDY_MS || w.gustMs >= GUSTY_MS;
  if (id >= 200 && id < 300) { *reason = "thunderstorm"; return W_THUNDER; }
  if (id >= 300 && id < 400) { *reason = "drizzle"; return W_RAIN; }
  if (id == 511)             { *reason = "freezing rain"; return W_SNOW; }
  if (id >= 500 && id < 600) { *reason = "rain"; return W_RAIN; }
  if (id >= 600 && id < 700) { *reason = "snow / sleet"; return W_SNOW; }
  if (id == 771 || id == 781) { *reason = "squalls / tornado"; return W_WIND; }
  if (id >= 700 && id < 800) { *reason = "mist / haze / fog / smoke / dust"; return W_FOG; }
  if (windy)                 { *reason = "clear or cloudy, but strong wind"; return W_WIND; }
  if (id == 800)             { *reason = night ? "clear sky at night" : "clear sky"; return night ? W_MOON : W_SUN; }
  if (id == 801 || id == 802) {
    *reason = night ? "few / scattered clouds at night" : "few / scattered clouds";
    return night ? W_PARTLY_NIGHT : W_PARTLY;
  }
  *reason = "broken / overcast clouds";
  return W_CLOUDY;
}

Display computeDisplay(const Weather& w) {
  Display v;
  bool f = useF;
  v.temp  = f ? w.tempC * 9 / 5 + 32 : w.tempC;
  v.feels = f ? w.feelsC * 9 / 5 + 32 : w.feelsC;
  v.wind  = w.windMs * (f ? 2.237f : 3.6f);
  v.gust  = w.gustMs * (f ? 2.237f : 3.6f);
  long t = lroundf(v.temp);
  v.shown = constrain(t, 0L, 99L);   // two drums: 00..99, no minus sign
  v.clamped = v.shown != t;
  v.face = weatherFace(w, &v.reason);
  return v;
}

// Tell the drums to show the latest weather (safe to call from any task).
void showWeather() {
  Weather w = getWeather();
  if (!w.valid) return;
  Display v = computeDisplay(w);
  Cmd c = {};
  c.type = C_SHOW;
  c.drum = -1;
  c.faces[TENS_DRUM] = v.shown / 10;
  c.faces[ONES_DRUM] = v.shown % 10;
  c.faces[WEATHER_DRUM] = v.face;
  xQueueSend(cmdQueue, &c, 0);
}

// 1 = ok, 0 = failed, -1 = city changed while fetching (ignore)
int fetchWeather(int city, const char* key) {
  char url[200];
  snprintf(url, sizeof(url),
           "https://api.openweathermap.org/data/2.5/weather?lat=%.4f&lon=%.4f&units=metric&appid=%s",
           CITIES[city].lat, CITIES[city].lon, key);

  NetworkClientSecure client;
  client.useBuiltinCACertBundle();   // verify the server with the core's root certificates
  HTTPClient http;
  http.setTimeout(10000);
  if (!http.begin(client, url)) {
    setWxError("Could not start the weather request");
    return 0;
  }
  int code = http.GET();
  if (code != HTTP_CODE_OK) {
    if (code == 401) setWxError("OpenWeatherMap rejected the API key (new keys can take 1-2 hours to activate)");
    else if (code < 0) setWxError("Weather request failed: %s", http.errorToString(code).c_str());
    else setWxError("Weather request failed: HTTP %d", code);
    http.end();
    return 0;
  }
  String body = http.getString();
  http.end();

  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, body);
  if (err) {
    setWxError("Weather data unreadable (%s)", err.c_str());
    return 0;
  }
  Weather w = {};
  w.city = city;
  w.id = doc["weather"][0]["id"] | 0;
  strlcpy(w.main, doc["weather"][0]["main"] | "", sizeof(w.main));
  strlcpy(w.desc, doc["weather"][0]["description"] | "", sizeof(w.desc));
  strlcpy(w.icon, doc["weather"][0]["icon"] | "", sizeof(w.icon));
  w.tempC = doc["main"]["temp"] | NAN;
  w.feelsC = doc["main"]["feels_like"] | w.tempC;
  w.humidity = doc["main"]["humidity"] | 0;
  w.windMs = doc["wind"]["speed"] | 0.0f;
  w.gustMs = doc["wind"]["gust"] | 0.0f;
  w.dt = doc["dt"] | 0L;
  w.tz = doc["timezone"] | 0L;
  if (w.id == 0 || isnan(w.tempC)) {
    setWxError("Weather data incomplete");
    return 0;
  }
  if (city != cityIdx) return -1;
  w.valid = true;
  w.fetchedMs = millis();
  portENTER_CRITICAL(&lock);
  wx = w;
  portEXIT_CRITICAL(&lock);
  return 1;
}

// Runs on core 0. HTTPS requests take a second or two, so they get their own
// task and never hold up the web page or the motors.
void weatherTask(void*) {
  for (;;) {
    uint32_t now = millis();
    if ((fetchNow || (int32_t)(now - nextFetchMs) >= 0) && !apMode && WiFi.isConnected()) {
      fetchNow = false;
      char key[64];
      copyText(key, apiKey, sizeof(key));
      int city = cityIdx;
      if (!key[0]) {
        setWxError("No OpenWeatherMap API key - add one under Settings");
        nextFetchMs = now + RETRY_MS;
      } else {
        fetching = true;
        int r = fetchWeather(city, key);
        fetching = false;
        if (r > 0) {
          fetchOk = fetchOk + 1;
          clearErrorText(wxError);
          Weather w = getWeather();
          Display v = computeDisplay(w);
          logf("%s: %.1f %s, %s (code %d) -> drums %02d / %s", CITIES[city].name, v.temp, useF ? "F" : "C", w.desc,
               w.id, v.shown, WEATHER_FACES[v.face]);
          showWeather();
          nextFetchMs = millis() + intervalMin * 60000UL;
        } else if (r == 0) {
          fetchFail = fetchFail + 1;
          nextFetchMs = millis() + min<uint32_t>(intervalMin * 60000UL, RETRY_MS);
        }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(250));
  }
}

void selectCity(int c) {
  c = ((c % NUM_CITIES) + NUM_CITIES) % NUM_CITIES;
  cityIdx = c;
  portENTER_CRITICAL(&lock);
  wx.valid = false;
  portEXIT_CRITICAL(&lock);
  fetchNow = true;
  settingsDirty = true;
  logf("City: %s", CITIES[c].name);
}

// ============================================================================
// Settings (flash)
// ============================================================================
void loadSettings() {
  prefs.begin("weatherdrums", false);
  cityIdx = constrain((int)prefs.getUChar("city", DEFAULT_CITY), 0, NUM_CITIES - 1);
  useF = prefs.getBool("useF", DEFAULT_FAHRENHEIT);
  intervalMin = constrain((int)prefs.getUShort("interval", DEFAULT_INTERVAL_MIN), 1, 180);
  ledMode = (LedMode)min<uint8_t>(prefs.getUChar("led", LED_ACTIVITY), LED_OFF);
  releaseIdle = prefs.getBool("release", true);
  String k = prefs.getString("apikey", "");
  keyFromWeb = k.length() > 0;
  if (keyFromWeb) strlcpy(apiKey, k.c_str(), sizeof(apiKey));
  else if (strcmp(OWM_API_KEY, "YOUR_OPENWEATHERMAP_API_KEY") != 0) strlcpy(apiKey, OWM_API_KEY, sizeof(apiKey));
}

// Writing flash briefly pauses both cores, so only save while the drums are still.
void saveSettingsIfDirty() {
  if (!settingsDirty) return;
  Snapshot s = getSnapshot();
  for (int d = 0; d < 3; d++) if (s.d[d].running) return;
  settingsDirty = false;
  char key[64];
  copyText(key, apiKey, sizeof(key));
  prefs.putUChar("city", cityIdx);
  prefs.putBool("useF", useF);
  prefs.putUShort("interval", intervalMin);
  prefs.putUChar("led", ledMode);
  prefs.putBool("release", releaseIdle);
  prefs.putString("apikey", keyFromWeb ? key : "");
}

// ============================================================================
// Button, LED, NeoPixel (web task, core 0)
// ============================================================================
void pushCmd(CmdType type, int drum = -1, int32_t i = 0) {
  Cmd c = {};
  c.type = type;
  c.drum = drum;
  c.i = i;
  xQueueSend(cmdQueue, &c, 0);
}

void rehomeAll() {
  clearErrorText(hwError);
  pushCmd(C_HOME, -1);
}

bool blinkPhase(uint32_t periodMs) { return (millis() % periodMs) < periodMs / 2; }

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
    } else if (!longFired) {
      selectCity(cityIdx + 1);
    }
  }
  if (stable && !longFired && now - pressMs >= LONG_PRESS_MS) {
    longFired = true;
    logf("Button held: re-homing");
    rehomeAll();
  }
}

void updateLed() {
  Snapshot s = getSnapshot();
  bool moving = s.d[0].running || s.d[1].running || s.d[2].running;
  bool on = ledMode == LED_ON || (ledMode == LED_ACTIVITY && (fetching || moving || buttonPressed));
  if (on == ledOn) return;
  ledOn = on;
  digitalWrite(LED_PIN, on ? HIGH : LOW);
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
  bool homing = false, moving = false;
  for (int d = 0; d < 3; d++) {
    if (s.d[d].task == T_HOME_SEEK || s.d[d].task == T_HOME_RETURN) homing = true;
    if (s.d[d].running) moving = true;
  }
  if (hasError())                 setPixel("red - error", blinkPhase(600) ? 255 : 0, 0, 0);
  else if (buttonPressed)         setPixel("orange - button", 255, 100, 0);
  else if (homing)                setPixel("yellow - homing", 255, 200, 0);
  else if (moving)                setPixel("cyan - moving", 0, 200, 255);
  else if (fetching)              setPixel("white - fetching weather", 255, 255, 255);
  else if (apMode)                setPixel("purple - no internet", 140, 0, 255);
  else if (!WiFi.isConnected())   setPixel("blue - no Wi-Fi", 0, 0, blinkPhase(800) ? 255 : 0);
  else if (getWeather().valid)    setPixel("green - showing weather", 0, 255, 0);
  else                            setPixel("white - waiting for weather", 255, 255, 255);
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
  Weather w = getWeather();
  Snapshot s = getSnapshot();
  Serial.println("------------------------------------------------------------");
  Serial.printf("City: %s | units %s | update every %d min | API key %s\n", CITIES[cityIdx].name,
                useF ? "F" : "C", (int)intervalMin, apiKey[0] ? "set" : "MISSING");
  if (w.valid) {
    Display v = computeDisplay(w);
    Serial.printf("Weather: %.1f %s (feels %.1f), %s, code %d, wind %.0f %s -> drums %02d / %s (%s)%s\n", v.temp,
                  useF ? "F" : "C", v.feels, w.desc, w.id, v.wind, useF ? "mph" : "km/h", v.shown,
                  WEATHER_FACES[v.face], v.reason, v.clamped ? " [temperature clamped to 0-99]" : "");
  } else {
    Serial.println("Weather: none yet");
  }
  for (int d = 0; d < 3; d++) {
    const DrumSnap& o = s.d[d];
    char buf[8];
    Serial.printf("%-8s shows %-22s %s | %s | magnet %s", DRUMS[d].name,
                  faceLabel(d, nearestFace(windowFace(o.offset, o.pos)), buf, sizeof(buf)),
                  o.homed ? "homed" : "NOT homed", TASK_NAMES[o.task], o.hall ? "yes" : "no");
    if (o.havePass) Serial.printf(" | last drift %+ld", o.lastErr);
    Serial.println();
  }
  Serial.printf("Wi-Fi: %s | motors %s (%s) | button %s | LED %s | NeoPixel %s\n",
                apMode ? "own network" : (WiFi.isConnected() ? staSsid : "disconnected"), s.motorsOn ? "on" : "off",
                releaseIdle ? "off between moves" : "always on",
                buttonPressed ? "pressed" : "released", ledOn ? "on" : "off", pixelName);
  if (hwError[0]) Serial.printf("ERROR: %s\n", hwError);
  if (wxError[0]) Serial.printf("ERROR: %s\n", wxError);
  Serial.println("------------------------------------------------------------");
}

void printHelp() {
  Serial.println("Commands:");
  Serial.println("  status            weather, drums and system status");
  Serial.println("  city <1-8>        choose a city (no number = list)     next   next city");
  Serial.println("  update            fetch the weather now");
  Serial.println("  units f|c         Fahrenheit or Celsius");
  Serial.println("  interval <min>    minutes between updates (1-180)");
  Serial.println("  home              re-home the drums                    stop   stop the drums");
  Serial.println("  motors idle|hold  switch motors off between moves, or keep them holding");
  Serial.println("  key <api key>     set the OpenWeatherMap API key");
}

void handleSerialLine(char* line) {
  char w0[12] = "", w1[64] = "";
  int n = sscanf(line, "%11s %63s", w0, w1);
  if (n <= 0) return;
  for (char* p = w0; *p; p++) *p = tolower(*p);

  if (!strcmp(w0, "help") || !strcmp(w0, "?")) printHelp();
  else if (!strcmp(w0, "status")) printStatus();
  else if (!strcmp(w0, "next")) selectCity(cityIdx + 1);
  else if (!strcmp(w0, "update")) fetchNow = true;
  else if (!strcmp(w0, "home")) rehomeAll();
  else if (!strcmp(w0, "stop")) pushCmd(C_STOP_ALL);
  else if (!strcmp(w0, "city")) {
    int c = atoi(w1);
    if (c >= 1 && c <= NUM_CITIES) selectCity(c - 1);
    else for (int k = 0; k < NUM_CITIES; k++) Serial.printf("  %d  %s\n", k + 1, CITIES[k].name);
  } else if (!strcmp(w0, "units") && n == 2) {
    useF = tolower(w1[0]) != 'c';
    settingsDirty = true;
    showWeather();
    logf("Units: %s", useF ? "Fahrenheit" : "Celsius");
  } else if (!strcmp(w0, "interval") && n == 2) {
    intervalMin = constrain(atoi(w1), 1, 180);
    settingsDirty = true;
    logf("Update every %d min", (int)intervalMin);
  } else if (!strcmp(w0, "motors") && n == 2) {
    releaseIdle = tolower(w1[0]) != 'h';
    settingsDirty = true;
    logf("Motors: %s", releaseIdle ? "off between moves" : "always on (holding)");
  } else if (!strcmp(w0, "key") && n == 2) {
    copyText(apiKey, w1, sizeof(apiKey));
    keyFromWeb = true;
    settingsDirty = true;
    fetchNow = true;
    logf("API key set");
  } else {
    Serial.println("Unknown command - type help");
  }
}

void handleSerialInput() {
  static char line[96];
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
<title>WoodMotors</title>
<style>
:root{--bg:#16120e;--card:#211b15;--line:#3a3027;--ink:#f2e8db;--mute:#a39282;--acc:#dba35e;--ok:#63c46e;--bad:#e5584c;--warn:#e7be52;--wood:#8a5a2f}
*{box-sizing:border-box}
body{margin:0;font:14px/1.45 system-ui,-apple-system,Segoe UI,sans-serif;background:var(--bg);color:var(--ink)}
header{position:sticky;top:0;z-index:5;background:rgba(22,18,14,.95);backdrop-filter:blur(6px);border-bottom:1px solid var(--line);padding:10px 18px;display:flex;align-items:center;justify-content:space-between;gap:10px;flex-wrap:wrap}
.brand{font-size:18px;font-weight:700;letter-spacing:.02em}
.brand span{color:var(--mute);font-weight:400;font-size:13px;margin-left:6px}
.pill{display:inline-flex;align-items:center;gap:7px;padding:4px 11px;border-radius:99px;background:#2a221b;border:1px solid var(--line);font-size:12px}
.pill i{width:10px;height:10px;border-radius:50%;background:#555}
main{max-width:1180px;margin:0 auto;padding:18px;display:grid;gap:16px;grid-template-columns:repeat(auto-fit,minmax(340px,1fr))}
.card{background:var(--card);border:1px solid var(--line);border-radius:12px;padding:16px;min-width:0}
.wide{grid-column:1/-1}
h2{margin:0 0 12px;font-size:12px;color:var(--acc);text-transform:uppercase;letter-spacing:.08em;display:flex;justify-content:space-between;align-items:center}
h2 small{color:var(--mute);text-transform:none;letter-spacing:0;font-weight:400}
.row{display:flex;justify-content:space-between;align-items:center;gap:12px;padding:6px 0;border-bottom:1px solid #2c241d}
.row:last-child{border-bottom:0}
.row>span:first-child{color:var(--mute)}
.row>span:last-child{text-align:right}
button{background:#3a3027;color:var(--ink);border:1px solid #574838;border-radius:7px;padding:7px 12px;font:inherit;cursor:pointer}
button:hover{border-color:var(--acc)}
button.pri{background:var(--acc);border-color:var(--acc);color:#1d160f;font-weight:600}
button.sm{padding:4px 8px;font-size:12px}
input,select{background:#16120e;color:var(--ink);border:1px solid #574838;border-radius:7px;padding:6px 8px;font:inherit}
.seg{display:inline-flex;border:1px solid #574838;border-radius:7px;overflow:hidden}
.seg button{border:0;border-radius:0;padding:6px 12px}
.seg button.on{background:var(--acc);color:#1d160f;font-weight:600}
.btns{display:flex;flex-wrap:wrap;gap:6px;margin-top:12px}
.hero{display:grid;grid-template-columns:minmax(260px,1fr) auto;gap:20px;align-items:center}
@media(max-width:720px){.hero{grid-template-columns:1fr}}
.hero select{font-size:16px;font-weight:600;padding:7px 10px}
.temp{font-size:76px;font-weight:700;line-height:1;margin:14px 0 4px}
.temp small{font-size:30px;color:var(--mute);font-weight:500;margin-left:2px}
.cond{font-size:22px;font-weight:600}
.sub{color:var(--mute);margin-top:4px}
.drums{display:flex;gap:10px;justify-content:center;flex-wrap:wrap}
.drum{text-align:center;width:128px}
.drum svg{width:128px;height:128px}
.drum .cap{font-size:12px;color:var(--mute);text-transform:uppercase;letter-spacing:.06em}
.drum .val{font-size:15px;font-weight:600;min-height:22px}
.drumc{fill:var(--wood);stroke:#4d3219;stroke-width:3}
.seg2{stroke:#5b3b1d;stroke-width:1.5}
.fl{fill:#f7e7cf;font-size:24px;font-weight:700}.fl.w{font-size:19px}.fl.cur{fill:#fff2a8}
.rot{transition:transform .5s ease-out}
.hub{fill:#4d3219}.win{fill:none;stroke:var(--acc);stroke-width:5}
.tag{display:inline-block;padding:1px 7px;border-radius:99px;font-size:11px;border:1px solid var(--line)}
.ok{color:var(--ok)}.bad{color:var(--bad)}.warn{color:var(--warn)}
.dot{display:inline-block;width:10px;height:10px;border-radius:50%;background:#4a4038;margin-right:6px;vertical-align:-1px}
.dot.on{background:var(--warn);box-shadow:0 0 6px var(--warn)}
table{width:100%;border-collapse:collapse}td,th{padding:7px 6px;border-bottom:1px solid #2c241d;text-align:left}
th{color:var(--mute);font-weight:500;font-size:12px}
details summary{cursor:pointer;color:var(--acc);font-size:12px;text-transform:uppercase;letter-spacing:.08em;margin-top:12px}
.faces{display:flex;flex-wrap:wrap;gap:4px}
.banner{display:none;grid-column:1/-1;background:#47201b;border:1px solid var(--bad);color:#ffd9d4;padding:10px 14px;border-radius:10px}
.banner button{float:right;margin-left:10px}
#log{font:12px/1.5 ui-monospace,Menlo,Consolas,monospace;background:#110e0b;border-radius:8px;padding:10px;max-height:300px;overflow:auto;white-space:pre-wrap;margin:10px 0 0}
#toast{position:fixed;left:50%;bottom:18px;transform:translateX(-50%);background:#3a3027;border:1px solid var(--acc);padding:8px 14px;border-radius:8px;opacity:0;transition:opacity .2s;pointer-events:none;z-index:9}
#toast.show{opacity:1}
.note{color:var(--mute);font-size:12px;margin:10px 0 0}
</style></head><body>
<header>
  <div class="brand">WoodMotors<span>weather drums</span></div>
  <span class="pill"><i id="pdot"></i><span id="ptxt">connecting...</span></span>
</header>
<main>
  <div class="banner" id="err"><button class="sm" onclick="cmd('a=clearerr')">Dismiss</button><b>Problem:</b> <span id="errtxt"></span></div>

  <section class="card wide hero">
    <div>
      <select id="city" onchange="cmd('a=city&v='+this.value)"></select>
      <div class="temp"><span id="tval">--</span><small id="tunit"></small></div>
      <div class="cond"><span id="cicon"></span> <span id="cname">Waiting for weather</span></div>
      <div class="sub" id="cdesc"></div>
      <div class="sub" id="cmeta"></div>
      <div class="sub" id="cupd"></div>
      <div class="btns"><button class="pri" onclick="cmd('a=update')">Update now</button><button onclick="cmd('a=next')">Next city &#9656;</button></div>
    </div>
    <div class="drums" id="drums"></div>
  </section>

  <section class="card">
    <h2>Settings</h2>
    <div class="row"><span>Units</span><span class="seg"><button id="uF" onclick="cmd('a=units&v=F')">&deg;F</button><button id="uC" onclick="cmd('a=units&v=C')">&deg;C</button></span></div>
    <div class="row"><span>Update every</span><span><input type="number" id="intv" min="1" max="180" style="width:70px" onchange="cmd('a=interval&v='+this.value)"> min</span></div>
    <div class="row"><span>OpenWeatherMap key</span><span id="keyst"></span></div>
    <div class="row"><span></span><span><input type="password" id="key" placeholder="paste a new key" style="width:190px"> <button class="sm" onclick="saveKey()">Save</button></span></div>
    <div class="row"><span>Motors between moves</span><span class="seg"><button id="rOff" onclick="cmd('a=release&v=1')">Off</button><button id="rOn" onclick="cmd('a=release&v=0')">Hold</button></span></div>
    <div class="row"><span>LED</span><span><select id="ledm" onchange="cmd('a=led&v='+this.value)"><option value="activity">on while busy</option><option value="on">always on</option><option value="off">off</option></select></span></div>
    <p class="note">Motors <b>Off</b> saves power and keeps them cool; <b>Hold</b> keeps the drums locked in place but the motors run warm.<br>
    Button: press = next city, hold 2 s = re-home the drums. Settings are remembered after a restart.</p>
  </section>

  <section class="card">
    <h2>Weather details <small id="wsrc"></small></h2>
    <div class="row"><span>Conditions</span><span id="dcond">-</span></div>
    <div class="row"><span>Temperature / feels like</span><span id="dtemp">-</span></div>
    <div class="row"><span>Humidity</span><span id="dhum">-</span></div>
    <div class="row"><span>Wind / gusts</span><span id="dwind">-</span></div>
    <div class="row"><span>Observed (local time)</span><span id="dtime">-</span></div>
    <div class="row"><span>Weather drum</span><span id="dmap">-</span></div>
    <div class="row"><span>Updates OK / failed</span><span id="dcount">-</span></div>
  </section>

  <section class="card">
    <h2>Drums <small id="mpow"></small></h2>
    <table id="dt"></table>
    <div class="btns"><button onclick="cmd('a=home')">Re-home drums</button><button onclick="cmd('a=show')">Show weather again</button><button onclick="cmd('a=stop')">Stop</button></div>
    <details><summary>Manual control</summary><div id="manual"></div>
      <p class="note">Manual faces stay until the next weather update.</p></details>
  </section>

  <section class="card">
    <h2>System</h2>
    <div class="row"><span>Wi-Fi</span><span id="net">-</span></div>
    <div class="row"><span>Address</span><span id="ip">-</span></div>
    <div class="row"><span>Signal</span><span id="rssi">-</span></div>
    <div class="row"><span>Uptime</span><span id="up">-</span></div>
    <div class="row"><span>Free memory</span><span id="heap">-</span></div>
    <div class="row"><span>Button</span><span><span class="dot" id="btnd"></span><span id="btn">-</span></span></div>
    <div class="row"><span>LED</span><span><span class="dot" id="ledd"></span><span id="led">-</span></span></div>
    <div class="row"><span>NeoPixel</span><span id="pix">-</span></div>
    <details><summary>NeoPixel colours</summary><p class="note">Red blinking = problem &middot; orange = button &middot; yellow = homing &middot; cyan = moving &middot; white = fetching weather &middot; blue blinking = no Wi-Fi &middot; purple = no internet (own network) &middot; green = showing the weather</p></details>
  </section>

  <section class="card wide">
    <details open><summary>Event log</summary><pre id="log"></pre></details>
  </section>
</main>
<div id="toast"></div>
<script>
const WX=['☀️','⛅','\u{1F319}☁️','\u{1F319}','❄️','\u{1F4A8}','\u{1F32B}️','⛈️','\u{1F327}️','☁️'];
const WXN=['Sun','Partly cloudy','Partly cloudy (night)','Moon','Snow','Wind','Fog','Thunder','Rain','Cloudy'];
const PIX={red:'#e5584c',orange:'#ff8c00',yellow:'#ffd000',cyan:'#00c8ff',white:'#f4f4f4',blue:'#3d7bff',purple:'#8a2be2',green:'#3ccf4e'};
let S=null,built=false,logSeq=-1,tt,busy=false;
const $=id=>document.getElementById(id);
const isWx=i=>S.drums[i].weather;
const label=(i,f)=>f<0?'-':(isWx(i)?WX[f]:String(f));
const cap=s=>s?s[0].toUpperCase()+s.slice(1):'';
function toast(m){const t=$('toast');t.textContent=m;t.className='show';clearTimeout(tt);tt=setTimeout(()=>t.className='',2000)}
function cmd(q){return fetch('/cmd?'+q).then(r=>r.json()).then(j=>{toast(j.msg);poll()}).catch(()=>toast('Request failed'))}
function saveKey(){const k=$('key').value.trim();cmd('a=key&v='+encodeURIComponent(k));$('key').value=''}
function ago(s){return s<60?s+' s':s<3600?Math.round(s/60)+' min':(s/3600).toFixed(1)+' h'}

function svg(i){
  let g='';
  for(let k=0;k<10;k++){
    g+=`<line class="seg2" x1="0" y1="-46" x2="0" y2="-100" transform="rotate(${(k+.5)*36})"/>`;
    g+=`<g transform="rotate(${k*36})"><text id="fl${i}_${k}" class="fl${isWx(i)?' w':''}" y="-73" text-anchor="middle" dominant-baseline="central">${label(i,k)}</text></g>`;
  }
  return `<svg viewBox="-122 -122 244 244"><g id="rot${i}" class="rot"><circle class="drumc" r="100"/>${g}<circle class="hub" r="16"/></g>
    <path class="win" d="M103,-23 L118,-23 L118,23 L103,23"/></svg>`;
}
function build(){
  $('city').innerHTML=S.cities.map((c,i)=>`<option value="${i}">${c}</option>`).join('');
  $('drums').innerHTML=S.drums.map((d,i)=>`<div class="drum">${svg(i)}<div class="cap">${d.role}</div><div class="val" id="dv${i}"></div></div>`).join('');
  $('manual').innerHTML=S.drums.map((d,i)=>{let b='';for(let k=0;k<10;k++)b+=`<button class="sm" title="${d.weather?WXN[k]:k}" onclick="cmd('a=face&d=${i}&f=${k}')">${label(i,k)}</button>`;
    return `<div style="margin-top:10px"><b>${d.role}</b><div class="faces">${b}<button class="sm" onclick="cmd('a=jog&d=${i}&steps=1')">+1 step</button><button class="sm" onclick="cmd('a=jog&d=${i}&steps=10')">+10</button></div></div>`}).join('');
  built=true;
}
function render(){
  if(!built)build();
  const errs=[S.hwError,S.wxError].filter(Boolean);
  $('err').style.display=errs.length?'block':'none';$('errtxt').textContent=errs.join(' — ');
  const pc=S.pixel.split(' ')[0];$('pdot').style.background=PIX[pc]||'#555';$('ptxt').textContent=S.pixel.replace(/^\w+ - /,'');
  if(document.activeElement!==$('city'))$('city').value=S.city;
  const w=S.weather,u='°'+S.units;
  $('tunit').textContent=u;
  if(w.valid){
    $('tval').textContent=Math.round(w.temp);$('cicon').textContent=WX[w.face];$('cname').textContent=WXN[w.face];
    $('cdesc').textContent=cap(w.desc)+(w.clamped?' — drums show '+String(w.shown).padStart(2,'0')+' (they can only show 00-99)':'');
    $('cmeta').textContent=`Feels like ${Math.round(w.feels)}${u} · humidity ${w.humidity}% · wind ${Math.round(w.wind)} ${S.windUnit}`;
    $('cupd').textContent=`Updated ${ago(w.age)} ago · next update in ${ago(S.nextIn)}`;
    $('dcond').textContent=`${w.main} (code ${w.id})`;
    $('dtemp').textContent=`${w.temp.toFixed(1)}${u} / ${w.feels.toFixed(1)}${u}`;
    $('dhum').textContent=w.humidity+'%';
    $('dwind').textContent=`${Math.round(w.wind)} / ${Math.round(w.gust)} ${S.windUnit}`;
    $('dtime').textContent=w.localTime;
    $('dmap').textContent=`${WX[w.face]} ${WXN[w.face]} — ${w.reason}`;
  }else{
    $('tval').textContent='--';$('cicon').textContent='';$('cname').textContent=S.fetching?'Fetching weather…':'Waiting for weather';
    $('cdesc').textContent='';$('cmeta').textContent='';$('cupd').textContent=S.nextIn>0?'Next try in '+ago(S.nextIn):'';
    ['dcond','dtemp','dhum','dwind','dtime','dmap'].forEach(id=>$(id).textContent='-');
  }
  $('wsrc').textContent=S.cities[S.city];
  $('dcount').textContent=S.fetchOk+' / '+S.fetchFail;
  $('uF').className=S.units=='F'?'on':'';$('uC').className=S.units=='C'?'on':'';
  $('rOff').className=S.releaseIdle?'on':'';$('rOn').className=S.releaseIdle?'':'on';
  if(document.activeElement!==$('intv'))$('intv').value=S.interval;
  $('keyst').innerHTML=S.keySet?`<span class="ok">set</span> <span style="color:var(--mute)">(…${S.keyHint}${S.keyFromWeb?', from this page':', from the sketch'})</span>`:'<span class="bad">missing</span>';
  if(document.activeElement!==$('ledm'))$('ledm').value=S.led.mode;
  let t='<tr><th>Drum</th><th>Shows</th><th>Status</th><th>Magnet</th><th>Drift</th></tr>';
  S.drums.forEach((d,i)=>{
    const wf=d.offset+d.pos/S.stepsPerFace,n=((Math.round(wf)%10)+10)%10;
    $('rot'+i).style.transform=`rotate(${90-wf*36}deg)`;
    for(let k=0;k<10;k++)$(`fl${i}_${k}`).classList.toggle('cur',k==n);
    $('dv'+i).textContent=d.weather?WXN[n]:n;
    const st=d.running?(d.task=='homing'?'<span class="warn">homing</span>':'moving'):(d.homed?'<span class="ok">ready</span>':'<span class="bad">not homed</span>');
    t+=`<tr><td>${d.role}<br><small style="color:var(--mute)">${d.name}</small></td><td>${label(i,n)}</td><td>${st}</td><td><span class="dot${d.hall?' on':''}"></span></td><td>${d.lastErr===null?'-':(d.lastErr>0?'+':'')+d.lastErr+' steps'}</td></tr>`;
  });
  $('dt').innerHTML=t;
  $('mpow').textContent='motors '+(S.motorsOn?(S.releaseIdle?'on':'on (holding)'):'off (idle)');
  $('net').textContent=S.net.mode;$('ip').textContent=S.net.ip+'  ·  '+S.net.host+'.local';
  $('rssi').textContent=S.net.rssi?S.net.rssi+' dBm':'-';
  const up=S.uptime;$('up').textContent=Math.floor(up/86400)+'d '+Math.floor(up%86400/3600)+'h '+Math.floor(up%3600/60)+'m';
  $('heap').textContent=Math.round(S.heap/1024)+' KB';
  $('btnd').className='dot'+(S.button.pressed?' on':'');$('btn').textContent=(S.button.pressed?'pressed':'released')+' · '+S.button.count+' presses';
  $('ledd').className='dot'+(S.led.on?' on':'');$('led').textContent=S.led.on?'on':'off';
  $('pix').innerHTML=`<span class="dot" style="background:${PIX[pc]||'#555'}"></span>${S.pixel}`;
  if(S.logSeq!==logSeq){logSeq=S.logSeq;const l=$('log'),b=l.scrollTop+l.clientHeight>=l.scrollHeight-5;l.textContent=S.log.join('\n');if(b)l.scrollTop=l.scrollHeight}
}
function poll(){
  if(busy)return;busy=true;
  fetch('/status').then(r=>r.json()).then(j=>{S=j;render()})
  .catch(()=>{$('pdot').style.background='#555';$('ptxt').textContent='no connection to the board'}).finally(()=>busy=false);
}
poll();setInterval(poll,500);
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

void reply(const String& msg) {
  String j = "{\"msg\":\"";
  appendEscaped(j, msg.c_str());
  j += "\"}";
  server.send(200, "application/json", j);
}

int drumArg() {
  String s = server.arg("d");
  if (s.length() == 1 && s[0] >= '0' && s[0] <= '2') return s[0] - '0';
  return -1;
}

void handleCmd() {
  String a = server.arg("a");
  String v = server.arg("v");

  if (a == "city") {
    int c = v.toInt();
    if (c < 0 || c >= NUM_CITIES) return reply("Unknown city");
    selectCity(c);
    return reply(String("Showing ") + CITIES[c].name);
  }
  if (a == "next") {
    selectCity(cityIdx + 1);
    return reply(String("Showing ") + CITIES[cityIdx].name);
  }
  if (a == "update") {
    fetchNow = true;
    return reply("Updating the weather");
  }
  if (a == "units") {
    useF = v != "C";
    settingsDirty = true;
    showWeather();
    logf("Units: %s", useF ? "Fahrenheit" : "Celsius");
    return reply(useF ? "Fahrenheit" : "Celsius");
  }
  if (a == "interval") {
    intervalMin = constrain((int)v.toInt(), 1, 180);
    Weather w = getWeather();
    if (w.valid) nextFetchMs = w.fetchedMs + intervalMin * 60000UL;
    settingsDirty = true;
    logf("Update every %d min", (int)intervalMin);
    return reply("Updating every " + String((int)intervalMin) + " min");
  }
  if (a == "key") {
    v.trim();
    keyFromWeb = v.length() > 0;
    if (keyFromWeb) copyText(apiKey, v.c_str(), sizeof(apiKey));
    else copyText(apiKey, strcmp(OWM_API_KEY, "YOUR_OPENWEATHERMAP_API_KEY") ? OWM_API_KEY : "", sizeof(apiKey));
    clearErrorText(wxError);
    settingsDirty = true;
    fetchNow = true;
    logf("API key %s", keyFromWeb ? "saved" : "reset to the one in the sketch");
    return reply(keyFromWeb ? "API key saved" : "Using the key from the sketch");
  }
  if (a == "release") {
    releaseIdle = v != "0";
    settingsDirty = true;
    logf("Motors: %s", releaseIdle ? "off between moves" : "always on (holding)");
    return reply(releaseIdle ? "Motors switch off between moves" : "Motors stay on and hold the drums");
  }
  if (a == "led") {
    for (int k = 0; k < 3; k++) {
      if (v == LED_MODE_NAMES[k]) {
        ledMode = (LedMode)k;
        settingsDirty = true;
        return reply("LED: " + v);
      }
    }
    return reply("Unknown LED mode");
  }
  if (a == "home") {
    rehomeAll();
    return reply("Re-homing the drums");
  }
  if (a == "show") {
    showWeather();
    return reply("Showing the weather");
  }
  if (a == "stop") {
    pushCmd(C_STOP_ALL);
    return reply("Stopped");
  }
  if (a == "face") {
    int d = drumArg(), f = server.arg("f").toInt();
    if (d < 0 || f < 0 || f >= FACES) return reply("Bad face");
    pushCmd(C_FACE, d, f);
    return reply("Moving");
  }
  if (a == "jog") {
    int d = drumArg();
    long s = server.arg("steps").toInt();
    if (d < 0 || s <= 0 || s > STEPS_PER_REV) return reply("Bad jog");
    pushCmd(C_JOG, d, s);
    return reply("Jog");
  }
  if (a == "clearerr") {
    clearErrorText(hwError);
    clearErrorText(wxError);
    return reply("Dismissed");
  }
  reply("Unknown command");
}

void handleStatus() {
  Snapshot s = getSnapshot();
  Weather w = getWeather();
  char buf[160];
  String j;
  j.reserve(6500);

  j += "{\"cities\":[";
  for (int c = 0; c < NUM_CITIES; c++) { if (c) j += ","; j += "\""; j += CITIES[c].name; j += "\""; }
  j += "],\"city\":"; j += cityIdx;
  j += ",\"units\":\""; j += useF ? "F" : "C";
  j += "\",\"windUnit\":\""; j += useF ? "mph" : "km/h";
  j += "\",\"interval\":"; j += intervalMin;
  char key[64];
  copyText(key, apiKey, sizeof(key));
  size_t kl = strlen(key);
  j += ",\"keySet\":"; j += kl ? "true" : "false";
  j += ",\"keyHint\":\""; appendEscaped(j, kl >= 4 ? key + kl - 4 : "");
  j += "\",\"keyFromWeb\":"; j += keyFromWeb ? "true" : "false";
  j += ",\"fetching\":"; j += fetching ? "true" : "false";
  j += ",\"fetchOk\":"; j += fetchOk;
  j += ",\"fetchFail\":"; j += fetchFail;
  int32_t nextIn = (int32_t)(nextFetchMs - millis());
  j += ",\"nextIn\":"; j += fetchNow ? 0 : max<int32_t>(nextIn / 1000, 0);

  j += ",\"weather\":{\"valid\":"; j += w.valid ? "true" : "false";
  if (w.valid) {
    Display v = computeDisplay(w);
    time_t t = w.dt + w.tz;
    struct tm tmv;
    gmtime_r(&t, &tmv);
    char tbuf[12];
    strftime(tbuf, sizeof(tbuf), "%H:%M", &tmv);
    snprintf(buf, sizeof(buf), ",\"id\":%d,\"temp\":%.1f,\"feels\":%.1f,\"humidity\":%d,\"wind\":%.1f,\"gust\":%.1f",
             w.id, v.temp, v.feels, w.humidity, v.wind, v.gust);
    j += buf;
    j += ",\"main\":\""; appendEscaped(j, w.main);
    j += "\",\"desc\":\""; appendEscaped(j, w.desc);
    j += "\",\"localTime\":\""; j += tbuf;
    j += "\",\"face\":"; j += v.face;
    j += ",\"reason\":\""; j += v.reason;
    j += "\",\"shown\":"; j += v.shown;
    j += ",\"clamped\":"; j += v.clamped ? "true" : "false";
    j += ",\"age\":"; j += (millis() - w.fetchedMs) / 1000;
  }
  j += "}";

  j += ",\"drums\":[";
  for (int d = 0; d < 3; d++) {
    const DrumSnap& o = s.d[d];
    if (d) j += ",";
    j += "{\"name\":\""; j += DRUMS[d].name;
    j += "\",\"role\":\""; j += d == TENS_DRUM ? "Tens" : d == ONES_DRUM ? "Ones" : "Weather";
    j += "\",\"weather\":"; j += d == WEATHER_DRUM ? "true" : "false";
    j += ",\"pos\":"; j += o.pos;
    j += ",\"offset\":"; j += String(o.offset, 3);
    j += ",\"running\":"; j += o.running ? "true" : "false";
    j += ",\"homed\":"; j += o.homed ? "true" : "false";
    j += ",\"task\":\""; j += TASK_NAMES[o.task];
    j += "\",\"hall\":"; j += o.hall ? "true" : "false";
    j += ",\"desired\":"; j += o.desiredFace;
    j += ",\"lastErr\":"; if (o.havePass) j += o.lastErr; else j += "null";
    j += "}";
  }
  j += "],\"stepsPerFace\":"; j += STEPS_PER_FACE;
  j += ",\"motorsOn\":"; j += s.motorsOn ? "true" : "false";
  j += ",\"releaseIdle\":"; j += releaseIdle ? "true" : "false";
  j += ",\"button\":{\"pressed\":"; j += buttonPressed ? "true" : "false";
  j += ",\"count\":"; j += buttonCount; j += "}";
  j += ",\"led\":{\"mode\":\""; j += LED_MODE_NAMES[ledMode];
  j += "\",\"on\":"; j += ledOn ? "true" : "false"; j += "}";
  j += ",\"pixel\":\""; j += pixelName; j += "\"";

  char e1[120], e2[120];
  copyText(e1, hwError, sizeof(e1));
  copyText(e2, wxError, sizeof(e2));
  j += ",\"hwError\":\""; appendEscaped(j, e1);
  j += "\",\"wxError\":\""; appendEscaped(j, e2); j += "\"";

  j += ",\"net\":{\"mode\":\"";
  if (apMode) { j += "own network \\\""; j += AP_SSID; j += "\\\""; }
  else if (WiFi.isConnected()) appendEscaped(j, staSsid ? staSsid : "");
  else j += "disconnected";
  j += "\",\"ip\":\""; j += (apMode ? WiFi.softAPIP() : WiFi.localIP()).toString();
  j += "\",\"rssi\":"; j += (!apMode && WiFi.isConnected()) ? WiFi.RSSI() : 0;
  j += ",\"host\":\""; j += HOSTNAME; j += "\"}";
  j += ",\"uptime\":"; j += millis() / 1000;
  j += ",\"heap\":"; j += ESP.getFreeHeap();

  uint32_t seq = logSeq;
  uint32_t n = min<uint32_t>(seq, LOG_LINES);
  j += ",\"logSeq\":"; j += seq;
  j += ",\"log\":[";
  for (uint32_t k = 0; k < n; k++) {
    LogLine l;
    portENTER_CRITICAL(&lock);
    l = logBuf[(seq - n + k) % LOG_LINES];
    portEXIT_CRITICAL(&lock);
    uint32_t sec = l.ms / 1000;
    snprintf(buf, sizeof(buf), "%3lu:%02lu:%02lu  ", (unsigned long)(sec / 3600), (unsigned long)(sec / 60 % 60),
             (unsigned long)(sec % 60));
    if (k) j += ",";
    j += "\""; j += buf; appendEscaped(j, l.text); j += "\"";
  }
  j += "]}";
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", j);
}

// Web page, Serial Monitor, button, LED and NeoPixel live on core 0 so they never
// interrupt the motor stepping in loop() on core 1.
void webTask(void*) {
  for (;;) {
    server.handleClient();
    updateButton();
    updateLed();
    updatePixel();
    flushLogToSerial();
    handleSerialInput();
    saveSettingsIfDirty();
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
  Serial.printf("Connecting to Wi-Fi \"%s\"", WIFI_SSID[n]);
  uint32_t start = millis();
  for (int i = 0; WiFi.status() != WL_CONNECTED && millis() - start < WIFI_TRY_MS; i++) {
    setPixel("blue - connecting", 0, 0, i % 2 ? 0 : 255);
    delay(250);
    Serial.print(".");
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) return true;
  logf("Wi-Fi \"%s\" failed", WIFI_SSID[n]);
  return false;
}

void setupWifi() {
  WiFi.persistent(false);
  WiFi.setHostname(HOSTNAME);
  WiFi.setAutoReconnect(true);
  for (int n = 0; n < 2 && !staSsid; n++)
    if (tryWifi(n)) staSsid = WIFI_SSID[n];

  if (staSsid) {
    logf("Wi-Fi \"%s\" connected - open http://%s/ or http://%s.local/", staSsid, WiFi.localIP().toString().c_str(),
         HOSTNAME);
  } else {
    WiFi.disconnect(true);
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASSWORD);
    apMode = true;
    logf("No Wi-Fi - join \"%s\" (password %s) and open http://%s/ (no weather updates)", AP_SSID, AP_PASSWORD,
         WiFi.softAPIP().toString().c_str());
  }
  MDNS.begin(HOSTNAME);
  MDNS.addService("http", "tcp", 80);
}

int pinIndex(const int* pins, int pin) {
  for (int i = 0; i < 3; i++) if (pins[i] == pin) return i;
  return -1;
}

void setupDrums() {
  for (int m = 0; m < 3; m++) {
    motors[m].setMaxSpeed(SPEED);
    motors[m].setAcceleration(ACCEL);
    motors[m].setMinPulseWidth(5);
  }
  for (int d = 0; d < 3; d++) {
    const DrumConfig& h = DRUMS[d];
    int m = pinIndex(STEP_PINS, h.stepPin), k = pinIndex(HALL_PINS, h.hallPin);
    if (m < 0 || k < 0 || DIR_PINS[m] != h.dirPin) {
      setHwError("DRUMS[%d] pins don't match STEP_PINS / DIR_PINS / HALL_PINS", d);
      m = k = d;
    }
    Drum& dr = drums[d];
    dr.cfg = {(uint8_t)m, (uint8_t)k, h.reverse, h.windowAtHome};
    motors[m].setPinsInverted(h.reverse);
    dr.hallRaw = dr.hallOn = digitalRead(HALL_PINS[k]) == LOW;
  }
}

void setup() {
  pinMode(EN_PIN, OUTPUT);
  digitalWrite(EN_PIN, HIGH);   // motors off
  Serial.begin(115200);
  delay(200);

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  for (int i = 0; i < 3; i++) pinMode(HALL_PINS[i], INPUT_PULLUP);
  pinMode(PIXEL_POWER, OUTPUT);
  digitalWrite(PIXEL_POWER, HIGH);

  cmdQueue = xQueueCreate(16, sizeof(Cmd));
  loadSettings();
  setupDrums();
  logf("WoodMotors weather drums - %s, update every %d min", CITIES[cityIdx].name, (int)intervalMin);
  updateSnapshot(true);
  flushLogToSerial();

  setupWifi();
  server.on("/", []() { server.send(200, "text/html", PAGE); });
  server.on("/status", handleStatus);
  server.on("/cmd", handleCmd);
  server.begin();
  printHelp();

  pushCmd(C_HOME, -1);   // home all drums, then show the weather when it arrives
  nextFetchMs = millis();
  xTaskCreatePinnedToCore(webTask, "web", 10240, nullptr, 1, nullptr, 0);
  xTaskCreatePinnedToCore(weatherTask, "weather", 12288, nullptr, 1, nullptr, 0);
}

void loop() {
  processCommands();
  updateMoves();
  bool anyRun = false;
  for (int m = 0; m < 3; m++) if (motors[m].isRunning()) anyRun = true;
  updateDrivers(anyRun);   // motors on before the first step
  for (int m = 0; m < 3; m++) motors[m].run();
  uint32_t nowUs = micros();
  for (int d = 0; d < 3; d++) updateHall(d, nowUs);
  updateTasks();
  updateSnapshot();
}
