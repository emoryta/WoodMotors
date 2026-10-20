/*
  WoodMotors - Simple Component Test
  ==================================

  A bare-bones web page to poke every part by hand:
    * start / stop each motor (or all together), go to a position, set zero
    * speed slider
    * LED on/off, button state
    * live reading of each Hall sensor
    * onboard NeoPixel shows status (colours below)

  Needs the "AccelStepper" library (Arduino IDE: Tools > Manage Libraries,
  search AccelStepper, install the one by Mike McCauley).

  1. Fill in your Wi-Fi below, upload, open Serial Monitor at 115200.
  2. Open http://woodmotors.local/ (or the IP shown) on your laptop.
     If Wi-Fi fails, join "WoodMotors-Test" (password woodmotors) and open http://192.168.4.1/
  3. Turn on the 12 V supply before starting motors.

  1600 steps = 1 full turn (200 steps x 1/8 microstepping), 160 steps = 1 drum face.

  NeoPixel status (highest priority first):
    orange        button pressed
    white         a Hall sensor sees a magnet
    cyan          a motor is moving
    green         idle, connected to your Wi-Fi
    purple        idle, in access-point mode (Wi-Fi failed)
    blue blinking connecting to Wi-Fi (at startup)
*/

#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <AccelStepper.h>

const char* WIFI_SSID     = "YOUR_WIFI_SSID";
const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";

const int EN_PIN        = 33;   // shared driver enable, LOW = on
const int LED_PIN       = 26;
const int BUTTON_PIN    = 25;   // to GND, LOW = pressed
const int PIXEL_PIN     = 0;    // onboard NeoPixel
const int PIXEL_POWER   = 2;
const int HALL_PINS[3]  = {15, 32, 14};   // LOW = magnet

const float START_SPEED = 800;    // steps per second (half a turn per second)
const float MIN_SPEED   = 50;     // slider range
const float MAX_SPEED   = 3000;
const float ACCEL       = 1000;   // steps per second per second
const int   PIXEL_LEVEL = 40;     // NeoPixel brightness, 0..255

// Set a motor to true if it turns the opposite way to the others.
const bool REVERSE[3] = {false, false, false};   // motor 1, motor 2, motor 3

AccelStepper motors[3] = {
  AccelStepper(AccelStepper::DRIVER, 12, 27),   // STEP, DIR
  AccelStepper(AccelStepper::DRIVER, 5, 19),
  AccelStepper(AccelStepper::DRIVER, 21, 4),
};

WebServer server(80);
portMUX_TYPE motorLock = portMUX_INITIALIZER_UNLOCKED;   // web task and loop() share the motors
float speed = START_SPEED;
volatile bool anyMoving = false;   // set by loop(), read by the web task
bool apMode = false;
bool ledOn = false;
const char* pixelName = "off";

const char PAGE[] = R"html(<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>WoodMotors Simple Test</title>
<style>
body{font-family:sans-serif;margin:16px;background:#f6f1ea;color:#222}
table{border-collapse:collapse}td,th{padding:6px 8px;border-bottom:1px solid #ddd;text-align:left}
button{padding:6px 10px;margin:2px}input{width:70px;padding:5px}
input[type=range]{width:300px;max-width:80vw;vertical-align:middle}
.on{color:#fff;background:#2a8a3a;padding:2px 6px;border-radius:4px}
#stop{background:#c62828;color:#fff;font-size:18px;padding:10px 24px;border:0;border-radius:6px}
#sw{display:inline-block;width:14px;height:14px;border-radius:50%;border:1px solid #999;vertical-align:-2px}
</style></head><body>
<h2>WoodMotors simple test</h2>
<button id="stop" onclick="cmd('m=all&a=stop')">STOP ALL</button>
<p>Speed: <input type="range" id="spd" min="50" max="3000" step="50"
  oninput="spdText(this.value)" onchange="cmd('a=speed&v='+this.value)"> <b id="spdv"></b></p>
<h3>Motors <small>(1600 steps = 1 turn)</small></h3>
<table id="t"><tr><th>Motor</th><th>Position</th><th>Moving</th><th>Hall sensor</th><th>Controls</th></tr></table>
<h3>Inputs &amp; outputs</h3>
<p>Button: <b id="btn">?</b></p>
<p>LED: <b id="led">?</b> <button onclick="cmd('a=ledon')">On</button><button onclick="cmd('a=ledoff')">Off</button></p>
<p>NeoPixel status: <span id="sw"></span> <b id="pix">?</b><br>
<small>orange = button, white = magnet, cyan = moving, green = idle on Wi-Fi, purple = idle in access-point mode</small></p>
<script>
function cmd(q){fetch('/cmd?'+q)}
function go(m){cmd('m='+m+'&a=goto&pos='+document.getElementById('g'+m).value)}
function spdText(v){document.getElementById('spdv').textContent=v+' steps/s ('+(v/1600).toFixed(2)+' turns/s)'}
const t=document.getElementById('t');
['1','2','3','all'].forEach(m=>{
  t.insertAdjacentHTML('beforeend',`<tr><td><b>${m=='all'?'All':m}</b></td>
  <td id="p${m}"></td><td id="r${m}"></td><td id="h${m}"></td><td>
  <button onclick="cmd('m=${m}&a=rev')">&#9664; Start</button><button onclick="cmd('m=${m}&a=fwd')">Start &#9654;</button>
  <button onclick="cmd('m=${m}&a=stop')">Stop</button>
  &nbsp; <input id="g${m}" type="number" value="1600"><button onclick="go('${m}')">Go to</button>
  <button onclick="cmd('m=${m}&a=zero')">Set zero</button></td></tr>`)});
function show(id,on,yes,no){const e=document.getElementById(id);e.textContent=on?yes:no;e.className=on?'on':''}
const colours={orange:'#ff8c00',white:'#fff',cyan:'#00c8ff',green:'#2a8a3a',purple:'#8a2be2',off:'#333'};
let first=true;
setInterval(()=>fetch('/status').then(r=>r.json()).then(s=>{
  for(let i=0;i<3;i++){const m=i+1;
    document.getElementById('p'+m).textContent=s.pos[i];
    show('r'+m,s.run[i],'MOVING','stopped');
    show('h'+m,s.hall[i],'MAGNET','no magnet');}
  show('btn',s.button,'PRESSED','released');
  show('led',s.led,'ON','off');
  document.getElementById('pix').textContent=s.pixel;
  document.getElementById('sw').style.background=colours[s.pixel]||'#333';
  if(first){document.getElementById('spd').value=s.speed;spdText(s.speed);first=false}
}).catch(()=>{}),300);
</script></body></html>)html";

void setPixel(const char* name, int r, int g, int b) {
  if (name == pixelName) return;   // only send when the colour changes
  pixelName = name;
  rgbLedWrite(PIXEL_PIN, r * PIXEL_LEVEL / 255, g * PIXEL_LEVEL / 255, b * PIXEL_LEVEL / 255);
}

void updateStatusPixel() {
  bool magnet = false;
  for (int i = 0; i < 3; i++) if (digitalRead(HALL_PINS[i]) == LOW) magnet = true;

  if (digitalRead(BUTTON_PIN) == LOW) setPixel("orange", 255, 100, 0);
  else if (magnet)                    setPixel("white", 255, 255, 255);
  else if (anyMoving)                 setPixel("cyan", 0, 200, 255);
  else if (apMode)                    setPixel("purple", 140, 0, 255);
  else                                setPixel("green", 0, 255, 0);
}

// /cmd?m=1|2|3|all&a=fwd|rev|stop|goto|zero&pos=N   or   /cmd?a=speed&v=N   or   /cmd?a=ledon|ledoff
void handleCmd() {
  String m = server.arg("m");
  String a = server.arg("a");
  long pos = server.arg("pos").toInt();

  if (a == "speed") speed = constrain(server.arg("v").toFloat(), MIN_SPEED, MAX_SPEED);

  portENTER_CRITICAL(&motorLock);
  for (int i = 0; i < 3; i++) {
    if (a == "speed") {
      motors[i].setMaxSpeed(speed);   // applies to all motors, even while moving
      continue;
    }
    if (m != "all" && m.toInt() != i + 1) continue;
    if (a == "fwd")       motors[i].move(100000000);    // "forever" until Stop
    else if (a == "rev")  motors[i].move(-100000000);
    else if (a == "stop") motors[i].stop();             // slows down, then stops
    else if (a == "goto") motors[i].moveTo(pos);
    else if (a == "zero") motors[i].setCurrentPosition(0);
  }
  portEXIT_CRITICAL(&motorLock);

  if (a == "ledon")  { ledOn = true;  digitalWrite(LED_PIN, HIGH); }
  if (a == "ledoff") { ledOn = false; digitalWrite(LED_PIN, LOW); }

  Serial.printf("command: m=%s a=%s pos=%ld speed=%.0f\n", m.c_str(), a.c_str(), pos, speed);
  server.send(200, "text/plain", "ok");
}

void handleStatus() {
  long pos[3];
  bool run[3];
  portENTER_CRITICAL(&motorLock);
  for (int i = 0; i < 3; i++) {
    pos[i] = motors[i].currentPosition();
    run[i] = motors[i].isRunning();
  }
  portEXIT_CRITICAL(&motorLock);

  bool hall[3];
  for (int i = 0; i < 3; i++) hall[i] = digitalRead(HALL_PINS[i]) == LOW;
  bool button = digitalRead(BUTTON_PIN) == LOW;

  char json[300];
  snprintf(json, sizeof(json),
           "{\"pos\":[%ld,%ld,%ld],\"run\":[%d,%d,%d],\"hall\":[%d,%d,%d],\"button\":%d,\"led\":%d,"
           "\"pixel\":\"%s\",\"speed\":%d}",
           pos[0], pos[1], pos[2], run[0], run[1], run[2], hall[0], hall[1], hall[2], button, ledOn,
           pixelName, (int)speed);
  server.send(200, "application/json", json);
}

// The web server and NeoPixel run on core 0 so they never interrupt the motor stepping in loop() on core 1.
void webTask(void*) {
  for (;;) {
    server.handleClient();
    updateStatusPixel();
    delay(2);
  }
}

void setup() {
  pinMode(EN_PIN, OUTPUT);
  digitalWrite(EN_PIN, HIGH);   // drivers off until a motor moves
  Serial.begin(115200);

  pinMode(LED_PIN, OUTPUT);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  for (int i = 0; i < 3; i++) pinMode(HALL_PINS[i], INPUT_PULLUP);
  pinMode(PIXEL_POWER, OUTPUT);
  digitalWrite(PIXEL_POWER, HIGH);

  for (int i = 0; i < 3; i++) {
    motors[i].setMaxSpeed(speed);
    motors[i].setAcceleration(ACCEL);
    motors[i].setMinPulseWidth(5);
    motors[i].setPinsInverted(REVERSE[i]);   // flips the DIR signal for that motor
  }

  WiFi.setHostname("woodmotors");
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to Wi-Fi");
  for (int i = 0; i < 40 && WiFi.status() != WL_CONNECTED; i++) {
    if (i % 2) setPixel("off", 0, 0, 0);
    else       setPixel("blue", 0, 0, 255);
    delay(250);
    Serial.print(".");
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("\nOpen http://%s/  or  http://woodmotors.local/\n", WiFi.localIP().toString().c_str());
  } else {
    WiFi.mode(WIFI_AP);
    WiFi.softAP("WoodMotors-Test", "woodmotors");
    apMode = true;
    Serial.println("\nWi-Fi failed. Join \"WoodMotors-Test\" (password woodmotors), open http://192.168.4.1/");
  }
  MDNS.begin("woodmotors");

  server.on("/", []() { server.send(200, "text/html", PAGE); });
  server.on("/cmd", handleCmd);
  server.on("/status", handleStatus);
  server.begin();
  xTaskCreatePinnedToCore(webTask, "web", 8192, nullptr, 1, nullptr, 0);
}

void loop() {
  bool running = false;
  portENTER_CRITICAL(&motorLock);
  for (int i = 0; i < 3; i++) {
    motors[i].run();
    if (motors[i].isRunning()) running = true;
  }
  portEXIT_CRITICAL(&motorLock);
  anyMoving = running;
  digitalWrite(EN_PIN, running ? LOW : HIGH);   // motors are free to turn by hand when stopped
}
