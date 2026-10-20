/*
  WoodMotors - Simple Component Test
  ==================================

  A bare-bones web page to poke every part by hand:
    * start / stop each motor (or all together), go to a position, set zero
    * LED on/off, NeoPixel colours, button state
    * live reading of each Hall sensor

  Needs the "AccelStepper" library (Arduino IDE: Tools > Manage Libraries,
  search AccelStepper, install the one by Mike McCauley).

  1. Fill in your Wi-Fi below, upload, open Serial Monitor at 115200.
  2. Open http://woodmotors.local/ (or the IP shown) on your laptop.
     If Wi-Fi fails, join "WoodMotors-Test" (password woodmotors) and open http://192.168.4.1/
  3. Turn on the 12 V supply before starting motors.

  1600 steps = 1 full turn (200 steps x 1/8 microstepping), 160 steps = 1 drum face.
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

const float SPEED = 800;    // steps per second (half a turn per second)
const float ACCEL = 1000;   // steps per second per second

AccelStepper motors[3] = {
  AccelStepper(AccelStepper::DRIVER, 12, 27),   // STEP, DIR
  AccelStepper(AccelStepper::DRIVER, 5, 19),
  AccelStepper(AccelStepper::DRIVER, 21, 4),
};

WebServer server(80);
portMUX_TYPE motorLock = portMUX_INITIALIZER_UNLOCKED;   // web task and loop() share the motors
bool ledOn = false;
const char* pixelName = "off";

const char PAGE[] = R"html(<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>WoodMotors Simple Test</title>
<style>
body{font-family:sans-serif;margin:16px;background:#f6f1ea;color:#222}
table{border-collapse:collapse}td,th{padding:6px 8px;border-bottom:1px solid #ddd;text-align:left}
button{padding:6px 10px;margin:2px}input{width:70px;padding:5px}
.on{color:#fff;background:#2a8a3a;padding:2px 6px;border-radius:4px}
#stop{background:#c62828;color:#fff;font-size:18px;padding:10px 24px;border:0;border-radius:6px}
</style></head><body>
<h2>WoodMotors simple test</h2>
<button id="stop" onclick="cmd('m=all&a=stop')">STOP ALL</button>
<h3>Motors <small>(1600 steps = 1 turn)</small></h3>
<table id="t"><tr><th>Motor</th><th>Position</th><th>Moving</th><th>Hall sensor</th><th>Controls</th></tr></table>
<h3>Inputs &amp; outputs</h3>
<p>Button: <b id="btn">?</b></p>
<p>LED: <b id="led">?</b> <button onclick="cmd('a=ledon')">On</button><button onclick="cmd('a=ledoff')">Off</button></p>
<p>NeoPixel: <b id="pix">?</b>
<button onclick="cmd('a=red')">Red</button><button onclick="cmd('a=green')">Green</button>
<button onclick="cmd('a=blue')">Blue</button><button onclick="cmd('a=white')">White</button><button onclick="cmd('a=pixoff')">Off</button></p>
<script>
function cmd(q){fetch('/cmd?'+q)}
function go(m){cmd('m='+m+'&a=goto&pos='+document.getElementById('g'+m).value)}
const t=document.getElementById('t');
['1','2','3','all'].forEach(m=>{
  t.insertAdjacentHTML('beforeend',`<tr><td><b>${m=='all'?'All':m}</b></td>
  <td id="p${m}"></td><td id="r${m}"></td><td id="h${m}"></td><td>
  <button onclick="cmd('m=${m}&a=rev')">&#9664; Start</button><button onclick="cmd('m=${m}&a=fwd')">Start &#9654;</button>
  <button onclick="cmd('m=${m}&a=stop')">Stop</button>
  &nbsp; <input id="g${m}" type="number" value="1600"><button onclick="go('${m}')">Go to</button>
  <button onclick="cmd('m=${m}&a=zero')">Set zero</button></td></tr>`)});
function show(id,on,yes,no){const e=document.getElementById(id);e.textContent=on?yes:no;e.className=on?'on':''}
setInterval(()=>fetch('/status').then(r=>r.json()).then(s=>{
  for(let i=0;i<3;i++){const m=i+1;
    document.getElementById('p'+m).textContent=s.pos[i];
    show('r'+m,s.run[i],'MOVING','stopped');
    show('h'+m,s.hall[i],'MAGNET','no magnet');}
  show('btn',s.button,'PRESSED','released');
  show('led',s.led,'ON','off');
  document.getElementById('pix').textContent=s.pixel;
}).catch(()=>{}),300);
</script></body></html>)html";

void setPixel(const char* name, int r, int g, int b) {
  pixelName = name;
  rgbLedWrite(PIXEL_PIN, r, g, b);
}

// /cmd?m=1|2|3|all&a=fwd|rev|stop|goto|zero&pos=N   or   /cmd?a=ledon|ledoff|red|green|blue|white|pixoff
void handleCmd() {
  String m = server.arg("m");
  String a = server.arg("a");
  long pos = server.arg("pos").toInt();

  portENTER_CRITICAL(&motorLock);
  for (int i = 0; i < 3; i++) {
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
  if (a == "red")    setPixel("red", 40, 0, 0);
  if (a == "green")  setPixel("green", 0, 40, 0);
  if (a == "blue")   setPixel("blue", 0, 0, 40);
  if (a == "white")  setPixel("white", 40, 40, 40);
  if (a == "pixoff") setPixel("off", 0, 0, 0);

  Serial.printf("command: m=%s a=%s pos=%ld\n", m.c_str(), a.c_str(), pos);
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

  char json[256];
  snprintf(json, sizeof(json),
           "{\"pos\":[%ld,%ld,%ld],\"run\":[%d,%d,%d],\"hall\":[%d,%d,%d],\"button\":%d,\"led\":%d,\"pixel\":\"%s\"}",
           pos[0], pos[1], pos[2], run[0], run[1], run[2], hall[0], hall[1], hall[2], button, ledOn, pixelName);
  server.send(200, "application/json", json);
}

// The web server runs on core 0 so page requests never interrupt the motor stepping in loop() on core 1.
void webTask(void*) {
  for (;;) {
    server.handleClient();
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
  setPixel("off", 0, 0, 0);

  for (int i = 0; i < 3; i++) {
    motors[i].setMaxSpeed(SPEED);
    motors[i].setAcceleration(ACCEL);
    motors[i].setMinPulseWidth(5);
  }

  WiFi.setHostname("woodmotors");
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to Wi-Fi");
  for (int i = 0; i < 40 && WiFi.status() != WL_CONNECTED; i++) {
    delay(250);
    Serial.print(".");
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("\nOpen http://%s/  or  http://woodmotors.local/\n", WiFi.localIP().toString().c_str());
  } else {
    WiFi.mode(WIFI_AP);
    WiFi.softAP("WoodMotors-Test", "woodmotors");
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
  bool anyRunning = false;
  portENTER_CRITICAL(&motorLock);
  for (int i = 0; i < 3; i++) {
    motors[i].run();
    if (motors[i].isRunning()) anyRunning = true;
  }
  portEXIT_CRITICAL(&motorLock);
  digitalWrite(EN_PIN, anyRunning ? LOW : HIGH);   // motors are free to turn by hand when stopped
}
