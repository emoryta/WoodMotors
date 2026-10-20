/*
  WoodMotors - Bare Board Test
  ============================

  The simplest possible check that the Adafruit Feather ESP32 V2 itself works:
  it uses ONLY parts that are on the board. No Wi-Fi, no libraries, and none of
  the project's wiring is touched.

  Unplug the Feather from everything (breadboard, drivers, buck converter) and
  connect only the USB cable before running this. See the "Board won't connect
  or run code" section of README.md for a step-by-step checklist.

  Arduino IDE settings
    Board:          Adafruit Feather ESP32 V2
    Upload Speed:   115200 if 921600 gives upload errors
    Serial Monitor: 115200 baud

  What you should see
    * The small red LED (GPIO13) turns on the moment the code starts,
      then blinks once per second.
    * NeoPixel cycles red -> green -> blue.
    * Hold the SW38 button: the red LED stays on and the NeoPixel goes white.
    * Serial Monitor prints board info once, then an "alive" line every second.
      Anything you type into Serial Monitor is echoed back.

  If the LED blinks but Serial Monitor is blank, the code runs fine and only
  the USB-serial side (cable, port, driver, baud rate) is the problem.
*/

#include <esp_system.h>

const uint8_t RED_LED_PIN     = 13;   // LED_BUILTIN on the Feather V2
const uint8_t BUTTON_PIN      = 38;   // SW38 user button, pull-up on the board, LOW = pressed
const uint8_t PIXEL_DATA_PIN  = 0;    // onboard NeoPixel
const uint8_t PIXEL_POWER_PIN = 2;    // NeoPixel / STEMMA QT power enable
const uint8_t PIXEL_LEVEL     = 40;   // NeoPixel brightness, 0..255

// Survives resets (but not power loss), so we can spot a reboot loop.
RTC_NOINIT_ATTR uint32_t bootMagic;
RTC_NOINIT_ATTR uint32_t bootCount;

const char* resetReasonText(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:   return "power-on";
    case ESP_RST_EXT:       return "external reset pin";
    case ESP_RST_SW:        return "software restart";
    case ESP_RST_PANIC:     return "CRASH (exception/panic)";
    case ESP_RST_INT_WDT:   return "CRASH (interrupt watchdog)";
    case ESP_RST_TASK_WDT:  return "CRASH (task watchdog)";
    case ESP_RST_WDT:       return "CRASH (other watchdog)";
    case ESP_RST_DEEPSLEEP: return "wake from deep sleep";
    case ESP_RST_BROWNOUT:  return "BROWNOUT (supply voltage dipped)";
    case ESP_RST_SDIO:      return "SDIO";
    default:                return "unknown";
  }
}

void printBoardInfo() {
  esp_reset_reason_t reason = esp_reset_reason();

  Serial.println();
  Serial.println("==============================================");
  Serial.println(" WoodMotors bare board test");
  Serial.println(" If you can read this, USB-serial and code");
  Serial.println(" upload both work.");
  Serial.println("==============================================");
  Serial.printf("Chip:          %s rev %d, %d cores @ %lu MHz\n", ESP.getChipModel(), ESP.getChipRevision(),
                ESP.getChipCores(), (unsigned long)ESP.getCpuFreqMHz());
  Serial.printf("Flash:         %lu MB @ %lu MHz\n", (unsigned long)(ESP.getFlashChipSize() / (1024 * 1024)),
                (unsigned long)(ESP.getFlashChipSpeed() / 1000000));
  Serial.printf("PSRAM:         %lu KB %s\n", (unsigned long)(ESP.getPsramSize() / 1024),
                ESP.getPsramSize() ? "" : "(Feather V2 has 2 MB - check Tools > PSRAM is Enabled)");
  Serial.printf("Free heap:     %lu KB\n", (unsigned long)(ESP.getFreeHeap() / 1024));
  uint64_t mac = ESP.getEfuseMac();
  Serial.printf("MAC:           %02X:%02X:%02X:%02X:%02X:%02X\n", (uint8_t)mac, (uint8_t)(mac >> 8),
                (uint8_t)(mac >> 16), (uint8_t)(mac >> 24), (uint8_t)(mac >> 32), (uint8_t)(mac >> 40));
  Serial.printf("Arduino core:  %d.%d.%d (ESP-IDF %s)\n", ESP_ARDUINO_VERSION_MAJOR, ESP_ARDUINO_VERSION_MINOR,
                ESP_ARDUINO_VERSION_PATCH, ESP.getSdkVersion());
  Serial.printf("Reset reason:  %s\n", resetReasonText(reason));
  Serial.printf("Boots since power-on: %lu\n", (unsigned long)bootCount);

  if (reason == ESP_RST_BROWNOUT) {
    Serial.println("!! Brownout: the 3.3 V supply sagged. Try another USB port/cable and make sure");
    Serial.println("!! nothing else (buck converter, drivers) is connected to the board.");
  } else if (reason == ESP_RST_PANIC || reason == ESP_RST_INT_WDT || reason == ESP_RST_TASK_WDT ||
             reason == ESP_RST_WDT) {
    Serial.println("!! The previous program crashed. If it was your own sketch, that is the bug to chase.");
  }
  if (bootCount > 3 && reason != ESP_RST_EXT) {
    Serial.println("!! The board has restarted several times on its own - it is likely in a reboot loop.");
  }
  Serial.println("----------------------------------------------");
  Serial.println("Type something into Serial Monitor and press Enter to test receiving.");
  Serial.println();
}

void setPixel(uint8_t r, uint8_t g, uint8_t b) {
  rgbLedWrite(PIXEL_DATA_PIN, r * PIXEL_LEVEL / 255, g * PIXEL_LEVEL / 255, b * PIXEL_LEVEL / 255);
}

void setup() {
  // Light the LED first, before anything that could hang, so you can see the code start.
  pinMode(RED_LED_PIN, OUTPUT);
  digitalWrite(RED_LED_PIN, HIGH);

  if (esp_reset_reason() == ESP_RST_POWERON || bootMagic != 0xB007B007) {
    bootMagic = 0xB007B007;
    bootCount = 0;
  }
  bootCount++;

  pinMode(BUTTON_PIN, INPUT);   // GPIO38 is input-only; the board supplies the pull-up
  pinMode(PIXEL_POWER_PIN, OUTPUT);
  digitalWrite(PIXEL_POWER_PIN, HIGH);
  setPixel(255, 255, 255);

  Serial.begin(115200);
  delay(1500);                  // time to open Serial Monitor after a reset
  printBoardInfo();
}

void loop() {
  static uint32_t lastBeat = 0, lastPixel = 0;
  static uint8_t pixelStep = 0;
  static bool lastPressed = false;
  static String typed;
  uint32_t now = millis();

  bool pressed = digitalRead(BUTTON_PIN) == LOW;
  if (pressed != lastPressed) {
    lastPressed = pressed;
    Serial.println(pressed ? "Button SW38 pressed" : "Button SW38 released");
    lastPixel = 0;              // refresh the NeoPixel right away
  }

  // Red LED: 1 s blink, solid while the button is held.
  digitalWrite(RED_LED_PIN, (pressed || (now % 1000) < 500) ? HIGH : LOW);

  // NeoPixel: red -> green -> blue every 500 ms, white while the button is held.
  if (now - lastPixel >= 500) {
    lastPixel = now;
    if (pressed) {
      setPixel(255, 255, 255);
    } else {
      static const uint8_t colors[3][3] = {{255, 0, 0}, {0, 255, 0}, {0, 0, 255}};
      setPixel(colors[pixelStep][0], colors[pixelStep][1], colors[pixelStep][2]);
      pixelStep = (pixelStep + 1) % 3;
    }
  }

  if (now - lastBeat >= 1000) {
    lastBeat = now;
    Serial.printf("alive %lus | button %s | free heap %lu KB\n", (unsigned long)(now / 1000),
                  pressed ? "PRESSED" : "released", (unsigned long)(ESP.getFreeHeap() / 1024));
  }

  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      Serial.printf("You typed: \"%s\"  -> receiving works\n", typed.c_str());
      typed = "";
    } else if (typed.length() < 80) {
      typed += c;
    }
  }

  delay(5);
}
