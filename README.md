# WoodMotors

Three wooden drums (10 faces each) turned by NEMA 11 steppers to show the weather.
Controller: Adafruit Feather ESP32 V2 with three TMC2209 drivers.

## Hardware test sketch

`WoodMotors_HardwareTest/WoodMotors_HardwareTest.ino` checks every component and
serves a live status dashboard you can open on your laptop.

### Upload

1. Arduino IDE, board **Adafruit Feather ESP32 V2** (Espressif esp32 core 3.3.x). No extra libraries needed.
2. Edit `WIFI_SSID` / `WIFI_PASSWORD` at the top of the sketch (2.4 GHz network).
3. Upload, then open Serial Monitor at **115200** baud to see the address.
4. On your laptop, open **http://woodmotors.local/** or the IP address printed on Serial.
   If the Feather can't join your Wi-Fi it creates its own network **WoodMotors-Test**
   (password `woodmotors`). Join that network and open **http://192.168.4.1/**.
5. Switch on the 12 V supply before you move any motors.

### What it tests

| Part | How |
|---|---|
| Motors / drivers | Jog ±1 face (160 microsteps), ±1 rev (1600), any step count, go to a face, all motors together. EN is switched on automatically while moving. |
| Hall sensors | Live state on the page; the LED and NeoPixel light up when a magnet is near. "Find magnet" turns the drum until the sensor triggers and sets that spot as face 0. |
| Skipped steps | The self-test turns each motor one full revolution after homing and checks that the magnet comes back after 1600 ±3 % steps. |
| Button | Pressed state and press count shown on the page. |
| LED | Auto (lights while button pressed or a magnet is detected), on, off, blink. |
| NeoPixel | Shows status (table below); "colour test" cycles red, green, blue, white. |

### Button

- **Short press:** runs the full self-test. If an error is showing, the press clears it instead. During a test, the press stops it.
- **Hold 1.5 s:** stops everything and releases the motors.

### NeoPixel colours

| Colour | Meaning |
|---|---|
| Blue blinking | Connecting to Wi-Fi / Wi-Fi lost |
| Dim green | Idle, on your Wi-Fi |
| Dim purple | Idle, access-point mode |
| Cyan | Motor(s) moving |
| Yellow | Homing (looking for a magnet) |
| White | A Hall sensor sees a magnet |
| Orange | Button held |
| Red blinking | Error. The page and Serial show the reason; a short button press clears it. |

### Settings worth knowing

- `DIR_INVERT[]` flips the direction of any motor that turns the wrong way for "+".
- `GEAR_RATIO`: set this if the drums are geared rather than driven directly.
- "Hold torque when idle" (web page) keeps the drivers enabled. It is off by default so the motors stay cool, which means the drums can be turned by hand while idle.

### Wiring notes

- The driver EN line (GPIO33) floats until the sketch starts, and the TMC2209 pulls EN low internally. So the drivers are briefly enabled during boot. A 10 kΩ pull-up from EN to 3V3 keeps them off until the code takes over.
- GPIO12 (Driver 1 STEP) and GPIO5 / GPIO15 are ESP32 boot-strapping pins. If the board fails to boot or upload with the drivers connected, try unplugging Driver 1's STEP wire. If that fixes it, move STEP to a different pin.
