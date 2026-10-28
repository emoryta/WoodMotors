# WoodMotors

Three wooden drums (10 faces each) turned by NEMA 11 steppers to show the weather.
Controller: Adafruit Feather ESP32 V2 with three TMC2209 drivers.

## Weather drums (final firmware)

`WeatherDrums/WeatherDrums.ino` shows the current temperature (the two number drums: tens and ones) and conditions (the weather drum) for a chosen city, using the OpenWeatherMap current-weather API.

**Libraries:** AccelStepper (Mike McCauley) and ArduinoJson 7.x (Benoit Blanchon), both from *Tools → Manage Libraries*.

**Setup:**
1. Get a free API key at https://openweathermap.org/api. New keys can take an hour or two to activate. Put the key in `OWM_API_KEY`, or paste it into the web page later.
2. Put your two Wi-Fi networks in `WIFI_SSID` / `WIFI_PASSWORD`. If neither connects, the board starts its own network **WoodMotors** (password `woodmotors`). The drums still work, but the weather can't update.
3. Upload and open **http://woodmotors.local/**.

**Using it:**
- **Cities:** San Francisco, New York City, London, West Palm Beach, Seattle, Chicago, Tokyo, Beijing. Pick one on the page, or press the button to step to the next city. Hold the button for 2 s to re-home the drums.
- **Settings on the page:** units (°F / °C), update interval (1–180 min), API key, motors off or hold between moves, and LED mode. They're saved in flash.
- **Web page:** the current weather, live drum pictures, weather details, the drum status (homed, magnet, drift), system status and an event log. *Manual control* is tucked away at the bottom of the Drums card.
- **Serial Monitor (115200):** the same log; type `help` for commands.
- **Motors:** a setting on the page chooses between **Off** (the default) and **Hold**. Off switches them off half a second after every move to save power and keep them cool. Hold keeps them powered, holding the drums in place. In Serial Monitor, use `motors idle` or `motors hold`.
- **Drift:** all display moves go forward. Each time a drum passes its magnet, small drift is corrected and big drift triggers a re-home.

**How conditions map to the weather drum** (OpenWeatherMap condition codes):

| OpenWeatherMap | Drum |
|---|---|
| 2xx thunderstorm | Thunder |
| 3xx drizzle, 5xx rain | Rain |
| 511 freezing rain, 6xx snow / sleet | Snow |
| 701–762 mist, smoke, haze, dust, fog, sand, ash | Fog |
| 771 squalls, 781 tornado | Wind |
| clear or cloudy with wind ≥ 11 m/s (~25 mph) or gusts ≥ 17 m/s (~38 mph) | Wind |
| 800 clear | Sun (day) / Moon (night) |
| 801–802 few / scattered clouds | Partly cloudy / Partly cloudy (night) |
| 803–804 broken / overcast clouds | Cloudy |

The number drums can only show 00–99, so temperatures outside that range are clamped. The page says when that happens. If the digits read backwards, swap `TENS_DRUM` and `ONES_DRUM`.

**NeoPixel:**

| Colour | Meaning |
|---|---|
| Red blinking | Error (shown on the page) |
| Orange | Button held |
| Yellow | Homing |
| Cyan | Moving |
| White | Fetching weather |
| Blue blinking | No Wi-Fi |
| Purple | Own network, no internet |
| Green | Showing the weather |

The other sketches below are the test and calibration tools used to get here.

## Drum test (drums mounted)

`DrumTest/DrumTest.ino` is the test program for the mounted drums: two number drums and the weather drum. It needs the **AccelStepper** library.

**Wi-Fi:** put two networks at the top of the sketch. It tries network 1, then network 2. If neither connects, it starts its own network **WoodMotors-Test** (password `woodmotors`), reachable at http://192.168.4.1/.

**Web page (http://woodmotors.local/):**
- **Each drum:** a live picture of the drum, the face it assumes is in the window, and buttons to go to any face.
- **Moving:** jog by 1 / 10 steps, a face or a turn; spin; stop.
- **Homing:** finds the magnet and centres on it.
- **Readings:** Hall sensor state and magnet-pass checks (how many steps off the expected position each pass of the magnet is, which catches skipped steps).
- **Settings:** speed and acceleration, plus button / LED / NeoPixel status.
- **Power:** motors switch off half a second after every move, so they stay cool and don't waste power. They switch back on for the next move.
- **Hard-coded configuration:** each drum's motor, Hall sensor, direction and window offset are fixed in the `DRUMS` table at the top of the sketch. The page shows them alongside raw motor and sensor tools.

**Serial Monitor:** the same event log, plus commands. Type `help`.

**Re-calibrating:** Calibrate (web) or `calib` (Serial) changes a drum's window offset only until restart. The **Current values** box, or `export` in Serial Monitor, prints the `DRUMS` table including any change, ready to paste back into the sketch.

**Hard-coded values (measured):**

| Drum | Motor (STEP / DIR) | Hall | Reverse | Window at home | Face 0 from home |
|---|---|---|---|---|---|
| Number 1 | Motor 3 (21 / 4) | GPIO15 | yes | 2.50 | −400 steps |
| Number 2 | Motor 1 (12 / 27) | GPIO14 | yes | 2.50 | −400 steps |
| Weather | Motor 2 (5 / 19) | GPIO32 | yes | 1.96 | −314 steps |

**Geometry:**
- Position 0 is the magnet centred, with 0 / sun at the top.
- The window is 90° further round, so at position 0 it shows between 2 and 3 (window offset 2.5 faces).
- "+" is the direction that makes the window count up.

**Weather drum order from the magnet:** sun, partly cloudy, partly cloudy (night), moon, snow, wind, fog, thunder, rain, cloudy.

## Simple component test

`SimpleTest/SimpleTest.ino` is a bare-bones web page for poking each part by hand:
- **Motors:** start forward or reverse, stop, go to a position in steps, set zero. Works on each motor or all together.
- **Hall sensors:** live reading of each one.
- **Speed:** a slider for all motors, which takes effect even while they're moving.
- **Outputs:** LED on/off. The NeoPixel shows status: orange for button, white for magnet, cyan for moving, green for idle on Wi-Fi, purple for access-point mode, blue blinking while connecting.
- **Button:** shows whether it's pressed.

It needs the **AccelStepper** library by Mike McCauley (*Tools → Manage Libraries*). Fill in your Wi-Fi details, upload, and open http://woodmotors.local/. 1600 steps = one full turn.

## Board won't connect or run code

`BoardTest/BoardTest.ino` tests only the Feather itself. It uses the red LED, the
NeoPixel, the SW38 button and Serial Monitor, with no Wi-Fi and no libraries.
Work down this list in order and stop at the first step that fails.

**1. Disconnect everything.** Pull the Feather out of the breadboard, or unplug every wire from it, and connect only the USB cable.
- Never have the buck converter's 5 V on the `USB` pin while the USB cable is plugged in. That ties two 5 V supplies together.
- A wiring fault on the 3V rail can pull the board's own supply down.
- Driver 1's STEP wire is on GPIO12, a pin the ESP32 reads at power-up. Some boards won't boot if it's pulled high at that moment.

**2. Use a data cable.** Many USB cables only carry charge. Try a cable you know transfers data (one that works with a phone, for example). Plug straight into the computer, not through a hub.

**3. Check that the computer sees a serial port.** Plug and unplug the board while you watch:
- Windows: Device Manager → *Ports (COM & LPT)*. A new COM port should appear.
- macOS: run `ls /dev/cu.*` in Terminal. Look for `cu.usbserial-…` or `cu.wchusbserial…`.
- Linux: run `ls /dev/ttyACM* /dev/ttyUSB*`.

If nothing appears with a known-good cable, install the driver for the board's USB-serial chip, a WCH CH9102 (search "WCH CH343 driver"), then reboot. If nothing appears and no light on the board comes on at all, the board may not be getting power.

**4. Upload the board test.** In the Arduino IDE:
- Choose *Tools → Board → esp32 → Adafruit Feather ESP32 V2*, and the port from step 3.
- If the upload fails, set *Tools → Upload Speed* to **115200** and close anything else that might be using the port (another Serial Monitor, a slicer, other serial tools).
- If you get "Failed to connect" or "Wrong boot mode": hold the board's BOOT button if it has one, tap RESET, release BOOT, then upload. SW38 is an ordinary user button, not BOOT.

**5. Watch the board.**
- Red LED comes on at start, then blinks once a second, and the NeoPixel cycles red/green/blue: the code is running.
- Open Serial Monitor at **115200** baud and press RESET. You should see board info followed by an `alive` line every second. Type something and press Enter to check that the board can receive.
- LED blinks but Serial Monitor is blank: the code is fine. Check the baud rate and port.
- Upload succeeds but nothing happens: turn on *Tools → Erase All Flash Before Sketch Upload*, upload again, and look in Serial Monitor for repeating boot messages (a reboot loop).

**6. Reconnect the project wiring one piece at a time,** starting with the buck converter (with the USB cable unplugged), then the 3V rail, then each driver. Re-run the test after each piece. The step where it breaks points to the fault. Also check the reset reason the board test prints:
- `BROWNOUT` means the supply voltage dipped.
- `CRASH` means the previous program crashed.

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
