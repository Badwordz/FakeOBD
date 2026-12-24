<p align="center">
  <img src="docs/assets/banner.png" alt="FakeOBD: test your OBD app at your desk, not in your car. ELM327 simulator for ESP32 and M5Stack Atom Lite" width="100%">
</p>

<p align="center">
  <a href="https://badwordz.github.io/FakeOBD/"><img alt="Flash from your browser" src="https://img.shields.io/badge/%E2%9A%A1%20Flash%20from%20your%20browser-34d399?style=for-the-badge&labelColor=0b0f17"></a>
</p>

<p align="center">
  <img alt="ESP32" src="https://img.shields.io/badge/ESP32-DevKit-34d399?style=flat-square&labelColor=0b0f17">
  <img alt="M5Stack Atom Lite" src="https://img.shields.io/badge/M5Stack-Atom%20Lite-34d399?style=flat-square&labelColor=0b0f17">
  <img alt="Arduino" src="https://img.shields.io/badge/Arduino-esp32%20core%203.x-38bdf8?style=flat-square&labelColor=0b0f17">
  <img alt="License: MIT" src="https://img.shields.io/badge/license-MIT-38bdf8?style=flat-square&labelColor=0b0f17">
</p>

# FakeOBD

Building an app, dashboard or gadget that needs OBD data? Then you know the routine: change a line of code, walk to the car, turn the ignition on, find a bug, walk back.

**FakeOBD brings the car to your desk.** It turns an ESP32 or an M5Stack Atom Lite into an ELM327 OBD-II dongle in a car that is always driving. Your project connects to it over Bluetooth, Bluetooth LE or Wi-Fi and gets live data, fault codes and battery voltage, just as it would from a real dongle.

**Three ways to connect, all active at the same time:**

- **Bluetooth Classic (SPP):** name `OBDII`, PIN `1234`
- **Wi-Fi:** network `WiFi_OBDII` (open), `192.168.0.10:35000`
- **Bluetooth LE:** name `OBDBLE`, service `FFF0` (`FFF1` notify, `FFF2` write)

> FakeOBD only simulates. It does not connect to a car, so always do a final check of your project with a real vehicle.

## Quick start: flash from your browser

You need an ESP32 DevKit or an M5Stack Atom Lite and a USB data cable. Nothing to install.

1. Open the **[web flasher](https://badwordz.github.io/FakeOBD/)** in desktop Chrome, Edge or Opera.
2. Plug in your board, choose it on the page and press *Install*.
3. [Connect your project](#connect-your-project). The drive starts as soon as the board has power.

You need an original ESP32. The S2, S3, C3 and C6 have no Bluetooth Classic.

## Build it yourself

Do this if you want to change names, passwords or the simulated car. You need the [Arduino IDE](https://www.arduino.cc/en/software).

1. **Download** this repository (*Code > Download ZIP*) and unzip it.
2. **Install the board package**: in the Arduino IDE, open the *Boards Manager* and install **esp32 by Espressif Systems**, version 3.x. No other libraries are needed.
3. **Open the sketch** for your board:

   | Your board | Sketch |
   |---|---|
   | ESP32 DevKit (ESP32-WROOM) | [`FakeOBD_ESP32`](FakeOBD_ESP32) |
   | M5Stack Atom Lite | [`FakeOBD_AtomLite`](FakeOBD_AtomLite) |

4. **Set the options** in the *Tools* menu:

   | | ESP32 DevKit | Atom Lite |
   |---|---|---|
   | Board | ESP32 Dev Module | M5Atom |
   | Partition Scheme | Huge APP (3MB No OTA/1MB SPIFFS) | Huge APP (3MB No OTA/1MB SPIFFS) |
   | Upload Speed | default | 115200 |

5. **Upload.**

## Connect your project

Use whichever connection your project supports.

| Connection | Name | Details |
|---|---|---|
| **Bluetooth Classic** (SPP) | `OBDII` | PIN `1234` |
| **Wi-Fi** | `WiFi_OBDII` | open network, then TCP to `192.168.0.10`, port `35000` |
| **Bluetooth LE** | `OBDBLE` | service `FFF0`, notify `FFF1`, write `FFF2` |

- **Android**: Bluetooth Classic, Bluetooth LE or Wi-Fi.
- **iPhone and iPad**: Bluetooth LE or Wi-Fi.
- **ESP32-S3, C3 or C6 projects**: Bluetooth LE or Wi-Fi.

### Try it with Torque

No project of your own yet, or want to check that the simulator works? Try it with Torque, a well-known OBD app for Android: [Torque Lite](https://play.google.com/store/apps/details?id=org.prowl.torquefree) (free) or [Torque Pro](https://play.google.com/store/apps/details?id=org.prowl.torque) (paid).

1. In the Bluetooth settings of your phone, pair with `OBDII`, PIN `1234`.
2. In Torque, open *Settings > OBD2 Adapter Settings*, set the connection type to *Bluetooth* and choose `OBDII` as the device.
3. Go back to the main screen and open *Realtime Information* to see the gauges move, or *Fault Codes* to read P0133.

**iPhone or iPad:** Torque is an Android app. Use an OBD app from the App Store that supports ELM327 adapters over Wi-Fi or Bluetooth LE. For Wi-Fi, join `WiFi_OBDII` first and enter `192.168.0.10`, port `35000`, in the app.

### Try it by hand

Join the `WiFi_OBDII` network and open a raw TCP connection to `192.168.0.10`, port `35000`, for example with PuTTY (connection type *Raw*) or `nc 192.168.0.10 35000`. Commands must end with a carriage return.

```text
>ATE0
OK

>010C
SEARCHING...
41 0C 1A F8        1726 rpm

>010D
41 0D 50           80 km/h

>ATRV
13.9V              battery voltage
```

The explanations on the right are not part of the answer.

## What it simulates

<p align="center">
  <img src="docs/assets/drive.png" alt="Speed during one lap of the simulated drive: start, town, country road, motorway, traffic jam, motorway, a sprint to 215 km/h, and home" width="100%">
</p>

One lap takes a little over 8 minutes and then repeats. The values belong together, so gear detection and similar calculations work as well.

| Test your... | With |
|---|---|
| Gauges | rpm, speed, throttle, engine load, manifold pressure and temperatures |
| Gear indicator | fixed ratios for five gears, with real shifts |
| Battery monitor | 12.6 V with the engine off, about 10 V while cranking, about 13.9 V while driving |
| Fault code screen | stored code P0133 with freeze frame data, which your project can clear |
| Response time | three throttle blips in every lap, with the LED flashing at the same moment |

## Buttons, LED and Serial Monitor

| | ESP32 DevKit | Atom Lite |
|---|---|---|
| Waiting for a device | LED blinks slowly | green, blinks slowly |
| Device connected | LED on | green |
| Throttle blip | LED flashes | white flash |
| Turn fault code P0133 on or off | BOOT button | front button |

The Serial Monitor (115200 baud) follows the drive and accepts these commands:

| Key | Action |
|---|---|
| `f` | Fault code on or off |
| `n` | Skip to the next part of the drive |
| `s` | Show connections and free memory |

## Settings

The settings are at the top of each sketch. You can also put your own in a file called `config_local.h` next to the sketch. Git ignores that file, so passwords stay out of the repository.

```cpp
#define BT_NAME  "MyDongle"
#define BT_PIN   "0000"
#define AP_PASS  "at-least-8-characters"
#define USE_BLE  0      // switch off a connection you do not need
```

The simulated car (gear ratios, acceleration, top speed) and the drive itself (the `RIDE` table) are easy to change in the sketch.

## Supported requests

| Mode | Support |
|---|---|
| `01` live data | PIDs 00, 01, 04, 05, 06, 07, 0B, 0C, 0D, 0E, 0F, 11, 14, 15 |
| `02` freeze frame | PIDs 02, 04, 05, 06, 07, 0B, 0C, 0D, 0E, 0F, 11 (frame 00) |
| `03` / `04` | Read / clear fault codes |
| AT commands | `Z` `WS` `D` `I` `@1` `RV` `DP` `DPN` `E` `L` `S` `H` `SP`. Others are answered with `OK` and ignored |

The simulated car uses ISO 9141-2. Other valid requests, such as the VIN (mode `09`), get `NO DATA`.

## Troubleshooting

| Problem | Try this |
|---|---|
| "Sketch too big" | Choose the partition scheme *Huge APP* |
| "This chip has no Bluetooth Classic" | Use an original ESP32, or set `USE_SPP` to `0` |
| Upload fails on the Atom Lite | Set the upload speed to 115200 |
| Slow answers, or the board restarts | Wi-Fi, Bluetooth Classic and Bluetooth LE share one radio and little memory. Set `USE_SPP`, `USE_WIFI` or `USE_BLE` to `0` for what you do not use |
| The phone leaves the Wi-Fi network | The network has no internet. Tell the phone to stay connected, or turn off mobile data |

## License

[MIT](LICENSE)

The web flasher uses [ESP Web Tools](https://esphome.github.io/esp-web-tools/) (Apache-2.0).

FakeOBD is an independent hobby project and is not affiliated with Elm Electronics, M5Stack or the developer of Torque.
