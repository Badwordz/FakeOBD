/*
 * ===========================================================================
 *  FakeOBD - ELM327 OBD-II simulator                       M5Stack Atom Lite version
 * ===========================================================================
 *  Pretends to be an ELM327 dongle plugged into a car that is being driven.
 *  Use it to build and test OBD apps and dashboards without sitting in a car.
 *
 *  Three ways to connect, all active at the same time:
 *    Bluetooth Classic (SPP)  name "OBDII", PIN 1234
 *    Wi-Fi                    network "WiFi_OBDII" (open), 192.168.0.10:35000
 *    Bluetooth LE             name "OBDBLE", service FFF0 (FFF1 notify, FFF2 write)
 *
 *  The simulated drive takes about 8 minutes and then repeats: engine start,
 *  throttle blips, town, country road, motorway, traffic jam, a full-throttle
 *  sprint through 5 gears, and parking.
 *
 *  Board: "M5Atom" (esp32 by Espressif), upload speed 115200
 *  RGB LED (GPIO27):    green slow blinking = waiting, green = device connected,
 *                       white flashes along with the throttle blips
 *  Button (GPIO39):     fault code P0133 on/off
 *
 *  Serial Monitor (115200):  f = fault code on/off   n = next part of the drive
 *                            s = status (connections and free memory)
 *
 *  Requires Arduino-ESP32 core 3.x and the partition scheme
 *  "Huge APP (3MB No OTA/1MB SPIFFS)".
 *
 *  MIT License - https://github.com/Badwordz/FakeOBD
 * ===========================================================================
 */

// ------------------------------------------------------------------ settings
// Your own settings can also go in a file "config_local.h" next to this sketch.
// Git ignores that file, so private names and passwords stay out of the repo.
#if __has_include("config_local.h")
  #include "config_local.h"
#endif

// connections (1 = on, 0 = off)
#ifndef USE_SPP
  #define USE_SPP   1               // Bluetooth Classic
#endif
#ifndef USE_WIFI
  #define USE_WIFI  1               // Wi-Fi access point
#endif
#ifndef USE_BLE
  #define USE_BLE   1               // Bluetooth LE
#endif

#ifndef BT_NAME
  #define BT_NAME   "OBDII"
#endif
#ifndef BT_PIN
  #define BT_PIN    "1234"
#endif
#ifndef BLE_NAME
  #define BLE_NAME  "OBDBLE"
#endif
#ifndef AP_SSID
  #define AP_SSID   "WiFi_OBDII"
#endif
#ifndef AP_PASS
  #define AP_PASS   ""              // empty = open network, otherwise at least 8 characters
#endif
#ifndef AP_CHANNEL
  #define AP_CHANNEL 6
#endif
#ifndef TCP_PORT
  #define TCP_PORT  35000
#endif

// simulation
#ifndef ECU_DELAY
  #define ECU_DELAY 40              // ms before the "car" answers, like a real K-line
#endif
#ifndef SIM_START
  #define SIM_START 1               // 1 = engine off + cranking in every lap (battery test)
#endif
#ifndef SIM_BLIPS
  #define SIM_BLIPS 1               // 1 = three throttle blips at standstill (latency test)
#endif
#ifndef LOG_REQUESTS
  #define LOG_REQUESTS 0            // 1 = print every request and answer (slows things down)
#endif

// ----------------------------------------------------------------- libraries
#include <Arduino.h>
#include <initializer_list>

#if ESP_ARDUINO_VERSION_MAJOR < 3
  #error "FakeOBD needs Arduino-ESP32 core 3.x."
#endif
#if USE_SPP
  #if !defined(CONFIG_BT_SPP_ENABLED)
    #error "This chip has no Bluetooth Classic. Use an original ESP32 (not S2, S3, C3 or C6)."
  #endif
  #include <BluetoothSerial.h>
  #include <esp_gap_bt_api.h>
  BluetoothSerial bt;
#endif
#if USE_WIFI
  #include <WiFi.h>
  WiFiServer server(TCP_PORT);
  WiFiClient client;
#endif
#if USE_BLE
  #include <BLEDevice.h>
  #include <BLEServer.h>
  #include <BLE2902.h>
#endif

// Every connection has its own ELM327 settings, so two devices that are
// connected at the same time do not disturb each other.
struct Session {
  const char* name;
  void (*write)(const uint8_t*, size_t);
  String line, last;
  bool echo, lf, spaces, headers, autoProto, searched;
  volatile bool fresh;              // a new device connected: start with default settings
};

// --------------------------------------------------------------------- board
// M5Stack Atom Lite: RGB LED and the front button
#define PIN_RGB    27
#define PIN_BUTTON 39
#ifndef LED_LEVEL
  #define LED_LEVEL 40              // RGB brightness (0-255)
#endif
void boardBegin() { pinMode(PIN_BUTTON, INPUT); }          // GPIO39 has an external pull-up
void ledShow(int state) {
  uint8_t g = state ? LED_LEVEL : 0, w = state == 2 ? LED_LEVEL : 0;
  neopixelWrite(PIN_RGB, w, g, w);
}

// ------------------------------------------------------------------- the car
#define TOP_SPEED      215.0f       // km/h
#define SHIFT_AT       6800.0f      // full-throttle upshift
#define IDLE_RPM       820.0f
#define BLIP_RPM       6500.0f
#define DOWN_AT        1700.0f      // downshift below this while braking
#define CRUISE_MIN_RPM 1800.0f      // cruising: highest gear above this
// km/h per 1000 rpm for each gear. A dashboard that works out the gear from
// speed and rpm needs the same values.
const float KMH_1000[6] = {0, 8.3f, 15.4f, 23.1f, 29.8f, 38.6f};
// full-throttle acceleration per gear in km/h per second
const float ACCEL[6]    = {0, 14.0f, 9.5f, 6.5f, 4.6f, 3.4f};

bool faultStored = true;            // P0133; cleared by mode 04
uint32_t ecuStart = 0;

// Supported PIDs (mode 01)
const uint8_t SUPPORTED[] = {0x01, 0x04, 0x05, 0x06, 0x07, 0x0B, 0x0C, 0x0D,
                             0x0E, 0x0F, 0x11, 0x14, 0x15};

// ===========================================================================
//  The drive
// ===========================================================================
//   S_ACCEL : a = target speed (km/h), b = throttle (0..1), c = shift rpm
//   S_CRUISE: a = speed, b = duration (s)
//   S_BRAKE : a = target speed, b = deceleration (km/h per s)
//   others  : b = duration (s)
enum SegType { S_OFF, S_CRANK, S_IDLE, S_BLIPS, S_ACCEL, S_CRUISE, S_BRAKE };
struct Seg { uint8_t type; float a, b, c; const char* name; };
const Seg RIDE[] = {
  // --- start
  {S_OFF,    0,   2,     0,    "engine off"},
  {S_CRANK,  0,   1.2f,  0,    "cranking"},
  {S_IDLE,   0,   3,     0,    "idle"},
  {S_BLIPS,  0,   6,     0,    "3 throttle blips"},
  {S_IDLE,   0,   2,     0,    "idle"},
  // --- town
  {S_ACCEL,  50,  0.35f, 3000, "pulling away gently"},
  {S_CRUISE, 50,  15,    0,    "50 in town"},
  {S_BRAKE,  30,  4,     0,    "speed bump ahead"},
  {S_CRUISE, 30,  4,     0,    "over the speed bump"},
  {S_ACCEL,  50,  0.4f,  3000, "back to 50"},
  {S_CRUISE, 50,  10,    0,    "50"},
  {S_BRAKE,  0,   6,     0,    "braking for a red light"},
  {S_IDLE,   0,   8,     0,    "waiting at the light"},
  // --- country road
  {S_ACCEL,  80,  0.45f, 3500, "accelerating to 80"},
  {S_CRUISE, 80,  20,    0,    "80 on a country road"},
  {S_BRAKE,  50,  4,     0,    "slowing for a bend"},
  {S_ACCEL,  80,  0.6f,  4000, "out of the bend"},
  {S_CRUISE, 80,  10,    0,    "80"},
  {S_ACCEL,  125, 0.95f, 6500, "overtaking"},
  {S_BRAKE,  100, 3,     0,    "back to 100"},
  {S_CRUISE, 100, 15,    0,    "100"},
  // --- motorway with a traffic jam
  {S_ACCEL,  130, 0.5f,  4000, "joining the motorway"},
  {S_CRUISE, 130, 40,    0,    "130 on the motorway"},
  {S_BRAKE,  90,  3,     0,    "traffic ahead"},
  {S_BRAKE,  20,  5,     0,    "traffic jam"},
  {S_CRUISE, 20,  10,    0,    "crawling"},
  {S_BRAKE,  0,   4,     0,    "stopping"},
  {S_IDLE,   0,   5,     0,    "standing still"},
  {S_ACCEL,  30,  0.3f,  2500, "jam moves on"},
  {S_CRUISE, 30,  8,     0,    "30"},
  {S_BRAKE,  0,   4,     0,    "stopping again"},
  {S_IDLE,   0,   4,     0,    "standing still"},
  {S_ACCEL,  120, 0.7f,  5500, "jam is over"},
  {S_CRUISE, 120, 20,    0,    "120"},
  {S_BRAKE,  0,   7,     0,    "stopping before the sprint"},
  {S_IDLE,   0,   3,     0,    "ready for the sprint"},
  // --- sprint through all five gears
  {S_ACCEL,  TOP_SPEED, 1.0f, SHIFT_AT, "SPRINT, full throttle 1-5"},
  {S_CRUISE, TOP_SPEED - 3, 6, 0, "top speed"},
  {S_BRAKE,  120, 5,     0,    "back to 120"},
  {S_CRUISE, 120, 15,    0,    "120"},
  // --- home
  {S_BRAKE,  50,  4,     0,    "exit"},
  {S_CRUISE, 50,  10,    0,    "50"},
  {S_BRAKE,  0,   6,     0,    "parking"},
  {S_IDLE,   0,   6,     0,    "idle"},
};
const int RIDE_N = sizeof(RIDE) / sizeof(RIDE[0]);

int      segIdx = 0;
uint32_t segT0 = 0;
int      gear = 0;
float    vSpd = 0, vRpm = 0, vThr = 12;
bool     launching = false;         // clutch slipping while pulling away
bool     shifting = false;
uint32_t shiftT0 = 0;
float    shiftFrom = 0, shiftDur = 0.35f;

float segT() { return (millis() - segT0) / 1000.0f; }
float rpmFor(float kmh, int g) { return g > 0 ? kmh * 1000.0f / KMH_1000[g] : IDLE_RPM; }
float throttlePct(float rel) { return 12 + 88 * constrain(rel, 0.0f, 1.0f); }   // closed = 12 %

bool segSkipped(int i) {
  if (!SIM_START && (RIDE[i].type == S_OFF || RIDE[i].type == S_CRANK)) return true;
  if (!SIM_BLIPS && RIDE[i].type == S_BLIPS) return true;
  return false;
}
void startSeg(int i) {
  segIdx = i; segT0 = millis();
  const Seg& sg = RIDE[i];
  launching = false;
  if (sg.type == S_ACCEL) {
    if (vSpd < 3) { gear = 1; launching = true; }
    else if (sg.b >= 0.8f) {                               // kickdown
      int g = 5;
      while (g > 1 && rpmFor(vSpd, g) < sg.c - 2500) g--;
      gear = g;
    } else if (gear == 0) {
      gear = 1; while (gear < 5 && rpmFor(vSpd, gear) > 2500) gear++;
    }
  }
  Serial.printf("%8lu ms  >> %-26s  gear %d  %3.0f km/h  %4.0f rpm\n",
                (unsigned long)millis(), sg.name, gear, vSpd, vRpm);
}
void nextSeg() {
  int i = segIdx;
  do { i = (i + 1) % RIDE_N; } while (segSkipped(i));
  startSeg(i);
}
void beginShift(int newGear, float dur) {
  shiftFrom = vRpm; gear = newGear; shifting = true; shiftT0 = millis(); shiftDur = dur;
}
bool inBlip() { return RIDE[segIdx].type == S_BLIPS && fmodf(segT(), 2.0f) < 0.8f; }

// advance the drive by dt seconds
void simStep(float dt) {
  const Seg& sg = RIDE[segIdx];
  if (shifting) {                                          // off the throttle, rpm moves to the new gear
    float k = min(1.0f, (millis() - shiftT0) / 1000.0f / shiftDur);
    vThr = 12;
    vSpd = max(0.0f, vSpd - 1.2f * dt);
    vRpm = shiftFrom + (rpmFor(vSpd, gear) - shiftFrom) * k;
    if (k >= 1) shifting = false;
    return;
  }
  switch (sg.type) {
    case S_OFF:
      vRpm = 0; vSpd = 0; vThr = 12; gear = 0;
      if (segT() >= sg.b) nextSeg();
      break;
    case S_CRANK:
      vRpm = 200;
      if (segT() >= sg.b) nextSeg();
      break;
    case S_IDLE:
      vRpm = IDLE_RPM; vThr = 12; vSpd = 0; gear = 0;
      if (segT() >= sg.b) nextSeg();
      break;
    case S_BLIPS: {
      bool b = inBlip();
      vRpm = b ? BLIP_RPM : IDLE_RPM; vThr = b ? 80 : 12;
      if (segT() >= sg.b) nextSeg();
      break;
    }
    case S_ACCEL: {
      vThr = throttlePct(sg.b);
      if (launching) {
        vRpm = sg.b >= 0.8f ? 4200 : 1500 + 1000 * sg.b;
        vSpd += ACCEL[1] * sg.b * 0.6f * dt;
        if (segT() >= (sg.b >= 0.8f ? 0.6f : 1.0f)) launching = false;
        break;
      }
      float acc = ACCEL[gear] * sg.b;
      if (vSpd > 150) acc *= max(0.12f, 1.0f - (vSpd - 150.0f) / 100.0f);   // drag
      vSpd += acc * dt;
      vRpm = rpmFor(vSpd, gear);
      if (gear == 1 && vRpm < 1500 + 2500 * sg.b) vRpm = 1500 + 2500 * sg.b;   // slipping clutch
      if (vSpd >= sg.a) { vSpd = sg.a; nextSeg(); }
      else if (vRpm >= sg.c && gear < 5) beginShift(gear + 1, sg.b >= 0.8f ? 0.35f : 0.6f);
      break;
    }
    case S_CRUISE: {
      vSpd = sg.a + 1.5f * sinf(segT() * 0.9f) + 0.6f * sinf(segT() * 2.3f);
      int want = 1;
      for (int g = 5; g >= 1; g--) if (rpmFor(vSpd, g) >= CRUISE_MIN_RPM) { want = g; break; }
      if (want > gear) { beginShift(gear + 1, 0.6f); break; }
      if (want < gear) gear = want;
      vRpm = rpmFor(vSpd, gear);
      float rel = 0.08f + vSpd * 0.0012f + (vSpd / 100) * (vSpd / 100) * 0.10f;
      vThr = throttlePct(rel + 0.03f * sinf(segT() * 1.7f));
      if (segT() >= sg.b) nextSeg();
      break;
    }
    case S_BRAKE:
      vThr = 12;
      vSpd = max(0.0f, vSpd - sg.b * dt);
      while (gear > 1 && rpmFor(vSpd, gear) < DOWN_AT) gear--;
      if (vSpd < 15) { gear = 0; vRpm = IDLE_RPM; }        // clutch in
      else vRpm = rpmFor(vSpd, gear);
      if (vSpd <= sg.a) nextSeg();
      break;
  }
}

// 0 = off, 1 = cranking, 2 = running
int engineState() {
  if (RIDE[segIdx].type == S_OFF) return 0;
  if (RIDE[segIdx].type == S_CRANK) return 1;
  return 2;
}
float simVolt() {
  switch (engineState()) {
    case 0:  return 12.55f + random(0, 10) / 100.0f;
    case 1:  return 9.9f + random(0, 50) / 100.0f;         // starter motor
    default: return 13.7f + random(0, 40) / 100.0f;        // alternator charging
  }
}
float simRpm() {
  switch (engineState()) {
    case 0:  return 0;
    case 1:  return 190 + random(0, 40);
    default: return max(0.0f, vRpm + random(-25, 25));
  }
}
float simCoolant() { return min(90.0f, 35.0f + (millis() - ecuStart) / 2000.0f); }

// ===========================================================================
//  LED, button and keeping the drive going
// ===========================================================================
#if USE_BLE
volatile bool bleConnected = false;
#endif

bool deviceConnected() {
  bool c = false;
#if USE_SPP
  c |= bt.hasClient();
#endif
#if USE_WIFI
  c |= (bool)client.connected();
#endif
#if USE_BLE
  c |= bleConnected;
#endif
  return c;
}
void updateLed() {
  static int last = -1;
  int state;                                               // 0 = off, 1 = on, 2 = throttle blip
  if (RIDE[segIdx].type == S_BLIPS) state = inBlip() ? 2 : 0;
  else if (deviceConnected()) state = 1;
  else state = (millis() / 600) % 2;
  if (state == last) return;
  last = state;
  ledShow(state);
}
void toggleFault() {
  faultStored = !faultStored;
  Serial.printf("Fault code P0133 is now %s\n", faultStored ? "STORED" : "cleared");
}
void printStatus() {
  Serial.print("Connected :");
#if USE_SPP
  if (bt.hasClient()) Serial.print(" Bluetooth");
#endif
#if USE_WIFI
  if (client.connected()) Serial.print(" Wi-Fi");
#endif
#if USE_BLE
  if (bleConnected) Serial.print(" BLE");
#endif
  if (!deviceConnected()) Serial.print(" none");
  Serial.printf("\nFree heap : %u bytes (lowest %u, largest block %u)\n", (unsigned)ESP.getFreeHeap(),
                (unsigned)ESP.getMinFreeHeap(), (unsigned)ESP.getMaxAllocHeap());
}
void background() {
  static uint32_t lastStep = millis();
  uint32_t now = millis();
  simStep((now - lastStep) / 1000.0f);
  lastStep = now;

  static bool wasBlip = false;                             // exact moment, for latency tests
  bool b = inBlip();
  if (b != wasBlip) {
    wasBlip = b;
    Serial.printf("%8lu ms     throttle %s\n", (unsigned long)now, b ? "BLIP" : "released");
  }
  updateLed();
}
// wait without freezing the drive
void waitMs(uint32_t ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) { background(); delay(1); }
}

// ===========================================================================
//  ELM327
// ===========================================================================
void elmDefaults(Session& s) {
  s.echo = true; s.lf = false; s.spaces = true; s.headers = false;
  s.autoProto = true; s.searched = false;
}

// answer from the ECU as text; with ATH1 including ISO 9141-2 header and checksum
String ecu(const Session& s, std::initializer_list<int> data) {
  uint8_t buf[16]; size_t n = 0;
  if (s.headers) { buf[n++] = 0x48; buf[n++] = 0x6B; buf[n++] = 0x10; }
  for (int v : data) if (n < sizeof(buf) - 1) buf[n++] = (uint8_t)v;
  if (s.headers) {
    uint8_t sum = 0;
    for (size_t i = 0; i < n; i++) sum += buf[i];
    buf[n++] = sum;
  }
  String out; char h[4];
  for (size_t i = 0; i < n; i++) {
    if (i && s.spaces) out += ' ';
    snprintf(h, sizeof(h), "%02X", buf[i]);
    out += h;
  }
  return out;
}

bool isSupported(uint8_t pid) {
  for (uint8_t p : SUPPORTED) if (p == pid) return true;
  return false;
}
bool isHex(const String& c) {
  for (size_t i = 0; i < c.length(); i++) if (!isxdigit((unsigned char)c[i])) return false;
  return c.length() > 0;
}

// mode 01: live data
String livePid(const Session& s, uint8_t pid) {
  if (pid == 0x00) {
    uint32_t mask = 0;
    for (uint8_t p : SUPPORTED) if (p >= 1 && p <= 0x20) mask |= 1UL << (32 - p);
    return ecu(s, {0x41, 0x00, (int)(mask >> 24), (int)(mask >> 16 & 0xFF),
                   (int)(mask >> 8 & 0xFF), (int)(mask & 0xFF)});
  }
  if (!isSupported(pid)) return "NO DATA";
  int a = 0;
  switch (pid) {
    case 0x01: return ecu(s, {0x41, 0x01, faultStored ? 0x81 : 0x00, 0x07, 0x65, 0x00});
    case 0x04: a = (int)(vThr * 2.55f * 0.9f); break;                 // engine load
    case 0x05: a = (int)simCoolant() + 40; break;                     // coolant
    case 0x06: a = 128 + random(-6, 6); break;                        // short term fuel trim
    case 0x07: a = 128 + 3; break;                                    // long term fuel trim
    case 0x0B: a = (int)(30 + vThr * 0.7f); break;                    // manifold pressure
    case 0x0C: { int r = (int)(simRpm() * 4); return ecu(s, {0x41, 0x0C, r >> 8, r & 0xFF}); }
    case 0x0D: a = constrain((int)vSpd, 0, 255); break;               // speed
    case 0x0E: a = (12 + random(0, 10)) * 2 + 128; break;             // timing advance
    case 0x0F: a = 25 + 40; break;                                    // intake air
    case 0x11: a = constrain((int)(vThr * 2.55f), 0, 255); break;     // throttle
    case 0x14: case 0x15: return ecu(s, {0x41, pid, (int)(20 + random(0, 160)), 0xFF});   // O2 sensors
  }
  return ecu(s, {0x41, pid, a});
}

// mode 02: fixed values from "the moment" P0133 was stored
String freezePid(const Session& s, uint8_t pid) {
  if (!faultStored) return "NO DATA";
  switch (pid) {
    case 0x02: return ecu(s, {0x42, pid, 0x00, 0x01, 0x33});
    case 0x04: return ecu(s, {0x42, pid, 0x00, 92});
    case 0x05: return ecu(s, {0x42, pid, 0x00, 88 + 40});
    case 0x06: return ecu(s, {0x42, pid, 0x00, 128 + 12});
    case 0x07: return ecu(s, {0x42, pid, 0x00, 128 + 6});
    case 0x0B: return ecu(s, {0x42, pid, 0x00, 48});
    case 0x0C: return ecu(s, {0x42, pid, 0x00, (2450 * 4) >> 8, (2450 * 4) & 0xFF});
    case 0x0D: return ecu(s, {0x42, pid, 0x00, 72});
    case 0x0E: return ecu(s, {0x42, pid, 0x00, 128 + 24});
    case 0x0F: return ecu(s, {0x42, pid, 0x00, 22 + 40});
    case 0x11: return ecu(s, {0x42, pid, 0x00, 45});
  }
  return "NO DATA";
}

String atCommand(Session& s, const String& a) {
  if (a == "Z" || a == "WS") {
    if (a == "Z") waitMs(500);
    elmDefaults(s);
    return "\r\rELM327 v1.5";
  }
  if (a == "D")   { elmDefaults(s); return "OK"; }
  if (a == "I")   return "ELM327 v1.5";
  if (a == "@1")  return "OBDII to RS232 Interpreter";
  if (a == "RV")  return String(simVolt(), 1) + "V";
  if (a == "DPN") return s.autoProto ? "A3" : "3";
  if (a == "DP")  return s.autoProto ? "AUTO, ISO 9141-2" : "ISO 9141-2";
  if (a == "E0" || a == "E1") s.echo = a[1] == '1';
  if (a == "L0" || a == "L1") s.lf = a[1] == '1';
  if (a == "S0" || a == "S1") s.spaces = a[1] == '1';
  if (a == "H0" || a == "H1") s.headers = a[1] == '1';
  if (a.startsWith("SP")) { s.autoProto = a == "SP0" || a.startsWith("SPA"); s.searched = false; }
  return "OK";                                             // everything else is accepted and ignored
}

String handle(Session& s, String c) {
  c.replace(" ", ""); c.toUpperCase();
  if (c.startsWith("AT")) return atCommand(s, c.substring(2));
  if (!isHex(c)) return "?";

  waitMs(ECU_DELAY);
  if (c == "03") return faultStored ? ecu(s, {0x43, 0x01, 0x33, 0x00, 0x00, 0x00, 0x00}) : String("NO DATA");
  if (c == "04") { faultStored = false; return ecu(s, {0x44}); }

  uint8_t pid = c.length() >= 4 ? strtol(c.substring(2, 4).c_str(), nullptr, 16) : 0;
  // an optional 5th digit is the number of answers to wait for, e.g. "010C1"
  if (c.startsWith("01") && (c.length() == 4 || c.length() == 5)) {
    if (s.autoProto && !s.searched) {                      // first request: look for the protocol
      s.searched = true;
      waitMs(1500);
      return "SEARCHING...\r" + livePid(s, pid);
    }
    return livePid(s, pid);
  }
  if (c.startsWith("02") && c.length() == 6 && c.endsWith("00")) return freezePid(s, pid);
  return "NO DATA";                                        // valid request, but the car does not know it
}

void sendText(Session& s, String t) {
  if (s.lf) t.replace("\r", "\r\n");
  if (t.length()) s.write((const uint8_t*)t.c_str(), t.length());
}
void receive(Session& s, const uint8_t* d, size_t n) {
  for (size_t i = 0; i < n; i++) {
    char ch = (char)d[i];
    if (ch == '\n' || ch == '\0') continue;
    if (ch != '\r') { if (s.line.length() < 64) s.line += ch; continue; }
    String cmd = s.line;
    s.line = "";
    if (s.echo) sendText(s, cmd + "\r");
    if (cmd == "") cmd = s.last;                           // just Enter repeats the last command
    else s.last = cmd;
    String r = cmd == "" ? String("?") : handle(s, cmd);
    sendText(s, r + "\r\r>");
#if LOG_REQUESTS
    r.replace("\r", " | ");
    Serial.printf("[%s] %s -> %s\n", s.name, cmd.c_str(), r.c_str());
#endif
  }
}
// a new device starts with a clean ELM327
void checkFresh(Session& s) {
  if (!s.fresh) return;
  s.fresh = false;
  s.line = ""; s.last = "";
  elmDefaults(s);
}

// ===========================================================================
//  Bluetooth Classic
// ===========================================================================
#if USE_SPP
void sppWrite(const uint8_t* d, size_t n) { if (bt.hasClient()) bt.write(d, n); }
Session spp = {"BT", sppWrite, "", "", true, false, true, false, true, false, true};

void sppEvent(esp_spp_cb_event_t ev, esp_spp_cb_param_t*) {
  if (ev == ESP_SPP_SRV_OPEN_EVT) { spp.fresh = true; Serial.println("[BT] device connected"); }
  if (ev == ESP_SPP_CLOSE_EVT)    Serial.println("[BT] device disconnected");
}
void sppAuth(boolean ok) { Serial.println(ok ? "[BT] paired" : "[BT] pairing FAILED (wrong PIN?)"); }

// Pair with a fixed PIN, like the cheap dongles do. When the core is built with
// Secure Simple Pairing, BluetoothSerial has no setPin(); it does still answer a
// PIN request with its own stored PIN, so that is filled in here.
#if defined(CONFIG_BT_SSP_ENABLED)
extern esp_bt_pin_code_t _pin_code;
extern uint8_t _pin_code_len;
void sppPin(const char* p) {
  _pin_code_len = strlen(p);
  memcpy(_pin_code, p, _pin_code_len);
  esp_bt_gap_set_pin(ESP_BT_PIN_TYPE_FIXED, _pin_code_len, _pin_code);
}
#else
void sppPin(const char* p) { bt.setPin(p, strlen(p)); }
#endif

void sppBegin() {
#if defined(CONFIG_BT_SSP_ENABLED)
  bt.disableSSP();
#endif
  bt.onAuthComplete(sppAuth);
  bt.register_callback(sppEvent);
  if (!bt.begin(BT_NAME, false, !USE_BLE)) { Serial.println("Bluetooth : FAILED to start"); return; }
  sppPin(BT_PIN);
  Serial.printf("Bluetooth : \"%s\", PIN %s, %s\n", BT_NAME, BT_PIN, bt.getBtAddressString().c_str());
}
void sppLoop() {
  checkFresh(spp);
  uint8_t buf[64]; size_t n = 0;
  while (n < sizeof(buf) && bt.available()) buf[n++] = bt.read();
  receive(spp, buf, n);
}
#endif

// ===========================================================================
//  Wi-Fi
// ===========================================================================
#if USE_WIFI
void tcpWrite(const uint8_t* d, size_t n) { if (client.connected()) client.write(d, n); }
Session tcp = {"WiFi", tcpWrite, "", "", true, false, true, false, true, false, true};

void wifiBegin() {
  WiFi.mode(WIFI_AP);
  IPAddress ip(192, 168, 0, 10), mask(255, 255, 255, 0);
  WiFi.softAPConfig(ip, ip, mask);
  bool open = strlen(AP_PASS) == 0;
  if (!WiFi.softAP(AP_SSID, open ? nullptr : AP_PASS, AP_CHANNEL, 0, 3)) {
    Serial.println("Wi-Fi     : FAILED to start (password shorter than 8 characters?)");
    return;
  }
  server.begin();
  server.setNoDelay(true);
  Serial.printf("Wi-Fi     : \"%s\" (%s), %s:%d\n", AP_SSID, open ? "open" : "password set",
                WiFi.softAPIP().toString().c_str(), TCP_PORT);
}
void wifiLoop() {
  WiFiClient nc = server.accept();
  if (nc) {                                                // the newest device wins
    if (client.connected()) client.stop();
    client = nc;
    client.setNoDelay(true);
    tcp.fresh = true;
    Serial.println("[WiFi] device connected");
  }
  checkFresh(tcp);
  uint8_t buf[64];
  int n = client.connected() ? client.available() : 0;
  if (n > 0) n = client.read(buf, min(n, (int)sizeof(buf)));
  if (n > 0) receive(tcp, buf, n);
}
#endif

// ===========================================================================
//  Bluetooth LE
// ===========================================================================
#if USE_BLE
BLECharacteristic* bleNotify = nullptr;
char bleBuf[256];                                          // filled by the BLE task
volatile uint16_t bleHead = 0, bleTail = 0;
portMUX_TYPE bleMux = portMUX_INITIALIZER_UNLOCKED;

void bleWrite(const uint8_t* d, size_t n) {
  for (size_t i = 0; i < n && bleConnected; i += 20) {     // 20 bytes fit in the default MTU
    bleNotify->setValue((uint8_t*)d + i, min((size_t)20, n - i));
    bleNotify->notify();
    delay(3);
  }
}
Session ble = {"BLE", bleWrite, "", "", true, false, true, false, true, false, true};

class BleServerCb : public BLEServerCallbacks {
  void onConnect(BLEServer*) override {
    ble.fresh = true; bleConnected = true; Serial.println("[BLE] device connected");
  }
  void onDisconnect(BLEServer* s) override {
    bleConnected = false; Serial.println("[BLE] device disconnected");
    s->getAdvertising()->start();                          // visible again for the next device
  }
};
class BleWriteCb : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* c) override {
    auto v = c->getValue();
    portENTER_CRITICAL(&bleMux);
    for (size_t i = 0; i < v.length(); i++) {
      uint16_t next = (bleHead + 1) % sizeof(bleBuf);
      if (next == bleTail) break;
      bleBuf[bleHead] = v[i]; bleHead = next;
    }
    portEXIT_CRITICAL(&bleMux);
  }
};
void bleBegin() {
  BLEDevice::init(BLE_NAME);
  BLEServer* srv = BLEDevice::createServer();
  srv->setCallbacks(new BleServerCb());
  BLEService* svc = srv->createService(BLEUUID((uint16_t)0xFFF0));
  bleNotify = svc->createCharacteristic(BLEUUID((uint16_t)0xFFF1),
                BLECharacteristic::PROPERTY_NOTIFY | BLECharacteristic::PROPERTY_READ);
  bleNotify->addDescriptor(new BLE2902());
  BLECharacteristic* wr = svc->createCharacteristic(BLEUUID((uint16_t)0xFFF2),
                BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  wr->setCallbacks(new BleWriteCb());
  svc->start();
  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(BLEUUID((uint16_t)0xFFF0));
  adv->setScanResponse(true);
  BLEDevice::startAdvertising();
  Serial.printf("BLE       : \"%s\", service FFF0 (FFF1 notify, FFF2 write)\n", BLE_NAME);
}
void bleLoop() {
  checkFresh(ble);
  uint8_t buf[64]; size_t n = 0;
  portENTER_CRITICAL(&bleMux);
  while (n < sizeof(buf) && bleTail != bleHead) {
    buf[n++] = bleBuf[bleTail]; bleTail = (bleTail + 1) % sizeof(bleBuf);
  }
  portEXIT_CRITICAL(&bleMux);
  receive(ble, buf, n);
}
#endif

// ===========================================================================
void setup() {
  Serial.begin(115200);
  delay(300);
  boardBegin();
  Serial.println("\n=== FakeOBD - ELM327 simulator ===");
#if USE_WIFI
  wifiBegin();
#endif
#if USE_BLE
  bleBegin();
#endif
#if USE_SPP
  sppBegin();
#endif
  Serial.printf("Free heap : %u bytes\n", (unsigned)ESP.getFreeHeap());
  Serial.println("Commands  : f = fault code on/off, n = next part of the drive, s = status\n");
  ecuStart = millis();
  int i = 0;
  while (segSkipped(i)) i++;
  startSeg(i);
}

void loop() {
  static uint32_t pressedAt = 0;
  static bool handled = false;
  if (digitalRead(PIN_BUTTON) == LOW) {
    if (!pressedAt) pressedAt = millis() | 1;
    if (!handled && millis() - pressedAt > 50) { handled = true; toggleFault(); }
  } else { pressedAt = 0; handled = false; }

  while (Serial.available()) {
    switch (Serial.read()) {
      case 'f': case 'F': toggleFault(); break;
      case 'n': case 'N': shifting = false; nextSeg(); break;
      case 's': case 'S': printStatus(); break;
    }
  }
#if USE_SPP
  sppLoop();
#endif
#if USE_WIFI
  wifiLoop();
#endif
#if USE_BLE
  bleLoop();
#endif
  background();
  delay(1);
}
