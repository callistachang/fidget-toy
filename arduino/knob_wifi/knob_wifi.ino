/*
  Haptic knob with live tuning over WiFi.

  Same hardware and motor setup as closed_loop.ino. All haptic parameters live
  in a Params struct and can be changed from the tuning page in ../../web,
  either over UDP from a laptop on the same WiFi, or through a WebSocket the
  knob opens to the hosted server (SERVER_HOST below).

  Cores:
    core 1  Arduino loop(): FOC + calculateVoltage only. Never touches WiFi.
    core 0  netTask(): WiFi, mDNS, UDP, WebSocket. Shares Params/Telemetry with loop()
            through a spinlock; a copy is a few dozen bytes.

  Protocol (one plain-text line per UDP packet or WebSocket message):
    laptop -> knob :4210   "P mode=0 n=8 k=7.5 ..."  set params (any subset)
                           "X"  disable driver now      "E"  re-enable
                           "H 1|2|3|4"  play a WebHaptics pulse now: success, nudge, error, buzz
                           (with tone > 0, each click also plays a chiptune note)
    knob -> laptop :4211   "T <ms> <angle> <vel> <volt> <detent> <enabled> <spring center>" 50 Hz
                           "P ..."  params in use, 1 Hz
                           "S hz=<FOC loop rate> rssi=<dBm>", 1 Hz
  Over UDP, replies go to whichever address last sent a packet. Over the
  WebSocket (wss://SERVER_HOST/knob) the same lines flow both ways. A laptop
  sending UDP wins: the knob drops the WebSocket while UDP packets keep coming
  and reconnects LOCAL_TIMEOUT_MS after they stop. With no packets the knob
  keeps its last params.
*/
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <Adafruit_GC9A01A.h>
#include <ESPmDNS.h>
#include <SimpleFOC.h>
#include <SPI.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebSocketsClient.h>
#include <Wire.h>
#include "HapticPlayback.h"
#include "secrets.h"

constexpr int ENABLE_PIN = 23;
// Encoder I2C clock. The encoder read is most of each FOC loop, so this sets
// the loop rate, which is also the sample rate of chiptune notes.
constexpr uint32_t I2C_CLOCK_HZ = 400000;
constexpr float MOTOR_VOLTAGE_LIMIT = 1.4f;  // clicks, springs, flywheel (vmax tops out here)
constexpr float PULSE_VOLTAGE_LIMIT = 2.5f;  // brief WebHaptics pulses only; the motor's hard cap
constexpr int LCD_SCK = 13;
constexpr int LCD_MOSI = 19;
constexpr int LCD_CS = 4;
constexpr int LCD_DC = 16;
constexpr int LCD_RST = 17;

constexpr uint16_t LISTEN_PORT = 4210;
constexpr uint16_t REPLY_PORT = 4211;

// Hosted tuning server. The knob dials out to it, so it works from anywhere
// the knob can reach the internet. Set SERVER_HOST to "" to use UDP only.
constexpr char SERVER_HOST[] = "knob.rcdis.co";
constexpr uint16_t SERVER_PORT = 443;
constexpr char SERVER_PATH[] = "/knob";
constexpr uint32_t LOCAL_TIMEOUT_MS = 3000;  // UDP silence before handing back to SERVER_HOST

BLDCMotor motor(7);
BLDCDriver6PWM driver(25, 26, 27, 14, 32, 33, ENABLE_PIN);
MagneticSensorI2C encoder(MT6701_I2C);
Adafruit_GC9A01A lcd(&SPI, LCD_DC, LCD_CS, LCD_RST);
GFXcanvas16 detentDigit(72, 32);

// ---------------------------------------------------------------- params

enum Mode { MODE_DETENTS = 0, MODE_SPRING = 1, MODE_FREE = 2, MODE_FLYWHEEL = 3 };
enum Shape { SHAPE_LINEAR = 0, SHAPE_SINE = 1, SHAPE_NOTCH = 2 };

// All fields are floats so one table can parse and clamp them; integer fields
// are rounded on receipt.
struct Params {
  float mode = MODE_DETENTS;
  float n = 6;           // clicks per turn
  float k = 7.5f;        // stiffness V/rad
  float d = 0.015f;      // damping V/(rad/s)
  float snap = 0.55f;    // fraction of a step before snapping
  float dead = 0.01745f; // deadband rad
  float vmax = 1.4f;     // output cap V
  float tf = 0.02f;      // velocity low-pass s
  float shape = SHAPE_LINEAR;
  float round = 0;       // rounded clicks: -1 pointy (triangle), 0 pure sine, 1 flat-topped
  float lo = 1, hi = 0;  // end stops (detent index); lo > hi means none
  float kwall = 20;      // wall stiffness V/rad
  float assist = 0.05f;  // flywheel: V per rad/s of lag behind the virtual flywheel
  float decel = 20;      // flywheel: how fast the virtual flywheel slows, rad/s^2
  float vstart = 6;      // flywheel engages above this speed, rad/s
  float fxgain = 1;      // WebHaptics pulse strength, fraction of PULSE_VOLTAGE_LIMIT
  float tone = 0;        // chiptune: pitch of click 0 in Hz; 0 = silent clicks
  float tvol = 1;        // chiptune: note loudness, V of square wave
  float tlen = 120;      // chiptune: note length ms (fades out over it)
};

struct Field {
  const char* key;
  float Params::*member;
  float min, max;
  bool integer;
};

// Safe ranges. snap below 0.5 would make the knob bounce between two detents.
constexpr Field FIELDS[] = {
  {"mode", &Params::mode, 0, 3, true},
  {"n", &Params::n, 2, 64, true},
  {"k", &Params::k, 0, 30, false},
  {"d", &Params::d, 0, 0.2f, false},
  {"snap", &Params::snap, 0.5f, 0.95f, false},
  {"dead", &Params::dead, 0, 0.2f, false},
  {"vmax", &Params::vmax, 0, MOTOR_VOLTAGE_LIMIT, false},
  {"tf", &Params::tf, 0.001f, 0.2f, false},
  {"shape", &Params::shape, 0, 2, true},
  {"round", &Params::round, -1, 1, false},
  {"lo", &Params::lo, -999, 999, true},
  {"hi", &Params::hi, -999, 999, true},
  {"kwall", &Params::kwall, 0, 60, false},
  {"assist", &Params::assist, 0, 0.3f, false},
  {"decel", &Params::decel, 0.5f, 300, false},
  {"vstart", &Params::vstart, 0.5f, 50, false},
  {"fxgain", &Params::fxgain, 0, 1, false},
  {"tone", &Params::tone, 0, 400, false},
  {"tvol", &Params::tvol, 0, PULSE_VOLTAGE_LIMIT, false},
  {"tlen", &Params::tlen, 10, 500, false},
};

struct Telemetry {
  uint32_t ms = 0;
  float angle = 0;
  float velocity = 0;
  float voltage = 0;
  int detent = 0;
  bool enabled = false;
  float springCenter = 0;
  uint32_t loopHz = 0;
};

// Shared between cores; only touch inside portENTER_CRITICAL(&shared).
portMUX_TYPE shared = portMUX_INITIALIZER_UNLOCKED;
Params sharedParams;
uint32_t sharedParamsVersion = 0;
Telemetry sharedTelemetry;
volatile bool stopRequested = false;
volatile bool enableRequested = false;
volatile int pulseRequested = 0;  // WebHaptics pattern to play now: 1 success, 2 nudge, 3 error, 4 buzz

// ---------------------------------------------------------------- display

constexpr uint16_t TICK_COLOR = 0x4208;
constexpr uint16_t ACTIVE_COLOR = 0x07FF;

float origin = 0;
int detent = 0;
float springCenter = 0;  // spring mode: the angle it pulls back to
bool ready = false;
bool lcdReady = false;
int lcdTicks = 0;      // tick count currently drawn
int lcdActive = 0;     // highlighted tick
int lcdNumber = 0;     // number shown in the middle

// Tick i of n, starting at the top and going clockwise.
void tickPosition(int i, int n, int16_t& x, int16_t& y) {
  const float a = _2PI * i / n;
  x = static_cast<int16_t>(lroundf(120 + 100 * sinf(a)));
  y = static_cast<int16_t>(lroundf(120 - 100 * cosf(a)));
}

void drawTick(int i, int n, uint16_t color) {
  int16_t x, y;
  tickPosition(i, n, x, y);
  lcd.fillCircle(x, y, 4, color);
}

void drawNumber(int number) {
  // Send only the digits' rectangle over SPI during motor control.
  char text[8];
  snprintf(text, sizeof(text), "%d", number);
  detentDigit.fillScreen(0);
  detentDigit.setCursor((detentDigit.width() - 24 * static_cast<int>(strlen(text))) / 2, 0);
  detentDigit.print(text);
  lcd.drawRGBBitmap(84, 104, detentDigit.getBuffer(), detentDigit.width(), detentDigit.height());
}

// Redraws only what changed: the tick ring when n changes, else two ticks.
void updateDisplay(int n, int active, int number) {
  if (!lcdReady) return;
  if (n != lcdTicks) {
    for (int i = 0; i < lcdTicks; i++) drawTick(i, lcdTicks, 0);
    for (int i = 0; i < n; i++) drawTick(i, n, TICK_COLOR);
    lcdTicks = n;
    lcdActive = -1;
  }
  if (active != lcdActive) {
    if (lcdActive >= 0) drawTick(lcdActive, n, TICK_COLOR);
    drawTick(active, n, ACTIVE_COLOR);
    lcdActive = active;
  }
  if (number != lcdNumber) {
    drawNumber(number);
    lcdNumber = number;
  }
}

void initDisplay() {
  if (!detentDigit.getBuffer() || !SPI.begin(LCD_SCK, -1, LCD_MOSI, LCD_CS)) {
    Serial.println("LCD init failed.");
    return;
  }
  lcd.begin(20000000);
  lcd.fillScreen(0);
  detentDigit.setTextSize(4);
  detentDigit.setTextColor(ACTIVE_COLOR);
  lcdReady = true;
  lcdNumber = -1;
  updateDisplay(static_cast<int>(Params{}.n), 0, 0);
}

// ---------------------------------------------------------------- network (core 0)

WiFiUDP udp;
IPAddress peer;  // whoever last sent us a packet
bool havePeer = false;
uint32_t lastUdpMs = 0;
bool localActive = false;  // a laptop on this WiFi is sending UDP; it wins over SERVER_HOST
WebSocketsClient server;
bool serverConnected = false;

void connectWifi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);  // modem sleep adds 100+ ms of latency
  Serial.printf("Connecting to %s", WIFI_SSID);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  for (int attempts = 0; WiFi.status() != WL_CONNECTED && attempts < 20; attempts++) {
    delay(500);
    Serial.print(".");
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("\nWiFi connected. IP %s, RSSI %d dBm\n",
                  WiFi.localIP().toString().c_str(), WiFi.RSSI());
  } else {
    Serial.println("\nWiFi connection failed; will keep retrying every 5 s.");
  }
}

int formatParams(char* out, size_t size, const Params& p) {
  int used = snprintf(out, size, "P");
  for (const Field& f : FIELDS) {
    used += snprintf(out + used, size - used, " %s=%g", f.key, p.*f.member);
  }
  return used;
}

void applyParamLine(char* line) {
  Params p;
  portENTER_CRITICAL(&shared);
  p = sharedParams;
  portEXIT_CRITICAL(&shared);

  char* save = nullptr;
  for (char* token = strtok_r(line + 1, " \t\r\n", &save); token;
       token = strtok_r(nullptr, " \t\r\n", &save)) {
    char* eq = strchr(token, '=');
    if (!eq) continue;
    *eq = '\0';
    const float value = strtof(eq + 1, nullptr);
    if (!std::isfinite(value)) continue;
    for (const Field& f : FIELDS) {
      if (strcmp(token, f.key) != 0) continue;
      const float clamped = std::clamp(value, f.min, f.max);
      p.*f.member = f.integer ? roundf(clamped) : clamped;
    }
  }

  portENTER_CRITICAL(&shared);
  sharedParams = p;
  sharedParamsVersion++;
  portEXIT_CRITICAL(&shared);
}

void handlePacket(char* line) {
  switch (line[0]) {
    case 'P': applyParamLine(line); break;
    case 'X':
      digitalWrite(ENABLE_PIN, LOW);  // cut power now; loop() finishes the job
      stopRequested = true;
      break;
    case 'E': enableRequested = true; break;
    case 'H': pulseRequested = std::clamp(atoi(line + 1), 1, 4); break;
  }
}

void send(const char* text, int length) {
  if (localActive) {
    udp.beginPacket(peer, REPLY_PORT);
    udp.write(reinterpret_cast<const uint8_t*>(text), length);
    udp.endPacket();
  }
  if (serverConnected) server.sendTXT(text, length);
}

void onServerEvent(WStype_t type, uint8_t* payload, size_t length) {
  switch (type) {
    case WStype_CONNECTED:
      serverConnected = true;
      Serial.printf("Connected to wss://%s%s\n", SERVER_HOST, SERVER_PATH);
      break;
    case WStype_DISCONNECTED:
      if (serverConnected) Serial.println("Server disconnected; retrying.");
      serverConnected = false;
      break;
    case WStype_TEXT: {
      char line[512];
      const size_t n = std::min(length, sizeof(line) - 1);
      memcpy(line, payload, n);
      line[n] = '\0';
      handlePacket(line);
      break;
    }
    default: break;
  }
}

void netTask(void*) {
  connectWifi();
  bool mdnsStarted = false;
  udp.begin(LISTEN_PORT);
  if (SERVER_HOST[0]) {
    server.beginSSL(SERVER_HOST, SERVER_PORT, SERVER_PATH);  // no CA: encrypted, not verified
    server.onEvent(onServerEvent);
    server.setReconnectInterval(5000);
    server.enableHeartbeat(15000, 3000, 2);
  }

  uint32_t lastWifiCheck = 0, lastTelemetry = 0, lastEcho = 0;
  char buffer[512];

  for (;;) {
    const uint32_t now = millis();

    if (now - lastWifiCheck >= 5000) {
      lastWifiCheck = now;
      if (WiFi.status() != WL_CONNECTED) {
        Serial.println("WiFi lost. Attempting to reconnect...");
        WiFi.reconnect();
      } else if (!mdnsStarted && MDNS.begin("knob")) {
        mdnsStarted = true;
        MDNS.addService("knob", "udp", LISTEN_PORT);
        Serial.printf("Listening on knob.local (%s) UDP %u\n",
                      WiFi.localIP().toString().c_str(), LISTEN_PORT);
      }
    }

    while (udp.parsePacket() > 0) {
      const int length = udp.read(buffer, sizeof(buffer) - 1);
      if (length <= 0) continue;
      buffer[length] = '\0';
      peer = udp.remoteIP();
      havePeer = true;
      lastUdpMs = millis();
      handlePacket(buffer);
    }

    const bool local = havePeer && millis() - lastUdpMs < LOCAL_TIMEOUT_MS;
    if (local != localActive) {
      localActive = local;
      if (local) {
        Serial.printf("Local server %s took over; leaving %s.\n", peer.toString().c_str(), SERVER_HOST);
        if (serverConnected) server.disconnect();
        serverConnected = false;
      } else {
        Serial.printf("Local server quiet; going back to %s.\n", SERVER_HOST);
      }
    }
    if (SERVER_HOST[0] && !localActive && WiFi.status() == WL_CONNECTED) server.loop();

    if ((localActive || serverConnected) && WiFi.status() == WL_CONNECTED) {
      if (now - lastTelemetry >= 20) {
        lastTelemetry = now;
        Telemetry t;
        portENTER_CRITICAL(&shared);
        t = sharedTelemetry;
        portEXIT_CRITICAL(&shared);
        const int length = snprintf(buffer, sizeof(buffer), "T %lu %.4f %.3f %.3f %d %d %.4f",
                                    static_cast<unsigned long>(t.ms), t.angle, t.velocity,
                                    t.voltage, t.detent, t.enabled ? 1 : 0, t.springCenter);
        send(buffer, length);
      }
      if (now - lastEcho >= 1000) {
        lastEcho = now;
        Params p;
        uint32_t hz;
        portENTER_CRITICAL(&shared);
        p = sharedParams;
        hz = sharedTelemetry.loopHz;
        portEXIT_CRITICAL(&shared);
        send(buffer, formatParams(buffer, sizeof(buffer), p));
        send(buffer, snprintf(buffer, sizeof(buffer), "S hz=%lu rssi=%d",
                              static_cast<unsigned long>(hz), WiFi.RSSI()));
      }
    }

    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

// ---------------------------------------------------------------- motor (core 1)

void stop(const char* message) {
  ready = false;
  digitalWrite(ENABLE_PIN, LOW);
  if (driver.initialized) motor.disable();
  Serial.println(message);
}

void setup() {
  pinMode(ENABLE_PIN, OUTPUT);
  digitalWrite(ENABLE_PIN, LOW);
  Serial.begin(115200);
  initDisplay();

  // WiFi comes up on core 0 while the motor calibrates here.
  xTaskCreatePinnedToCore(netTask, "net", 8192, nullptr, 1, nullptr, 0);

  // Check that the encoder responds before enabling the motor.
  if (!Wire.begin(21, 22, I2C_CLOCK_HZ)) {
    return stop("Encoder init failed.");
  }
  Wire.setTimeOut(25);
  Wire.beginTransmission(MT6701_I2C.chip_address);
  Wire.write(MT6701_I2C.angle_register);
  if (Wire.endTransmission(false) != 0 ||
      Wire.requestFrom(MT6701_I2C.chip_address, size_t{2}) != 2) {
    return stop("Encoder init failed.");
  }
  encoder.init(&Wire);

  // driver configuration
  driver.voltage_power_supply = 5.0f;
  driver.voltage_limit = 5.0f;
  driver.dead_zone = 0.02f;
  if (!driver.init()) {
    return stop("Driver init failed.");
  }

  // motor configuration
  motor.linkDriver(&driver);
  motor.linkSensor(&encoder);
  motor.updateVoltageLimit(PULSE_VOLTAGE_LIMIT);  // calculateVoltage keeps the rest under vmax
  motor.voltage_sensor_align = 1.0f;
  motor.torque_controller = TorqueControlType::voltage;
  motor.controller = MotionControlType::torque;
  motor.LPF_velocity.Tf = Params{}.tf;
  if (!motor.init()) {
    return stop("Motor init failed.");
  }

  if (!motor.initFOC()) {
    return stop("Alignment failed.");
  }

  origin = motor.shaftAngle();
  Serial.println("Detent=0");

  ready = true;
}

// One click's hump, for phase t in [-pi, pi] (a whole step). Always slope 1 at
// the center, so round never changes how stiff the click feels at rest.
//   round < 0: blend towards a triangle, peaking sharply at a quarter step
//   round = 0: a pure sine
//   round > 0: squash the sine with tanh into a flat top that holds its pull
//              across most of the step (up to ~2.5x stiffer at the center)
float roundedWave(float t, float round) {
  const float s = sinf(t);
  if (round < 0) {
    const float a = std::abs(t);
    const float triangle = std::copysign(a <= _PI_2 ? a : _PI - a, t);
    return (1 + round) * s - round * triangle;
  }
  const float g = 2.5f * round;
  if (g < 1e-3f) return s;
  return tanhf(g * s) / tanhf(g);
}

// Restoring torque for displacement x (past the deadband) from a detent.
float shapeVoltage(float x, float spacing, const Params& p) {
  switch (static_cast<int>(p.shape)) {
    case SHAPE_SINE: {
      // Same slope as linear at the center; round picks the hump's shape. The
      // peak is held under vmax so the wave is never clipped flat. Callers pass
      // the raw offset (no deadband): the wave repeats every click, so the
      // curve is one smooth wave all the way round, whichever click is current.
      const amplitude = std::min(p.k * spacing / _2PI, p.vmax);
      return -amplitude * roundedWave(_2PI * x / spacing, p.round);
    }
    case SHAPE_NOTCH: {
      // Full stiffness close in, then a constant hold.
      const float edge = spacing / 6;
      return -p.k * std::clamp(x, -edge, edge);
    }
    default:
      return -p.k * x;
  }
}

// Flywheel coasting. A flick above vstart sets a virtual flywheel spinning at
// that speed, and it slows by decel every second. The motor only pulls the
// real knob towards the flywheel's speed (never past it), so a coast always
// ends: once the flywheel is below vstart, or the knob is grabbed, the clicks
// take over again. Returns whether the knob is coasting.
bool updateCoast(float& coast, float velocity, float dt, const Params& p) {
  if (coast == 0) {
    if (std::abs(velocity) <= p.vstart) return false;
    coast = velocity;
  }
  const float dir = std::copysign(1.0f, coast);
  coast -= dir * p.decel * dt;
  if (velocity * dir > coast * dir) coast = velocity;  // flicked again, faster
  if (coast * dir < p.vstart || velocity * dir < 0.5f * p.vstart) {
    coast = 0;  // spun down, or grabbed
    return false;
  }
  return true;
}

float calculateVoltage(int& detent, float& coast, float springCenter, float angle, float velocity,
                       float dt, const Params& p) {
  if (!std::isfinite(angle) || !std::isfinite(velocity)) {
    return 0.0f;
  }

  const int mode = static_cast<int>(p.mode);
  const float spacing = _2PI / p.n;
  float voltage;

  if (mode == MODE_FREE) {
    voltage = -p.d * velocity;
  } else if (mode == MODE_SPRING) {
    // One center: where the knob was when spring mode started. No snapping.
    const float offset = angle - springCenter;
    const float displacement = offset - std::clamp(offset, -p.dead, p.dead);
    voltage = (-p.k * displacement) - (p.d * velocity);
  } else {
    float offset = angle - (detent * spacing);

    // change detents, if the knob turns far enough (snap fraction of a step)
    const float threshold = p.snap * spacing;
    const float distance = std::abs(offset);
    if (distance > threshold) {
      const int steps = static_cast<int>(std::ceil((distance - threshold) / spacing));
      detent += offset > 0 ? steps : -steps;
    }

    // end stops: never leave [lo, hi]
    const int lo = static_cast<int>(p.lo), hi = static_cast<int>(p.hi);
    const bool stops = lo <= hi;
    if (stops) detent = std::clamp(detent, lo, hi);
    offset = angle - (detent * spacing);

    // exclude deadband...
    const float displacement = offset - std::clamp(offset, -p.dead, p.dead);
    const bool pastWall = stops && ((detent == hi && offset > 0) || (detent == lo && offset < 0));

    if (pastWall) {
      coast = 0;
      voltage = (-p.kwall * displacement) - (p.d * velocity);
    } else if (mode == MODE_FLYWHEEL && updateCoast(coast, velocity, dt, p)) {
      voltage = p.assist * (coast - velocity);
    } else {
      const sine = static_cast<int>(p.shape) == SHAPE_SINE;
      voltage = shapeVoltage(sine ? offset : displacement, spacing, p) - (p.d * velocity);
    }
  }

  return std::clamp(voltage, -p.vmax, p.vmax);
}

Params params;
uint32_t paramsVersion = 0;
uint32_t loopCount = 0;
uint32_t loopWindowStart = 0;
uint32_t loopHz = 0;

float coastSpeed = 0;  // virtual flywheel speed, rad/s; 0 when not coasting
uint32_t lastLoopUs = 0;
HapticPlayback playback;

int wrap(int value, int n) { return (value % n + n) % n; }

// WebHaptics pulse, played only when the page asks ("H <n>"), in any mode.
// It is a 100 Hz buzz on top of whatever the knob is doing; while it plays the
// pull is squeezed to leave room for both halves of the buzz, as in
// closed_loop_i2c_haptics.
float addPulse(float voltage, uint32_t nowUs) {
  if (const int request = pulseRequested) {
    pulseRequested = 0;
    static constexpr Preset patterns[] = {Preset::Success, Preset::Nudge, Preset::Error, Preset::Buzz};
    playback.start(patterns[request - 1], nowUs);
  }
  const auto pulse = playback.sample(nowUs);
  if (pulse.intensity <= 0) return voltage;
  // Pulses get their own, higher cap: at full strength they reach
  // PULSE_VOLTAGE_LIMIT, nearly twice what a click can. The click's pull
  // (still under vmax) is squeezed into whatever room the buzz leaves.
  const float peak = PULSE_VOLTAGE_LIMIT * params.fxgain * pulse.intensity;
  const float room = std::max(0.0f, PULSE_VOLTAGE_LIMIT - peak);
  voltage = std::clamp(voltage, -room, room) + PULSE_VOLTAGE_LIMIT * params.fxgain * pulse.amplitude;
  return std::clamp(voltage, -PULSE_VOLTAGE_LIMIT, PULSE_VOLTAGE_LIMIT);
}

// Chiptune. With tone > 0, every new click plays a short square-wave note
// through the motor coils, which buzz like a tiny speaker. Clicks walk up a
// major scale from tone (do re mi fa sol la ti do), so a turn plays a melody. The wave
// is symmetric, so it adds no net torque; like a pulse it gets the higher cap
// and squeezes the click's pull into the room left. The FOC loop is the sample
// rate: notes well under half the loop rate ("motor loop" on the page) sound
// cleanest, higher ones get gritty, which suits chiptune anyway.
constexpr int MAJOR[] = {0, 2, 4, 5, 7, 9, 11};  // do re mi fa sol la ti, semitones above do
float noteHz = 0;  // 0 when no note is playing
uint32_t noteStartUs = 0;

void startNote(int click, uint32_t nowUs) {
  const int octave = click / 7, degree = click % 7;  // click is already 0..n-1
  noteHz = std::min(params.tone * exp2f((12 * octave + MAJOR[degree]) / 12.0f), 4000.0f);
  noteStartUs = nowUs;
}

float addNote(float voltage, uint32_t nowUs) {
  if (noteHz <= 0) return voltage;
  const uint32_t elapsed = nowUs - noteStartUs;
  const float length = params.tlen * 1000;
  if (elapsed >= length) {
    noteHz = 0;
    return voltage;
  }
  const float amp = params.tvol * (1 - elapsed / length);  // linear fade, a classic chip "pluck"
  const float cycles = elapsed * 1e-6f * noteHz;
  const float square = (cycles - floorf(cycles)) < 0.5f ? amp : -amp;
  const float room = std::max(0.0f, PULSE_VOLTAGE_LIMIT - amp);
  return std::clamp(std::clamp(voltage, -room, room) + square, -PULSE_VOLTAGE_LIMIT, PULSE_VOLTAGE_LIMIT);
}

// Hold the knob where it is now: nearest click, spring centered right here.
void recenter() {
  coastSpeed = 0;
  playback.cancel();
  noteHz = 0;
  const float angle = motor.shaftAngle() - origin;
  detent = static_cast<int>(lroundf(angle / (_2PI / params.n)));
  springCenter = angle;
}

void loop() {
  if (!ready) {
    return;
  }

  // Pick up new params from core 0. A plain read of the version is enough
  // to decide; the copy itself happens under the lock.
  if (sharedParamsVersion != paramsVersion) {
    const Params old = params;
    portENTER_CRITICAL(&shared);
    params = sharedParams;
    paramsVersion = sharedParamsVersion;
    portEXIT_CRITICAL(&shared);
    motor.LPF_velocity.Tf = params.tf;
    if (params.n != old.n || params.mode != old.mode) {
      recenter();  // spacing or meaning changed
    }
  }

  if (stopRequested) {
    stopRequested = false;
    enableRequested = false;
    motor.disable();
    Serial.println("Driver disabled (X).");
  } else if (enableRequested) {
    enableRequested = false;
    if (!motor.enabled) {
      recenter();
      motor.enable();
      Serial.println("Driver enabled (E).");
    }
  }

  motor.loopFOC();

  const float angle = motor.shaftAngle() - origin;
  const float velocity = motor.shaftVelocity();
  const int previousDetent = detent;
  const uint32_t nowUs = micros();
  const float dt = std::min((nowUs - lastLoopUs) * 1e-6f, 0.01f);
  lastLoopUs = nowUs;
  float voltage = 0.0f;
  if (motor.enabled) {
    voltage = calculateVoltage(detent, coastSpeed, springCenter, angle, velocity, dt, params);
    if (detent != previousDetent && params.tone > 0) {
      startNote(wrap(detent, static_cast<int>(params.n)), nowUs);
    }
    voltage = addPulse(voltage, nowUs);
    voltage = addNote(voltage, nowUs);
  }
  motor.move(voltage);

  const uint32_t now = millis();
  loopCount++;
  if (now - loopWindowStart >= 5000) {
    loopHz = loopCount * 1000 / (now - loopWindowStart);
    loopCount = 0;
    loopWindowStart = now;
    Serial.printf("FOC loop %lu Hz\n", static_cast<unsigned long>(loopHz));
  }

  portENTER_CRITICAL(&shared);
  sharedTelemetry.ms = now;
  sharedTelemetry.angle = angle;
  sharedTelemetry.velocity = velocity;
  sharedTelemetry.voltage = voltage;
  sharedTelemetry.detent = detent;
  sharedTelemetry.enabled = motor.enabled;
  sharedTelemetry.springCenter = springCenter;
  sharedTelemetry.loopHz = loopHz;
  portEXIT_CRITICAL(&shared);

  if (detent != previousDetent) {
    Serial.printf("Detent=%d\n", detent);
  }
  const int n = static_cast<int>(params.n);
  const bool stops = params.lo <= params.hi;
  updateDisplay(n, wrap(detent, n), stops ? detent : wrap(detent, n));
}
