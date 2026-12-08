#include <algorithm>
#include <cmath>
#include <Adafruit_GC9A01A.h>
#include <SimpleFOC.h>
#include <SPI.h>
#include <Wire.h>

constexpr int ENABLE_PIN = 23;
constexpr float MOTOR_VOLTAGE_LIMIT = 1.4f;
constexpr int DETENT_COUNT = 8;
constexpr int LCD_SCK = 13;
constexpr int LCD_MOSI = 19;
constexpr int LCD_CS = 4;
constexpr int LCD_DC = 16;
constexpr int LCD_RST = 17;

BLDCMotor motor(7);
BLDCDriver6PWM driver(25, 26, 27, 14, 32, 33, ENABLE_PIN);
MagneticSensorI2C encoder(MT6701_I2C);
Adafruit_GC9A01A lcd(&SPI, LCD_DC, LCD_CS, LCD_RST);
GFXcanvas16 detentDigit(24, 32);

// One tick per detent, starting at the top and going clockwise.
constexpr int16_t tickPositions[][2] = {
  {120, 20}, {191, 49}, {220, 120}, {191, 191},
  {120, 220}, {49, 191}, {20, 120}, {49, 49},
};
constexpr uint16_t TICK_COLOR = 0x4208;
constexpr uint16_t ACTIVE_COLOR = 0x07FF;

float origin = 0;
int detent = 0;
bool ready = false;
bool lcdReady = false;

void drawDetent(int previous, int current) {
  lcd.fillCircle(tickPositions[previous][0], tickPositions[previous][1], 4, TICK_COLOR);
  lcd.fillCircle(tickPositions[current][0], tickPositions[current][1], 4, ACTIVE_COLOR);

  // Send only the digit's rectangle over SPI during motor control.
  detentDigit.fillScreen(0);
  detentDigit.setCursor(0, 0);
  detentDigit.print(current);
  lcd.drawRGBBitmap(108, 104, detentDigit.getBuffer(), detentDigit.width(), detentDigit.height());
}

void initDisplay() {
  if (!detentDigit.getBuffer() || !SPI.begin(LCD_SCK, -1, LCD_MOSI, LCD_CS)) {
    Serial.println("LCD init failed.");
    return;
  }
  lcd.begin(20000000);
  lcd.fillScreen(0);
  for (const auto& tick : tickPositions) {
    lcd.fillCircle(tick[0], tick[1], 4, TICK_COLOR);
  }
  detentDigit.setTextSize(4);
  detentDigit.setTextColor(ACTIVE_COLOR);
  drawDetent(0, 0);
  lcdReady = true;
}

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

  // Check that the encoder responds before enabling the motor.
  if (!Wire.begin(21, 22, 100000)) {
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
  motor.updateVoltageLimit(MOTOR_VOLTAGE_LIMIT);
  motor.voltage_sensor_align = 1.0f;
  motor.torque_controller = TorqueControlType::voltage;
  motor.controller = MotionControlType::torque;
  motor.LPF_velocity.Tf = 0.02f;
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

float calculateVoltage(int& detent, float angle, float velocity) {
  constexpr float SPACING = _2PI / DETENT_COUNT;
  constexpr float DETENT_THRESHOLD = 0.55f * SPACING;
  constexpr float DEAD_ZONE = _PI / 180; // 1 degree on either side

  constexpr float STIFFNESS = 7.5f; // V/rad
  constexpr float DAMPING = 0.015f; // V/(rad/s)

  if (!std::isfinite(angle) || !std::isfinite(velocity)) {
    return 0.0f;
  }

  float offset = angle - (detent * SPACING);

  // change detents, if the knob turns far enough (>55% away from current detent)
  const float distance = std::abs(offset);
  if (distance > DETENT_THRESHOLD) {
    const int steps = static_cast<int>(std::ceil((distance - DETENT_THRESHOLD) / SPACING));
    detent += offset > 0 ? steps : -steps;
    offset = angle - (detent * SPACING);
  }

  // exclude deadband...
  const float displacement = offset - std::clamp(offset, -DEAD_ZONE, DEAD_ZONE);

  // pull towards the detent
  // the further you are from the detent, the stronger the pull
  // damping pushes back harder the faster the knob turns
  const float voltage = (-STIFFNESS * displacement) - (DAMPING * velocity);

  return std::clamp(voltage, -MOTOR_VOLTAGE_LIMIT, MOTOR_VOLTAGE_LIMIT);
}

void loop() {
  if (!ready) {
    return;
  }

  motor.loopFOC();

  const float angle = motor.shaftAngle() - origin;
  const int previousDetent = detent;
  const float voltage = calculateVoltage(detent, angle, motor.shaftVelocity());
  motor.move(voltage);

  if (detent != previousDetent) {
    Serial.printf("Detent=%d\n", detent);
    const int previousTick = (previousDetent % DETENT_COUNT + DETENT_COUNT) % DETENT_COUNT;
    const int currentTick = (detent % DETENT_COUNT + DETENT_COUNT) % DETENT_COUNT;
    if (lcdReady && currentTick != previousTick) {
      drawDetent(previousTick, currentTick);
    }
  }
}
