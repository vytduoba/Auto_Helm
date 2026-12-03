// ============================================================================
// AUTOHELM SYSTEM — IMU + BUTTONS + ACTUATOR + TFT
// New functionality:
//   • On startup, actuator moves to mid‑position
//   • R_L retracts while held
//   • R_R extends while held
//   • TFT shows actuator position (0–100%)
// Existing functionality preserved:
//   • Heading capture on B_L
//   • Heading error monitoring
//   • Button decoding
//   • IMU reading
// ============================================================================

#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Waveshare4InchTftShield.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <utility/imumaths.h>

// ============================================================================
// COLORS
// ============================================================================
#define BLACK        0x0000
#define GREEN        0x07E0
#define NIGHT_AMBER  0x5286

// ============================================================================
// TFT OBJECT
// ============================================================================
Waveshare4InchTftShield Waveshield;
Adafruit_GFX &tft = Waveshield;

// ============================================================================
// 74HC165 BUTTON SHIFT REGISTER PINS
// ============================================================================
#define PIN_PL  22
#define PIN_CP  23
#define PIN_Q7  24

// ============================================================================
// IMU OBJECT
// ============================================================================
Adafruit_BNO055 myIMU = Adafruit_BNO055();

// ============================================================================
// ACTUATOR FEEDBACK CALIBRATION (YOUR MEASURED VALUES)
// ============================================================================
float retract_resistance = 9650.0;   // fully retracted
float extend_resistance  = 7130.0;      // fully extended

// ============================================================================
// ACTUATOR PINS (IBT‑2 MOTOR DRIVER)
// ============================================================================
const int FEEDBACK_PIN = A10;   // actuator potentiometer
const int RPWM = 44;            // extend
const int LPWM = 45;            // retract

// ============================================================================
// TARGET HEADING STORAGE
// ============================================================================
float TARGET_HEADING = 0.0;
bool targetHeadingSet = false;

// ============================================================================
// BUTTON STATE
// ============================================================================
uint8_t lastButtons = 0xFF;
unsigned long lastPressTime = 0;

// ============================================================================
// HELPER: PRINT FLOAT WITH FIXED WIDTH
// ============================================================================
void tftPrintFloat(float val, int width, int decimals) {
  char buf[32];
  dtostrf(val, width, decimals, buf);
  tft.print(buf);
}

// ============================================================================
// READ BUTTONS FROM 74HC165
// ============================================================================
uint8_t readButtons() {
  digitalWrite(PIN_PL, LOW);
  delayMicroseconds(5);
  digitalWrite(PIN_PL, HIGH);

  uint8_t value = 0;
  for (int i = 0; i < 8; i++) {
    value <<= 1;
    value |= digitalRead(PIN_Q7);
    digitalWrite(PIN_CP, HIGH);
    digitalWrite(PIN_CP, LOW);
  }
  return value;
}

// ============================================================================
// DECODE BUTTON NAME
// ============================================================================
const char* decodeButton(uint8_t b) {
  if (b == 0xFF) return "NONE";
  if (b & 0b00000001) return "R_L";   // retract
  if (b & 0b00000010) return "Y_L";
  if (b & 0b00000100) return "G_L";
  if (b & 0b00001000) return "B_L";   // capture heading
  if (b & 0b00010000) return "B_R";
  if (b & 0b00100000) return "G_R";
  if (b & 0b01000000) return "Y_R";
  if (b & 0b10000000) return "R_R";   // extend
  return "";
}

// ============================================================================
// READ ACTUATOR POSITION (0.0 → 1.0)
// ============================================================================
float readPosition() {
  int raw = analogRead(FEEDBACK_PIN);   // 0–1023
  float voltage = (raw / 1023.0) * 5.0;

  // Convert voltage to resistance of lower leg
  float R_bottom = (voltage / 5.0) * (retract_resistance);  

  // Normalize to 0–1
  float pos = (R_bottom - retract_resistance) /
              (extend_resistance - retract_resistance);

  // Clamp
  if (pos < 0) pos = 0;
  if (pos > 1) pos = 1;

  return pos;
}


// ============================================================================
// MOTOR CONTROL HELPERS
// ============================================================================
void stopMotor() {
  analogWrite(RPWM, 0);
  analogWrite(LPWM, 0);
}

void extendMotor(int speed = 200) {
  analogWrite(RPWM, speed);
  analogWrite(LPWM, 0);
}

void retractMotor(int speed = 200) {
  analogWrite(RPWM, 0);
  analogWrite(LPWM, speed);
}

// ============================================================================
// SETUP
// ============================================================================
void setup() {
  Serial.begin(115200);

  pinMode(PIN_PL, OUTPUT);
  pinMode(PIN_CP, OUTPUT);
  pinMode(PIN_Q7, INPUT);

  pinMode(RPWM, OUTPUT);
  pinMode(LPWM, OUTPUT);
  stopMotor();

  SPI.begin();
  Waveshield.begin();
  tft.setRotation(1);
  tft.fillScreen(NIGHT_AMBER);
  tft.setTextColor(GREEN);
  tft.setTextSize(2);

  tft.setCursor(10, 10);
  tft.println("AutoHelm + Actuator");

  // IMU init
  if (!myIMU.begin()) {
    tft.setCursor(10, 40);
    tft.println("IMU NOT FOUND!");
    while (1);
  }
  delay(1000);
  myIMU.setExtCrystalUse(true);

  // ========================================================================
  // MOVE ACTUATOR TO MID POSITION ON STARTUP
  // ========================================================================
  float pos = readPosition();
  tft.setCursor(10, 80);
  tft.println("Centering actuator...");

  while (pos < 0.48 || pos > 0.52) {
    if (pos < 0.50) extendMotor(180);
    else retractMotor(180);
    pos = readPosition();
  }
  stopMotor();

  tft.setCursor(10, 100);
  tft.println("Actuator centered.");
}

// ============================================================================
// MAIN LOOP
// ============================================================================
void loop() {

  // ---------------- BUTTONS ----------------
  uint8_t b = readButtons();
  const char* label = decodeButton(b);

  // ---------------- ACTUATOR POSITION ----------------
  float pos = readPosition();
  float posPercent = pos * 100.0;

  // ---------------- MANUAL JOG CONTROL ----------------
  bool retractHeld = (b & 0b00000001);  // R_L
  bool extendHeld  = (b & 0b10000000);  // R_R

  if (retractHeld && pos > 0.01) {
    retractMotor(180);
  }
  else if (extendHeld && pos < 0.99) {
    extendMotor(180);
  }
  else {
    stopMotor();
  }

  // ---------------- DISPLAY ACTUATOR POSITION ----------------
  tft.fillRect(0, 140, 480, 40, NIGHT_AMBER);
  tft.setCursor(10, 140);
  tft.print("Actuator: ");
  tftPrintFloat(posPercent, 6, 1);
  tft.print("%");

  // ---------------- CAPTURE HEADING ON B_L ----------------
  bool BL_now  = (b & 0b00001000);
  bool BL_prev = (lastButtons & 0b00001000);

  if (BL_now && !BL_prev) {
    imu::Vector<3> mag = myIMU.getVector(Adafruit_BNO055::VECTOR_MAGNETOMETER);
    float heading = atan2(-mag.y(), mag.x()) * 180.0 / PI;
    if (heading < 0) heading += 360;

    TARGET_HEADING = heading;
    targetHeadingSet = true;

    tft.fillRect(0, 200, 480, 40, NIGHT_AMBER);
    tft.setCursor(10, 200);
    tft.print("Target Hdg: ");
    tftPrintFloat(TARGET_HEADING, 6, 2);
  }

  // ---------------- LIVE HEADING + ERROR ----------------
  imu::Vector<3> mag = myIMU.getVector(Adafruit_BNO055::VECTOR_MAGNETOMETER);
  float heading = atan2(-mag.y(), mag.x()) * 180.0 / PI;
  if (heading < 0) heading += 360;

  float error = 0;
  if (targetHeadingSet) {
    error = heading - TARGET_HEADING;
    if (error > 180) error -= 360;
    if (error < -180) error += 360;
  }

  tft.fillRect(0, 250, 480, 60, NIGHT_AMBER);
  tft.setCursor(10, 250);
  tft.print("Heading: ");
  tftPrintFloat(heading, 6, 2);

  tft.setCursor(10, 270);
  tft.print("Error:   ");
  tftPrintFloat(error, 6, 2);

  lastButtons = b;
  delay(40);
}

