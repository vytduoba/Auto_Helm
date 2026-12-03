//1. Heading readout (0–360°)
//Computed from the magnetometer vector.
//
//2. Tilt‑compensated heading
//Uses accelerometer + magnetometer to remove roll/pitch effects.
//
//3. Magnetic calibration capture routine
//Press G_L (bit 2) to start calibration
//
//Rotate the sensor slowly in a figure‑8
//
//Press G_L again to finish
//
//Hard‑iron offset and soft‑iron scale are computed
//
//Stored in global variables
//
//Applied automatically to all magnetometer readings
// ------------------------------------------------------------
//  BUTTONS + IMU + TFT + HEADING + CALIBRATION + TARGET HEADING
// ------------------------------------------------------------
// ------------------------------------------------------------
//  BUTTONS + IMU + TFT + HEADING + CALIBRATION + TARGET HEADING
// ------------------------------------------------------------
#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Waveshare4InchTftShield.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <utility/imumaths.h>

// ------------------------------------------------------------
// COLORS
// ------------------------------------------------------------
#define BLACK        0x0000
#define GREEN        0x07E0
#define NIGHT_AMBER  0x5286

// ------------------------------------------------------------
// TFT OBJECT
// ------------------------------------------------------------
Waveshare4InchTftShield Waveshield;
Adafruit_GFX &tft = Waveshield;

// ------------------------------------------------------------
// 74HC165 PINS
// ------------------------------------------------------------
#define PIN_PL  22
#define PIN_CP  23
#define PIN_Q7  24

// ------------------------------------------------------------
// IMU OBJECT
// ------------------------------------------------------------
Adafruit_BNO055 myIMU = Adafruit_BNO055();

// ------------------------------------------------------------
// TARGET MAGNETOMETER VECTOR & HEADING
// ------------------------------------------------------------
imu::Vector<3> MAG_TARGET(0.0, 0.0, 0.0);
bool targetSet = false;

float TARGET_HEADING = 0.0;      // tilt‑compensated target heading
bool targetHeadingSet = false;

// ------------------------------------------------------------
// CALIBRATION STORAGE
// ------------------------------------------------------------
// Hard‑iron offsets (bias)
float magOffsetX = 0, magOffsetY = 0, magOffsetZ = 0;
// Soft‑iron scale factors
float magScaleX = 1, magScaleY = 1, magScaleZ = 1;
// Calibration state
bool calibrating = false;
float minX, minY, minZ, maxX, maxY, maxZ;

// ------------------------------------------------------------
// STATE
// ------------------------------------------------------------
uint8_t lastButtons = 0xFF;
unsigned long lastPressTime = 0;

// ------------------------------------------------------------
// HELPER: PRINT FLOAT WITH FIXED WIDTH
// ------------------------------------------------------------
void tftPrintFloat(float val, int width, int decimals) {
  char buf[32];
  dtostrf(val, width, decimals, buf);
  tft.print(buf);
}

// ------------------------------------------------------------
// READ SHIFT REGISTER
// ------------------------------------------------------------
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

// ------------------------------------------------------------
// DECODE BUTTON NAME
// ------------------------------------------------------------
const char* decodeButton(uint8_t b) {
  if (b == 0xFF) return "NONE";
  if (b & 0b00000001) return "R_L";
  if (b & 0b00000010) return "Y_L";
  if (b & 0b00000100) return "G_L";   // calibration button
  if (b & 0b00001000) return "B_L";   // target capture button
  if (b & 0b00010000) return "B_R";
  if (b & 0b00100000) return "G_R";
  if (b & 0b01000000) return "Y_R";
  if (b & 0b10000000) return "R_R";
  return "";
}

// ------------------------------------------------------------
// APPLY CALIBRATION TO RAW MAGNETOMETER VECTOR
// ------------------------------------------------------------
imu::Vector<3> applyCalibration(imu::Vector<3> v) {
  v.x() = (v.x() - magOffsetX) * magScaleX;
  v.y() = (v.y() - magOffsetY) * magScaleY;
  v.z() = (v.z() - magOffsetZ) * magScaleZ;
  return v;
}

// ------------------------------------------------------------
// COMPUTE TILT‑COMPENSATED HEADING (DEGREES 0–360)
// ------------------------------------------------------------
float computeTiltCompHeading(imu::Vector<3> mag, imu::Vector<3> acc) {
  // Normalize accelerometer (gravity vector)
  float ax = acc.x(), ay = acc.y(), az = acc.z();
  float norm = sqrt(ax*ax + ay*ay + az*az);
  if (norm == 0) return 0; // avoid div by zero
  ax /= norm; ay /= norm; az /= norm;

  // Roll and pitch from accelerometer
  float pitch = asin(-ax);
  float roll  = asin(ay / cos(pitch));

  float mx = mag.x();
  float my = mag.y();
  float mz = mag.z();

  // Tilt compensation
  float xh = mx * cos(pitch) + mz * sin(pitch);
  float yh = mx * sin(roll) * sin(pitch) + my * cos(roll) - mz * sin(roll) * cos(pitch);

  float heading = atan2(-yh, xh) * 180.0 / PI;
  if (heading < 0) heading += 360;
  return heading;
}

// ------------------------------------------------------------
// SETUP
// ------------------------------------------------------------
void setup() {
  Serial.begin(115200);

  pinMode(PIN_PL, OUTPUT);
  pinMode(PIN_CP, OUTPUT);
  pinMode(PIN_Q7, INPUT);
  digitalWrite(PIN_PL, HIGH);
  digitalWrite(PIN_CP, LOW);

  SPI.begin();
  Waveshield.begin();
  tft.setRotation(1);
  tft.fillScreen(NIGHT_AMBER);
  tft.setTextColor(GREEN);
  tft.setTextSize(2);

  tft.setCursor(10, 10);
  tft.println("IMU + Heading + Cal");

  if (!myIMU.begin()) {
    tft.setCursor(10, 40);
    tft.println("IMU NOT FOUND!");
    while (1) { }
  }

  delay(1000);
  myIMU.setExtCrystalUse(true);
}

// ------------------------------------------------------------
// MAIN LOOP
// ------------------------------------------------------------
void loop() {

  // ---------------- BUTTONS ----------------
  uint8_t b = readButtons();
  const char* label = decodeButton(b);

  tft.fillRect(0, 40, 480, 40, NIGHT_AMBER);
  tft.setCursor(10, 40);
  tft.print("Buttons: ");
  for (int i = 7; i >= 0; i--) tft.print((b >> i) & 1);

  tft.setCursor(10, 60);
  tft.print("Decoded: ");
  tft.print(label);

  // ---------------- READ IMU ----------------
  imu::Vector<3> rawMag = myIMU.getVector(Adafruit_BNO055::VECTOR_MAGNETOMETER);
  imu::Vector<3> acc    = myIMU.getVector(Adafruit_BNO055::VECTOR_ACCELEROMETER);

  // Apply calibration to magnetometer
  imu::Vector<3> mag = applyCalibration(rawMag);

  // ---------------- CALIBRATION (G_L) ----------------
  bool GL_now  = (b & 0b00000100);
  bool GL_prev = (lastButtons & 0b00000100);

  if (GL_now && !GL_prev) {
    calibrating = !calibrating;

    if (calibrating) {
      // Start calibration: reset min/max
      minX = minY = minZ =  9999;
      maxX = maxY = maxZ = -9999;

      tft.fillRect(0, 100, 480, 40, NIGHT_AMBER);
      tft.setCursor(10, 100);
      tft.println("CALIBRATING... Move sensor");
    } else {
      // Finish calibration: compute offsets and scales
      magOffsetX = (maxX + minX) / 2.0;
      magOffsetY = (maxY + minY) / 2.0;
      magOffsetZ = (maxZ + minZ) / 2.0;

      float avgDeltaX = (maxX - minX) / 2.0;
      float avgDeltaY = (maxY - minY) / 2.0;
      float avgDeltaZ = (maxZ - minZ) / 2.0;
      float avgDelta  = (avgDeltaX + avgDeltaY + avgDeltaZ) / 3.0;

      magScaleX = avgDelta / avgDeltaX;
      magScaleY = avgDelta / avgDeltaY;
      magScaleZ = avgDelta / avgDeltaZ;

      tft.fillRect(0, 100, 480, 40, NIGHT_AMBER);
      tft.setCursor(10, 100);
      tft.println("CALIBRATION DONE");
    }
  }

  if (calibrating) {
    // Track min/max raw magnetometer values
    minX = min(minX, rawMag.x());
    minY = min(minY, rawMag.y());
    minZ = min(minZ, rawMag.z());
    maxX = max(maxX, rawMag.x());
    maxY = max(maxY, rawMag.y());
    maxZ = max(maxZ, rawMag.z());
  }

  // ---------------- TARGET CAPTURE (B_L) ----------------
  bool BL_now  = (b & 0b00001000);
  bool BL_prev = (lastButtons & 0b00001000);

  if (BL_now && !BL_prev) {
    // Capture calibrated magnetometer vector
    MAG_TARGET = mag;
    targetSet = true;

    // Compute and store tilt‑compensated target heading
    TARGET_HEADING = computeTiltCompHeading(mag, acc);
    targetHeadingSet = true;

    // Display target vector and heading
    tft.fillRect(0, 140, 480, 100, NIGHT_AMBER);
    tft.setCursor(10, 140);
    tft.println("TARGET SET");

    tft.setCursor(10, 160);
    tft.print("TX: "); tftPrintFloat(MAG_TARGET.x(), 7, 2);

    tft.setCursor(10, 180);
    tft.print("TY: "); tftPrintFloat(MAG_TARGET.y(), 7, 2);

    tft.setCursor(10, 200);
    tft.print("TZ: "); tftPrintFloat(MAG_TARGET.z(), 7, 2);

    tft.setCursor(250, 160);
    tft.print("TGT HDG: ");
    tftPrintFloat(TARGET_HEADING, 7, 2);

    Serial.print("TARGET HEADING: ");
    Serial.println(TARGET_HEADING);
  }

  // ---------------- HEADING COMPUTATION ----------------
  // Simple heading from calibrated mag (not tilt‑compensated)
  float heading = atan2(-mag.y(), mag.x()) * 180.0 / PI;
  if (heading < 0) heading += 360;

  // Tilt‑compensated heading
  float tiltHeading = computeTiltCompHeading(mag, acc);

  // ---------------- DISPLAY HEADINGS ----------------
  tft.fillRect(0, 250, 480, 60, NIGHT_AMBER);

  tft.setCursor(10, 250);
  tft.print("Heading: ");
  tftPrintFloat(heading, 7, 2);

  tft.setCursor(10, 270);
  tft.print("Tilt-Hdg: ");
  tftPrintFloat(tiltHeading, 7, 2);

  // ---------------- HEADING ERROR ----------------
  float headingError = 0.0;
  tft.setCursor(250, 250);
  tft.print("ERR: ");
  if (targetHeadingSet) {
    headingError = tiltHeading - TARGET_HEADING;
    // Wrap to ±180
    if (headingError > 180)  headingError -= 360;
    if (headingError < -180) headingError += 360;
    tftPrintFloat(headingError, 7, 2);
  } else {
    tft.print("---");
  }

  // ---------------- DELTA MAGNITUDE (OPTIONAL) ----------------
  if (targetSet) {
    float dX = mag.x() - MAG_TARGET.x();
    float dY = mag.y() - MAG_TARGET.y();
    float dZ = mag.z() - MAG_TARGET.z();
    float magDist = sqrt(dX*dX + dY*dY + dZ*dZ);

    tft.setCursor(250, 270);
    tft.print("|d|: ");
    tftPrintFloat(magDist, 7, 2);
  }

  lastButtons = b;
  delay(40);
}
