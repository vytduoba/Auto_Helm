// D:\Projects\Arduino\Auto_Helm\Implementation_v1\IMU_plus_ButtonsV2\IMU_plus_ButtonsV2.ino
// ------------------------------------------------------------
//  COMBINED BUTTON + IMU + TFT DISPLAY (FINAL VERSION)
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
// TARGET MAGNETOMETER VECTOR
// ------------------------------------------------------------
imu::Vector<3> MAG_TARGET(0.0, 0.0, 0.0);
bool targetSet = false;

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
  if (b & 0b00000100) return "G_L";
  if (b & 0b00001000) return "B_L";   // target button
  if (b & 0b00010000) return "B_R";
  if (b & 0b00100000) return "G_R";
  if (b & 0b01000000) return "Y_R";
  if (b & 0b10000000) return "R_R";
  return "";
}

// ------------------------------------------------------------
// SETUP
// ------------------------------------------------------------
void setup() {
  Serial.begin(115200);

  // Shift register pins
  pinMode(PIN_PL, OUTPUT);
  pinMode(PIN_CP, OUTPUT);
  pinMode(PIN_Q7, INPUT);
  digitalWrite(PIN_PL, HIGH);
  digitalWrite(PIN_CP, LOW);

  // TFT
  SPI.begin();
  Waveshield.begin();
  tft.setRotation(1);
  tft.fillScreen(NIGHT_AMBER);
  tft.setTextColor(GREEN);
  tft.setTextSize(2);

  tft.setCursor(10, 10);
  tft.println("Buttons + IMU Test");

  // IMU
  if (!myIMU.begin()) {
    tft.setCursor(10, 40);
    tft.println("IMU NOT FOUND!");
    while (1) {
      // Hard fail – no IMU
    }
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

  // Display raw button bits
  tft.fillRect(0, 40, 480, 40, NIGHT_AMBER);
  tft.setCursor(10, 40);
  tft.print("Buttons: ");
  for (int i = 7; i >= 0; i--) {
    tft.print((b >> i) & 1);
  }

  const char* label = decodeButton(b);
  tft.setCursor(10, 60);
  tft.print("Decoded: ");
  tft.print(label);

  // ---------------- IMU ----------------
  imu::Vector<3> mag = myIMU.getVector(Adafruit_BNO055::VECTOR_MAGNETOMETER);

  float dX = mag.x() - MAG_TARGET.x();
  float dY = mag.y() - MAG_TARGET.y();
  float dZ = mag.z() - MAG_TARGET.z();
  float magDist = sqrt(dX * dX + dY * dY + dZ * dZ);

  // ---------------- TRIGGER ON B_L PRESS ----------------
  bool BL_now = (b & 0b00001000);
  bool BL_prev = (lastButtons & 0b00001000);

  if (BL_now && !BL_prev && millis() - lastPressTime > 200) {
    lastPressTime = millis();

    MAG_TARGET = mag;
    targetSet = true;

    tft.fillRect(0, 100, 480, 100, NIGHT_AMBER);
    tft.setCursor(10, 100);
    tft.println("TARGET SET");

    tft.setCursor(10, 120);
    tft.print("TX: ");
    tftPrintFloat(MAG_TARGET.x(), 7, 2);

    tft.setCursor(10, 140);
    tft.print("TY: ");
    tftPrintFloat(MAG_TARGET.y(), 7, 2);

    tft.setCursor(10, 160);
    tft.print("TZ: ");
    tftPrintFloat(MAG_TARGET.z(), 7, 2);

    Serial.print("TARGET MAG: ");
    Serial.print(MAG_TARGET.x()); Serial.print(", ");
    Serial.print(MAG_TARGET.y()); Serial.print(", ");
    Serial.println(MAG_TARGET.z());
  }

  // ---------------- LIVE DELTAS ----------------
  tft.fillRect(0, 210, 480, 100, NIGHT_AMBER);

  tft.setCursor(10, 210);
  if (!targetSet) {
    tft.println("TARGET NOT SET");
  } else {
    tft.print("dX: ");
    tftPrintFloat(dX, 7, 2);

    tft.setCursor(10, 230);
    tft.print("dY: ");
    tftPrintFloat(dY, 7, 2);

    tft.setCursor(10, 250);
    tft.print("dZ: ");
    tftPrintFloat(dZ, 7, 2);

    tft.setCursor(10, 270);
    tft.print("|d|: ");
    tftPrintFloat(magDist, 7, 2);
  }

  lastButtons = b;
  delay(40);
}
