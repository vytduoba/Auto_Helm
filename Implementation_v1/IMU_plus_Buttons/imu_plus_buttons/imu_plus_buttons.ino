// ------------------------------------------------------------
//  COMBINED BUTTON + IMU + TFT DISPLAY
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
#define BLACK   0x0000
#define GREEN   0x07E0
#define NIGHT_AMBER 0x5286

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
// IMU OBJECT (your original name)
// ------------------------------------------------------------
Adafruit_BNO055 myIMU = Adafruit_BNO055();

// Target magnetometer vector intial values (re-set when B_L is pressed)
// MAG_TARGET must be global, not inside setup() or loop()
imu::Vector<3> MAG_TARGET(0.0, 0.0, 0.0);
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
  if (b & 0b00001000) return "B_L";   // <‑‑ target button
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
  myIMU.begin();
  delay(1000);
  myIMU.setExtCrystalUse(true);

}

// ------------------------------------------------------------
// MAIN LOOP
// ------------------------------------------------------------
uint8_t lastButtons = 0xFF;   // for edge detection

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
// Compute differences from target
float dX = mag.x() - MAG_TARGET.x();
float dY = mag.y() - MAG_TARGET.y();
float dZ = mag.z() - MAG_TARGET.z();

  // ---------------- TRIGGER ON B_L PRESS ----------------
  bool BL_now = (b & 0b00001000);        // bit 3
  bool BL_prev = (lastButtons & 0b00001000);

if (BL_now && !BL_prev) {
    // Capture new target
    MAG_TARGET = mag;

    tft.fillRect(0, 100, 480, 120, NIGHT_AMBER);

    tft.setCursor(10, 100);
    tft.print("TARGET SET");

    tft.setCursor(10, 120);
    tft.print("MAG X: "); tft.println(mag.x());
    tft.setCursor(10, 140);
    tft.print("MAG Y: "); tft.println(mag.y());
    tft.setCursor(10, 160);
    tft.print("MAG Z: "); tft.println(mag.z());

    Serial.print("TARGET MAG: ");
    Serial.print(mag.x()); Serial.print(", ");
    Serial.print(mag.y()); Serial.print(", ");
    Serial.println(mag.z());
}

// Display differences continuously
tft.fillRect(0, 200, 480, 80, NIGHT_AMBER);

tft.setCursor(10, 200);
tft.print("dX: "); tft.println(dX);

tft.setCursor(10, 220);
tft.print("dY: "); tft.println(dY);

tft.setCursor(10, 240);
tft.print("dZ: "); tft.println(dZ);


  lastButtons = b;
  delay(50);
}
