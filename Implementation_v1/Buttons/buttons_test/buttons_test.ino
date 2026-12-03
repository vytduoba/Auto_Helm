// D:\Projects\Arduino\Auto_Helm\Buttons\buttons_test\
#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Waveshare4InchTftShield.h>

// ----------------------------
// COLOR DEFINITIONS
// ----------------------------
#define BLACK   0x0000
#define BLUE    0x001F
#define RED     0xF800
#define GREEN   0x07E0
#define CYAN    0x07FF
#define MAGENTA 0xF81F
#define YELLOW  0xFFE0
#define WHITE   0xFFFF
#define TAN     0xD6BA
#define LIGHT_TAN  0xE71C
#define NIGHT_BROWN 0x4208
#define NIGHT_AMBER 0x5286
// ----------------------------
// TFT OBJECTS
// ----------------------------
Waveshare4InchTftShield Waveshield;
Adafruit_GFX &tft = Waveshield;

// ----------------------------
// 74HC165 PINS (MEGA)
// ----------------------------
#define PIN_PL  22   // Latch
#define PIN_CP  23   // Clock
#define PIN_Q7  24   // Data

// ----------------------------
// READ SHIFT REGISTER
// ----------------------------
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

// Map button responses to colour and position of buttons
const char* decodeButton(uint8_t b) {
  // Active‑low: pressed = 0
  if (b == 0xFF) return "NONE";

  if (b & 0b00000001) return "R_L";  // bit 0
  if (b & 0b00000010) return "Y_L";  // bit 1
  if (b & 0b00000100) return "G_L";  // bit 2
  if (b & 0b00001000) return "B_L";  // bit 3
  if (b & 0b00010000) return "B_R";  // bit 4
  if (b & 0b00100000) return "G_R";  // bit 5
  if (b & 0b01000000) return "Y_R";  // bit 6
  if (b & 0b10000000) return "R_R";  // bit 7

  return "";
}
// ----------------------------
// SETUP
// ----------------------------
void setup() {
  Serial.begin(9600);
  Serial.println("Serial is working");

  // 74HC165 pins
  pinMode(PIN_PL, OUTPUT);
  pinMode(PIN_CP, OUTPUT);
  pinMode(PIN_Q7, INPUT);

  digitalWrite(PIN_PL, HIGH);
  digitalWrite(PIN_CP, LOW);

  // TFT INITIALIZATION (IMPORTANT!)
  SPI.begin();
  Waveshield.begin();   // <-- Correct init for Waveshare shield

  tft.setRotation(1);
  tft.fillScreen(NIGHT_AMBER);
  tft.setTextColor(GREEN);
  tft.setTextSize(2);

  tft.setCursor(10, 10);
  tft.println("74HC165 Button Test");

  Serial.println("TFT init complete");
  Serial.println("Printed text to TFT");
}

// ----------------------------
// MAIN LOOP
// ----------------------------
void loop() {
  uint8_t b = readButtons();

  // Print to Serial
  Serial.print("Raw: ");
  Serial.println(b, BIN);

  // Print to TFT
  tft.fillRect(0, 40, 480, 40, NIGHT_AMBER);
  tft.setCursor(10, 40);
  tft.print("Button binary signature: ");
  for (int i = 7; i >= 0; i--) {
    tft.print((b >> i) & 1);
  }

   const char* label = decodeButton(b);
   tft.setCursor(10, 60);
   tft.print("Button decoded: ");
   tft.print(label);

  delay(200);
}
