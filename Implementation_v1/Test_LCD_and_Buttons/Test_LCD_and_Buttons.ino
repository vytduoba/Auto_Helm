#include <Wire.h>
#include <LiquidCrystal_I2C.h>

// LCD 20x4
LiquidCrystal_I2C lcd(0x27, 20, 4);

// 74HC165 pins
#define PIN_PL  22
#define PIN_CP  23
#define PIN_Q7  24

// Read buttons from shift register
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

// Decode button name
const char* decodeButton(uint8_t b) {
  if (b == 0xFF) return "NONE";
  if (b & 0b00000001) return "R_R";
  if (b & 0b00000010) return "Y_R";
  if (b & 0b00000100) return "G_R";
  if (b & 0b00001000) return "B_R";
  if (b & 0b00010000) return "B_L";
  if (b & 0b00100000) return "G_L";
  if (b & 0b01000000) return "Y_L";
  if (b & 0b10000000) return "R_L";
  return "";
}

void setup() {
  pinMode(PIN_PL, OUTPUT);
  pinMode(PIN_CP, OUTPUT);
  pinMode(PIN_Q7, INPUT);

  lcd.init();
  lcd.backlight();
  lcd.clear();

  lcd.setCursor(0, 0);
  lcd.print("Button Test Ready");
}

void loop() {
  uint8_t b = readButtons();
  const char* label = decodeButton(b);

  lcd.setCursor(0, 2);
  lcd.print("Pressed: ");
  lcd.print(label);
  lcd.print("     ");  // clear trailing chars

  delay(50);
}
