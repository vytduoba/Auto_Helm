#include <Wire.h>
#include <LiquidCrystal_I2C.h>

LiquidCrystal_I2C lcd(0x27, 20, 4);

// ============================================================================
// ACTUATOR FEEDBACK CALIBRATION (RAW ADC LIMITS)
// ============================================================================
const int raw_retract = 983;   // Fully retracted raw ADC
const int raw_extend  = 725;   // Fully extended raw ADC
const int ADC_smoothing_count = 5;

// ============================================================================
// BUTTONS (74HC165)
// ============================================================================
#define PIN_PL  22
#define PIN_CP  23
#define PIN_Q7  24

// ============================================================================
// ACTUATOR + MOTOR DRIVER (IBT-2)
// ============================================================================
const int FEEDBACK_PIN = A10;
//const int RPWM         = 44;
//const int RPWM         = 46;
const int RPWM         = 8;
const int LPWM         = 45;
const int MOTOR_SPEED  = 180;

// ============================================================================
// MOTOR CONTROL
// ============================================================================
void motorStop() {
  analogWrite(RPWM, 0);
  analogWrite(LPWM, 0);
}

int getSmoothedADC(int numReadings) {
  long sum = 0;
  for (int i = 0; i < numReadings; i++) {
    sum += analogRead(FEEDBACK_PIN);
    delayMicroseconds(50);
  }
  return (int)(sum / numReadings);
}

void extendMotor(int speed = MOTOR_SPEED) {
//  int adc = getSmoothedADC(ADC_smoothing_count);
//  if (adc <= raw_extend) {
 //   motorStop();
 //   return;
 // }
  analogWrite(LPWM, 0);
  analogWrite(RPWM, speed);
}

void retractMotor(int speed = MOTOR_SPEED) {
  int adc = getSmoothedADC(ADC_smoothing_count);
  if (adc >= raw_retract) {
    motorStop();
    return;
  }
  analogWrite(RPWM, 0);
  analogWrite(LPWM, speed);
}

// ============================================================================
// 74HC165 BUTTONS
// ============================================================================
uint8_t readButtons() {
  digitalWrite(PIN_PL, LOW);
  delayMicroseconds(5);
  digitalWrite(PIN_PL, HIGH);
  delayMicroseconds(5);

  uint8_t value = 0;
  for (int i = 0; i < 8; i++) {
    value <<= 1;
    value |= (digitalRead(PIN_Q7) & 0x01);
    digitalWrite(PIN_CP, HIGH);
    delayMicroseconds(2);
    digitalWrite(PIN_CP, LOW);
    delayMicroseconds(2);
  }
  return value;
}

// Adjust bit masks/polarity here if your hardware wiring differs
const char* decodeButton(uint8_t b) {
  if (b == 0xFF) return "NONE";
  if (b & 0b00000001) return "R_L";
  if (b & 0b00000010) return "Y_L";
  if (b & 0b00000100) return "G_L";
  if (b & 0b00001000) return "B_L";
  if (b & 0b00010000) return "B_R";
  if (b & 0b00100000) return "G_R";
  if (b & 0b01000000) return "Y_R";
  if (b & 0b10000000) return "R_R";
  return "OTHER";
}

// ============================================================================
// LCD DISPLAY
// ============================================================================
void updateLCD(const char* btnLabel, uint8_t rawByte, int adcVal, const char* actionLabel) {
  lcd.setCursor(0, 0);
  lcd.print("ACTUATOR TEST MODE  ");

  lcd.setCursor(0, 1);
  lcd.print("BTN: ");
  lcd.print(btnLabel);
  lcd.print(" (0x");
  if (rawByte < 0x10) lcd.print("0");
  lcd.print(rawByte, HEX);
  lcd.print(")     ");

  lcd.setCursor(0, 2);
  lcd.print("ADC: ");
  lcd.print(adcVal);
  lcd.print("    ");

  lcd.setCursor(0, 3);
  lcd.print("ACT: ");
  lcd.print(actionLabel);
  lcd.print("          ");
}

// ============================================================================
// SETUP & LOOP
// ============================================================================
void setup() {
  Serial.begin(115200);

  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Init Actuator Test..");

  pinMode(PIN_PL, OUTPUT);
  pinMode(PIN_CP, OUTPUT);
  pinMode(PIN_Q7, INPUT);
  digitalWrite(PIN_PL, HIGH);
  digitalWrite(PIN_CP, LOW);

  pinMode(RPWM, OUTPUT);
  pinMode(LPWM, OUTPUT);
  pinMode(FEEDBACK_PIN, INPUT);
  motorStop();

  delay(800);
  lcd.clear();
}

void loop() {
  uint8_t rawButtons = readButtons();
  const char* btnLabel = decodeButton(rawButtons);
  int adcVal = getSmoothedADC(ADC_smoothing_count);
  const char* actionLabel = "STOP";

  if (strcmp(btnLabel, "Y_L") == 0) {
    if (adcVal < raw_retract) {
      retractMotor(MOTOR_SPEED);
      actionLabel = "RETRACTING";
    } else {
      motorStop();
      actionLabel = "MAX RETRACT";
    }
  } else if (strcmp(btnLabel, "Y_R") == 0) {
    if (adcVal > raw_extend) {
      extendMotor(MOTOR_SPEED);
      actionLabel = "EXTENDING";
    } else {
      motorStop();
      actionLabel = "MAX EXTEND";
    }
  } else {
    motorStop();
    actionLabel = "STOP";
  }

  updateLCD(btnLabel, rawButtons, adcVal, actionLabel);

  Serial.print("Btn=");
  Serial.print(btnLabel);
  Serial.print(" Raw=0x");
  Serial.print(rawButtons, HEX);
  Serial.print(" ADC=");
  Serial.print(adcVal);
  Serial.print(" Action=");
  Serial.println(actionLabel);

  delay(60);
}
