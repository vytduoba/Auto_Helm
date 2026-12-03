#include <Wire.h>
#include <LiquidCrystal_I2C.h>

LiquidCrystal_I2C lcd(0x27, 20, 4);

// ============================================================================
// IMU (WT901C‑485 Modbus)
// ============================================================================
const byte SLAVE_ADDR = 0x50;
const byte FUNC_READ  = 0x03;

const uint16_t START_REG = 0x0034;
const uint16_t REG_COUNT = 0x000C;

#define RETX_CTRL 30

byte modbusFrame[29];
bool frameReady = false;

// Decoded IMU values
float roll = 0, pitch = 0, yaw = 0;
float gyroZ = 0;

// ============================================================================
// BUTTONS (74HC165)
// ============================================================================
#define PIN_PL  22
#define PIN_CP  23
#define PIN_Q7  24

// ============================================================================
// ACTUATOR + MOTOR DRIVER (IBT‑2)
// ============================================================================
const int FEEDBACK_PIN = A10;
const int RPWM = 44;
const int LPWM = 45;

// ============================================================================
// ACTUATOR FEEDBACK CALIBRATION (YOUR MEASURED VALUES)
// ============================================================================
//float retract_resistance = 9650.0;      // fully retracted
//float extend_resistance  = 7130.0;      // fully extended
float extend_resistance  = 9600.0;      // fully extended
float retract_resistance = 600.0;       // fully retracted
//float retract_resistance = 7000.0;       // fully retracted

// ============================================================================
// READ ACTUATOR POSITION (0.0 → 1.0) USING RESISTANCES
// ============================================================================
/*
float readPositionAlt() {
  int raw = analogRead(FEEDBACK_PIN);   // 0–1023
  float voltage = (raw / 1023.0) * 5.0;

  // Use the total potentiometer resistance (e.g., 10000.0 ohms) 
  float R_total = 10000.0; 
  float R_bottom = (voltage / 5.0) * R_total;  

  // Normalize to 0–1 using your measured extremes
  float pos = (R_bottom - retract_resistance) /
              (extend_resistance - retract_resistance);

  // Clamp
  if (pos < 0.0) pos = 0.0;
  if (pos > 1.0) pos = 1.0;

  return pos;
}
*/
/*
// Define your calibrated raw extremes here (find these by reading analogRead() at the physical limits)
const int raw_retract = 50;   // Example raw value when fully retracted
const int raw_extend = 970;   // Example raw value when fully extended

float readPositionAlt() {
  int raw = analogRead(FEEDBACK_PIN);   // 0–1023

  // Map directly using raw ADC limits
  float pos = (float)(raw - raw_retract) / (raw_extend - raw_retract);

  // Clamp to ensure it stays between 0.0 and 1.0
  if (pos < 0.0) pos = 0.0;
  if (pos > 1.0) pos = 1.0;

  return pos;
}
*/

float readPositionAlt() {
  int raw = analogRead(FEEDBACK_PIN);   // 0–1023
  float voltage = (raw / 1023.0) * 5.0;

  // Calibrated voltage extremes based on your measurements
  float voltage_retract = 4.6; 
  float voltage_extend = 3.6;   

  // Since voltage drops during extension, invert the numerator
  float pos = (voltage_retract - voltage) / (voltage_retract - voltage_extend);

  // Clamp to keep it strictly between 0.0 and 1.0
  if (pos < 0.0) pos = 0.0;
  if (pos > 1.0) pos = 1.0;

  return pos;
}

// ============================================================================
// MOTOR CONTROL (WITH SAFETY LIMITS)
// ============================================================================
void motorStop() {
  analogWrite(RPWM, 0);
  analogWrite(LPWM, 0);
}

void extendMotor(int speed = 180) {
  if (readPositionAlt() >= 0.99) { // Safety limit: fully extended
    motorStop();
    return;
  }
  analogWrite(RPWM, speed);
  analogWrite(LPWM, 0);
}

void retractMotor(int speed = 180) {
  if (readPositionAlt() <= 0.01) { // Safety limit: fully retracted
    motorStop();
    return;
  }
  analogWrite(RPWM, 0);
  analogWrite(LPWM, speed);
}

// ============================================================================
// SETUP
// ============================================================================
void setup() {
  pinMode(RETX_CTRL, OUTPUT);
  digitalWrite(RETX_CTRL, LOW);

  Serial.begin(115200);
  Serial1.begin(9600);

  // LCD
  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0,0);
  lcd.print("System Startup...");

  // Buttons
  pinMode(PIN_PL, OUTPUT);
  pinMode(PIN_CP, OUTPUT);
  pinMode(PIN_Q7, INPUT);

  // Actuator + Motor Driver
  pinMode(RPWM, OUTPUT);
  pinMode(LPWM, OUTPUT);
  pinMode(FEEDBACK_PIN, INPUT);

  // --- Center actuator on startup using readPositionAlt() ---
  float pos = readPositionAlt();     // 0.0 → 1.0
  
  lcd.clear();
  lcd.setCursor(0,0);
  lcd.print("Centering actuator");

  while (pos < 0.48 || pos > 0.52) {
    if (pos < 0.50) extendMotor(180);
    else retractMotor(180);
    pos = readPositionAlt();
  }
  motorStop();
  delay(200);  

  lcd.clear();
  lcd.setCursor(0,0);
  lcd.print("Actuator centered");
  delay(1000); 
}

// ============================================================================
// MAIN LOOP
// ============================================================================
void loop() {
  // --- Phase 1: Capture Modbus frame ---
  sendModbusRequest();
  delayMicroseconds(1000);

  frameReady = captureModbusFrame();
  delayMicroseconds(1000);

  // --- Phase 2: Decode IMU data if frame is successfully captured ---
  if (frameReady) {
    decodeFrame();
  }

  // --- Phase 3: Always update LCD and check buttons ---
  updateLCD();
  printDebug();

  // --------------------------------------------------------------------------
  // FUTURE PHASE 2 HOOK: Add your IMU-to-Actuator response logic here
  // e.g., mapping roll/pitch to target actuator position.
  // --------------------------------------------------------------------------
}

// ============================================================================
// MODBUS REQUEST
// ============================================================================
void sendModbusRequest() {
  byte request[8];
  request[0] = SLAVE_ADDR;
  request[1] = FUNC_READ;
  request[2] = highByte(START_REG);
  request[3] = lowByte(START_REG);
  request[4] = highByte(REG_COUNT);
  request[5] = lowByte(REG_COUNT);

  uint16_t crc = calculateCRC(request, 6);
  request[6] = lowByte(crc);
  request[7] = highByte(crc);

  digitalWrite(RETX_CTRL, HIGH);
  delayMicroseconds(1000);

  Serial1.write(request, 8);
  Serial1.flush();
  delayMicroseconds(1000);

  digitalWrite(RETX_CTRL, LOW);
  delayMicroseconds(1000);
}

// ============================================================================
// MODBUS RESPONSE CAPTURE
// ============================================================================
bool captureModbusFrame() {
  uint32_t startTime = millis();
  const uint32_t timeout = 80;

  int bytesRead = 0;

  while ((millis() - startTime < timeout) && (bytesRead < 29)) {
    if (Serial1.available()) {
      modbusFrame[bytesRead++] = Serial1.read();
    }
  }

  if (bytesRead != 29) return false;
  if (modbusFrame[0] != SLAVE_ADDR || modbusFrame[1] != FUNC_READ) return false;

  uint16_t receivedCRC = (modbusFrame[28] << 8) | modbusFrame[27];
  if (calculateCRC(modbusFrame, 27) != receivedCRC) return false;

  return true;
}

// ============================================================================
// DECODE IMU FRAME
// ============================================================================
void decodeFrame() {
  int16_t rawRoll  = (modbusFrame[21] << 8) | modbusFrame[22];
  int16_t rawPitch = (modbusFrame[23] << 8) | modbusFrame[24];
  int16_t rawYaw   = (modbusFrame[25] << 8) | modbusFrame[26];
  int16_t rawGyroZ = (modbusFrame[13] << 8) | modbusFrame[14];

  roll  = rawRoll  / 32768.0 * 180.0;
  pitch = rawPitch / 32768.0 * 180.0;
  yaw   = rawYaw   / 32768.0 * 180.0;
  gyroZ = rawGyroZ / 32768.0 * 2000.0;
}

// ============================================================================
// LCD UPDATE
// ============================================================================
void updateLCD() {
  // Bearing (magnetic)
  lcd.setCursor(0,0);
  lcd.print("BRG: ");
  lcd.print(yaw,1);
  lcd.print(" degM");

  // Buttons
  uint8_t b = readButtons();
  const char* label = decodeButton(b);

  lcd.setCursor(16,0);
  lcd.print(label);
  lcd.print("   ");

  // ROT
  lcd.setCursor(0,1);
  lcd.print("ROT: ");
  lcd.print(gyroZ,1);
  lcd.print(" deg/s   ");

  // Heel
  lcd.setCursor(0,2);
  lcd.print("HEEL: ");
  lcd.print(roll,1);
  lcd.print(" deg     ");

  // Trim
  lcd.setCursor(0,3);
  lcd.print("TRIM: ");
  lcd.print(pitch,1);
  lcd.print(" deg     ");
}

// ============================================================================
// SERIAL DEBUG
// ============================================================================
void printDebug() {
  Serial.print("BRG:");
  Serial.print(yaw,1);
  Serial.print(" ROT:");
  Serial.print(gyroZ,1);
  Serial.print(" HEEL:");
  Serial.print(roll,1);
  Serial.print(" TRIM:");
  Serial.println(pitch,1);
}

// ============================================================================
// CRC
// ============================================================================
uint16_t calculateCRC(byte *buf, int len) {
  uint16_t crc = 0xFFFF;
  for (int pos = 0; pos < len; pos++) {
    crc ^= buf[pos];
    for (int i = 0; i < 8; i++) {
      if (crc & 1) crc = (crc >> 1) ^ 0xA001;
      else crc >>= 1;
    }
  }
  return crc;
}

// ============================================================================
// BUTTONS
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