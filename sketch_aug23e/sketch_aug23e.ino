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
float roll, pitch, yaw;
float gyroZ;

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
// READ ACTUATOR POSITION (0.0 → 1.0) USING MEASURED VOLTAGES
// ============================================================================
float readPosition() {
  int raw = analogRead(FEEDBACK_PIN);
  float voltage = (raw / 1023.0) * 5.0;

  const float V_EXT = 3.598;   // fully extended
  const float V_RET = 4.868;   // fully retracted

  float pos = (voltage - V_EXT) / (V_RET - V_EXT);  // 0.0 → 1.0

  //if (pos < 0) pos = 0;
  //if (pos > 1) pos = 1;

  return pos;
}

// ============================================================================
// ACTUATOR FEEDBACK CALIBRATION using resistance calc as an alternative (YOUR MEASURED VALUES)
// ============================================================================
float retract_resistance = 9650.0;   // fully retracted
float extend_resistance  = 7130.0;      // fully extended

// ============================================================================
// MOTOR CONTROL
// ============================================================================
void motorStop() {
  analogWrite(RPWM, 0);
  analogWrite(LPWM, 0);
}

void motorExtend() {
  analogWrite(RPWM, 180);
  analogWrite(LPWM, 0);
}

void motorRetract() {
  analogWrite(RPWM, 0);
  analogWrite(LPWM, 180);
}

void extendMotor(int speed = 180) {
  analogWrite(RPWM, speed);
  analogWrite(LPWM, 0);
}

void retractMotor(int speed = 180) {
  analogWrite(RPWM, 0);
  analogWrite(LPWM, speed);
}

void stopMotor() {
  analogWrite(RPWM, 0);
  analogWrite(LPWM, 0);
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

  // --- Center actuator on startup using readPosition() ---
  //float pos = readPosition();     // 0.0 → 1.0
  float pos = readPositionAlt();     // 0.0 → 1.0
  float center = 0.5;             // midpoint
  unsigned long start = millis();

  lcd.clear();
  lcd.setCursor(0,0);
  lcd.print("Centering actuator");

  // while (abs(pos - center) > 0.05) {   // ±5%
  //   if (pos > center) {
  //     motorExtend();
  //   } else {
  //     motorRetract();
  //   }

  //   delay(50);
  //   pos = readPosition();

  //   if (millis() - start > 3000) break;  // safety timeout
  // }
  // motorStop();

    while (pos < 0.48 || pos > 0.52) {
    if (pos < 0.50) extendMotor(180);
    else retractMotor(180);
    pos = readPosition();
  }
  stopMotor();

  lcd.clear();
  lcd.setCursor(0,0);
  lcd.print("Actuator centered");
  delay(1000);

  lcd.clear();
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

  // --- Phase 2: Decode + Display ---
  if (frameReady) {
    decodeFrame();
    updateLCD();
    printDebug();
  }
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
// MODBUS RESPONSE CAPTURE (DOUBLE BUFFER)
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

// ============================================================================
// READ ACTUATOR POSITION (0.0 → 1.0)
// ============================================================================
float readPositionAlt() {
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





