#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <math.h>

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
// ACTUATOR FEEDBACK CALIBRATION (4.6V Retracted -> 3.6V Extended)
// ============================================================================
float voltage_retract = 4.6; 
float voltage_extend  = 3.6;   

// ============================================================================
// READ ACTUATOR POSITION (0.0 → 1.0)
// ============================================================================
// ============================================================================
// ACTUATOR FEEDBACK CALIBRATION (RAW ADC LIMITS)
// ============================================================================
const int raw_retract = 1023;  // Fully retracted raw ADC
const int raw_extend  = 680;   // Fully extended raw ADC

// ============================================================================
// READ ACTUATOR POSITION (0.0 → 1.0) USING RAW ADC
// ============================================================================
float readPositionAlt() {
  int raw = analogRead(FEEDBACK_PIN);   // 0–1023

  // Since the raw ADC value decreases as the actuator extends:
  float pos = (float)(raw_retract - raw) / (raw_retract - raw_extend);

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
  if (readPositionAlt() >= 0.99) { 
    motorStop();
    return;
  }
  analogWrite(RPWM, speed);
  analogWrite(LPWM, 0);
}

void retractMotor(int speed = 180) {
  if (readPositionAlt() <= 0.01) { 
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

  // --- Center actuator on startup using raw ADC limits ---
  int rawVal = analogRead(FEEDBACK_PIN);     
  
  lcd.clear();
  lcd.setCursor(0,0);
  lcd.print("Centering actuator");

  // Target raw ADC center is 977.5 (accepting 977 or 978)
    // Target raw ADC center is 823 (accepting 822 or 824)
  while (rawVal < 852 || rawVal > 854) {
    float pos = readPositionAlt();
    
    // Display raw ADC and calculated position on LCD rows 1 and 2
    lcd.setCursor(0, 1);
    lcd.print("ADC: "); lcd.print(rawVal); lcd.print("   ");
    lcd.setCursor(0, 2);
    lcd.print("Pos: "); lcd.print(pos, 2); lcd.print("   ");

    // If rawVal is higher than 978, it's too retracted -> extend it
    // If rawVal is lower than 977, it's too extended -> retract it
if (rawVal > 856) {
  extendMotor(100);
} else if (rawVal < 852) {
  retractMotor(100);
} else {
  // rawVal is between 822 and 824: do nothing or stop motor
  // stopMotor(); 
}
    
    // Short burst to prevent momentum overshooting
    delay(25); 
    motorStop();
    
    // Brief settle time before re-reading
    delay(40); 
    rawVal = analogRead(FEEDBACK_PIN);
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
  // Correct for deviation of the IMU
   if (yaw < 0) {
    yaw = yaw + 7.0*sin(-PI*yaw/180.0); //Correction of between 0 and 7 degrees
  } 
  else if (yaw > 0) {
    yaw = yaw - 7.0*sin(PI*yaw/180.0); //Correction of between 0 and 7 degrees
  }
  // Convert to 0-360 clockwise reading from magnetic N 
 if (yaw < 0) {
    yaw = -yaw;         // Rule 1: If negative, make it positive
  } 
  else if (yaw > 0) {
    yaw = 360.0 - yaw;  // Rule 2: If positive, make it 360 - yaw
  }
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
  lcd.print(" deg   ");

  // --- Print Raw ADC Value on the Bottom Right (Columns 15-19) ---
  lcd.setCursor(15,3);
  int rawVal = analogRead(FEEDBACK_PIN);
  lcd.print(rawVal);
  if (rawVal < 10) lcd.print("   ");
  else if (rawVal < 100) lcd.print("  ");
  else if (rawVal < 1000) lcd.print(" ");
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