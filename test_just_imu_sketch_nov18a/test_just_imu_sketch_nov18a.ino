#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <math.h>

LiquidCrystal_I2C lcd(0x27, 20, 4);

// ============================================================================
// IMU (WitMotion WT901C-485 Modbus) Standalone Test with LCD
// ============================================================================
const byte SLAVE_ADDR = 0x50;  // Default Modbus address
const byte FUNC_READ  = 0x03;  // Modbus Read Holding Registers

const uint16_t START_REG = 0x0034; // Begins at Acceleration X
const uint16_t REG_COUNT = 0x000C; // 12 Registers = 24 Data Bytes Total

#define RETX_CTRL 30 // Controls MAX485 DE/RE (HIGH=TX, LOW=RX)

byte modbusFrame[29];

// Decoded IMU values
float roll = 0, pitch = 0, yaw = 0;
float gyroZ = 0;

void setup() {
  // Give the IMU hardware time to boot and stabilize after power-on
  delay(1500);

  pinMode(RETX_CTRL, OUTPUT);
  digitalWrite(RETX_CTRL, LOW); // Start in RECEIVE mode

  Serial.begin(115200);         // Optional PC Serial Monitor debugging
  Serial1.begin(9600);          // Hardware Serial 1 to MAX485 / IMU (Pins 18 TX1, 19 RX1)

  // LCD Initialization
  lcd.init();
  lcd.backlight();
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("IMU Test Startup...");
  delay(1000);
  lcd.clear();
}

void loop() {
  sendModbusRequest();
  delayMicroseconds(100);

  if (captureModbusFrame()) {
    decodeFrame();
    updateLCD();
  }

  delay(100); // ~10Hz sampling rate
}

// ============================================================================
// MODBUS REQUEST
// ============================================================================
void sendModbusRequest() {
  // Clear any stale/misaligned bytes sitting in the RX buffer before querying
  while (Serial1.available()) {
    Serial1.read();
  }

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

  // Switch MAX485 to Transmit mode
  digitalWrite(RETX_CTRL, HIGH);
  delayMicroseconds(100);

  Serial1.write(request, 8);
  Serial1.flush(); // Wait until last stop bit physically leaves the UART
  delayMicroseconds(100);

  // Immediately switch MAX485 back to Receive mode
  digitalWrite(RETX_CTRL, LOW);
  delayMicroseconds(100);
}

// ============================================================================
// MODBUS RESPONSE CAPTURE
// ============================================================================
bool captureModbusFrame() {
  uint32_t startTime = millis();
  const uint32_t timeout = 80;
  int bytesRead = 0;

  memset(modbusFrame, 0, sizeof(modbusFrame));

  while ((millis() - startTime < timeout) && (bytesRead < 29)) {
    if (Serial1.available()) {
      modbusFrame[bytesRead++] = Serial1.read();
    }
  }

  if (bytesRead == 0) {
    lcd.setCursor(0, 0);
    lcd.print("ERR: IMU Timeout    ");
    Serial.println("Error: Device Response Timeout.");
    return false;
  }

  if (bytesRead != 29 || modbusFrame[0] != SLAVE_ADDR || modbusFrame[1] != FUNC_READ) {
    lcd.setCursor(0, 0);
    lcd.print("ERR: Frame Bytes=");
    lcd.print(bytesRead);
    lcd.print("  ");
    Serial.print("Error: Framing issue. Bytes=");
    Serial.println(bytesRead);
    return false;
  }

  uint16_t receivedCRC = (modbusFrame[28] << 8) | modbusFrame[27];
  if (calculateCRC(modbusFrame, 27) != receivedCRC) {
    lcd.setCursor(0, 0);
    lcd.print("ERR: CRC Mismatch   ");
    Serial.println("Error: Modbus CRC mismatch.");
    return false;
  }

  return true;
}

// ============================================================================
// DECODE IMU FRAME
// ============================================================================
void decodeFrame() {
  int16_t rawGyroZ = (modbusFrame[13] << 8) | modbusFrame[14];
  int16_t rawRoll  = (modbusFrame[21] << 8) | modbusFrame[22];
  int16_t rawPitch = (modbusFrame[23] << 8) | modbusFrame[24];
  int16_t rawYaw   = (modbusFrame[25] << 8) | modbusFrame[26];

  roll  = rawRoll  / 32768.0 * 180.0;
  pitch = rawPitch / 32768.0 * 180.0;
  yaw   = rawYaw   / 32768.0 * 180.0;

  // Correct for deviation of the IMU
  if (yaw < 0) {
    yaw = yaw + 7.0 * sin(-PI * yaw / 180.0);
  } 
  else if (yaw > 0) {
    yaw = yaw - 7.0 * sin(PI * yaw / 180.0);
  }

  // Convert to 0-360 clockwise reading from magnetic N
  if (yaw < 0) {
    yaw = -yaw;
  } 
  else if (yaw > 0) {
    yaw = 360.0 - yaw;
  }

  gyroZ = rawGyroZ / 32768.0 * 2000.0;
}

// ============================================================================
// LCD UPDATE (Matches Autohelm Layout)
// ============================================================================
void updateLCD() {
  // Row 0: Bearing (magnetic)
  lcd.setCursor(0, 0);
  lcd.print("BRG: ");
  lcd.print(yaw, 1);
  lcd.print(" degM      "); // Trailing spaces clear any leftover error text

  // Row 1: Rate of Turn (ROT)
  lcd.setCursor(0, 1);
  lcd.print("ROT: ");
  lcd.print(gyroZ, 1);
  lcd.print(" deg/s     ");

  // Row 2: Heel
  lcd.setCursor(0, 2);
  lcd.print("HEEL: ");
  lcd.print(roll, 1);
  lcd.print(" deg       ");

  // Row 3: Trim
  lcd.setCursor(0, 3);
  lcd.print("TRIM: ");
  lcd.print(pitch, 1);
  lcd.print(" deg      ");
}

// ============================================================================
// MODBUS CRC-16
// ============================================================================
uint16_t calculateCRC(byte *buf, int len) {
  uint16_t crc = 0xFFFF;
  for (int pos = 0; pos < len; pos++) {
    crc ^= (uint16_t)buf[pos];
    for (int i = 0; i < 8; i++) {
      if (crc & 1) crc = (crc >> 1) ^ 0xA001;
      else crc >>= 1;
    }
  }
  return crc;
}
