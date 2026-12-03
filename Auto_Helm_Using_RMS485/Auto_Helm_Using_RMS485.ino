// ============================================================================
// AUTOHELM SYSTEM — WT901C IMU + BUTTONS + ACTUATOR + LCD (20x4 I2C)
// Arduino Mega 2560 ↔ MAX485
// Mega 2560		MAX485
// 5V			        VCC
// GND			      GND
// TX1 (Pin 18)		DI
// RX1 (Pin 19)		RO
// Pin 30		      DE
// Pin 30		      RE ( DE and RE are linked together)
//
// MAX485 ↔ WT901C-485 IMU
// MAX485		WT901C
// A		    A
// B		    B
// GND 		  GND
// VCC 		  VCC
//
// Arduino Serial pins:
// Serial  -> PC USB Monitor for debugging
// Serial1 -> WT901C RS485 link
// ============================================================================

#include <Arduino.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>

// ============================================================================
// LCD OBJECT (20x4)
// ============================================================================
LiquidCrystal_I2C lcd(0x27, 20, 4);

// ============================================================================
// 74HC165 BUTTON SHIFT REGISTER PINS
// ============================================================================
#define PIN_PL  22
#define PIN_CP  23
#define PIN_Q7  24

// ============================================================================
// WT901C RS485 MODBUS SETTINGS
// ============================================================================
const byte SLAVE_ADDR = 0x50;
const byte FUNC_READ  = 0x03;

const uint16_t START_REG = 0x0034;
const uint16_t REG_COUNT = 0x000C;

#define RETX_CTRL 30

// ============================================================================
// IMU VALUES
// ============================================================================
float imuAccX = 0.0;
float imuAccY = 0.0;
float imuAccZ = 0.0;

float imuRoll  = 0.0;
float imuPitch = 0.0;
float imuYaw   = 0.0;

// ============================================================================
// ACTUATOR FEEDBACK CALIBRATION
// ============================================================================
float retract_resistance = 9650.0;
float extend_resistance  = 7130.0;

// ============================================================================
// ACTUATOR PINS (IBT‑2 MOTOR DRIVER)
// ============================================================================
const int FEEDBACK_PIN = A10;
const int RPWM = 44;
const int LPWM = 45;

// ============================================================================
// TARGET HEADING STORAGE
// ============================================================================
float TARGET_HEADING = 0.0;
bool targetHeadingSet = false;

// ============================================================================
// BUTTON STATE
// ============================================================================
uint8_t lastButtons = 0xFF;

// ============================================================================
// READ BUTTONS FROM 74HC165
// ============================================================================
uint8_t readButtons()
{
  digitalWrite(PIN_PL, LOW);
  delayMicroseconds(5);
  digitalWrite(PIN_PL, HIGH);

  uint8_t value = 0;

  for (int i = 0; i < 8; i++)
  {
    value <<= 1;
    value |= digitalRead(PIN_Q7);

    digitalWrite(PIN_CP, HIGH);
    digitalWrite(PIN_CP, LOW);
  }

  return value;
}

// ============================================================================
// DECODE BUTTON NAME
// ============================================================================
const char* decodeButton(uint8_t b)
{
  if (b == 0xFF) return "NONE";

  if (b & 0b00000001) return "R_L";
  if (b & 0b00000010) return "Y_L";
  if (b & 0b00000100) return "G_L";
  if (b & 0b00001000) return "B_L";
  if (b & 0b00010000) return "B_R";
  if (b & 0b00100000) return "G_R";
  if (b & 0b01000000) return "Y_R";
  if (b & 0b10000000) return "R_R";

  return "";
}

// ============================================================================
// READ ACTUATOR POSITION
// ============================================================================
float readPosition()
{
  int raw = analogRead(FEEDBACK_PIN);

  float voltage = (raw / 1023.0) * 5.0;

  float R_bottom =
      (voltage / 5.0) * retract_resistance;

  float pos =
      (R_bottom - retract_resistance) /
      (extend_resistance - retract_resistance);

  if (pos < 0) pos = 0;
  if (pos > 1) pos = 1;

  return pos;
}

// ============================================================================
// MOTOR CONTROL
// ============================================================================
void stopMotor()
{
  analogWrite(RPWM, 0);
  analogWrite(LPWM, 0);
}

void extendMotor(int speed = 200)
{
  analogWrite(RPWM, speed);
  analogWrite(LPWM, 0);
}

void retractMotor(int speed = 200)
{
  analogWrite(RPWM, 0);
  analogWrite(LPWM, speed);
}

// ============================================================================
// MODBUS CRC
// ============================================================================
uint16_t calculateCRC(byte *buf, int len)
{
  uint16_t crc = 0xFFFF;

  for (int pos = 0; pos < len; pos++)
  {
    crc ^= (uint16_t)buf[pos];

    for (int i = 8; i != 0; i--)
    {
      if ((crc & 0x0001) != 0)
      {
        crc >>= 1;
        crc ^= 0xA001;
      }
      else
      {
        crc >>= 1;
      }
    }
  }

  return crc;
}

// ============================================================================
// READ WT901C
// ============================================================================
bool readWT901()
{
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

  byte response[29];
  memset(response, 0, sizeof(response));

  int bytesRead = 0;

  uint32_t startTime = millis();

  while ((millis() - startTime < 80) &&
         (bytesRead < 29))
  {
    if (Serial1.available())
    {
      response[bytesRead++] = Serial1.read();
    }
  }

  if (bytesRead != 29)
    return false;

  if (response[0] != SLAVE_ADDR)
    return false;

  if (response[1] != FUNC_READ)
    return false;

  uint16_t receivedCRC =
      (response[28] << 8) | response[27];

  if (calculateCRC(response, 27) != receivedCRC)
    return false;

  int16_t rawAccX  = (response[3]  << 8) | response[4];
  int16_t rawAccY  = (response[5]  << 8) | response[6];
  int16_t rawAccZ  = (response[7]  << 8) | response[8];

  int16_t rawRoll  = (response[21] << 8) | response[22];
  int16_t rawPitch = (response[23] << 8) | response[24];
  int16_t rawYaw   = (response[25] << 8) | response[26];

  imuAccX = (float)rawAccX / 32768.0 * 16.0;
  imuAccY = (float)rawAccY / 32768.0 * 16.0;
  imuAccZ = (float)rawAccZ / 32768.0 * 16.0;

  imuRoll  = (float)rawRoll  / 32768.0 * 180.0;
  imuPitch = (float)rawPitch / 32768.0 * 180.0;
  imuYaw   = (float)rawYaw   / 32768.0 * 180.0;

  return true;
}

// ============================================================================
// SETUP
// ============================================================================
void setup()
{
  Serial.begin(115200);

  pinMode(RETX_CTRL, OUTPUT);
  digitalWrite(RETX_CTRL, LOW);

  Serial1.begin(9600);

  pinMode(PIN_PL, OUTPUT);
  pinMode(PIN_CP, OUTPUT);
  pinMode(PIN_Q7, INPUT);

  pinMode(RPWM, OUTPUT);
  pinMode(LPWM, OUTPUT);

  stopMotor();

  lcd.init();
  lcd.backlight();
  lcd.clear();

  lcd.setCursor(0, 0);
  lcd.print("AutoHelm System");

  lcd.setCursor(0, 1);
  lcd.print("WT901C Starting");

  delay(1000);

  lcd.setCursor(0, 2);
  lcd.print("Centering...");

  float pos = readPosition();

  while (pos < 0.48 || pos > 0.52)
  {
    if (pos < 0.50)
      extendMotor(180);
    else
      retractMotor(180);

    pos = readPosition();
  }

  stopMotor();

  lcd.setCursor(0, 3);
  lcd.print("Centered OK");

  delay(1000);
  lcd.clear();
}

// ============================================================================
// MAIN LOOP
// ============================================================================
void loop()
{
  readWT901();

  uint8_t b = readButtons();
  const char* label = decodeButton(b);

  float pos = readPosition();
  float posPercent = pos * 100.0;

  bool retractHeld = (b & 0b00000001);
  bool extendHeld  = (b & 0b10000000);

  if (retractHeld && pos > 0.01)
  {
    retractMotor(180);
  }
  else if (extendHeld && pos < 0.99)
  {
    extendMotor(180);
  }
  else
  {
    stopMotor();
  }

  bool BL_now  = (b & 0b00001000);
  bool BL_prev = (lastButtons & 0b00001000);

  float heading = imuYaw;

  if (heading < 0)
    heading += 360.0;

  if (BL_now && !BL_prev)
  {
    TARGET_HEADING = heading;
    targetHeadingSet = true;
  }

  float error = 0;

  if (targetHeadingSet)
  {
    error = heading - TARGET_HEADING;

    if (error > 180)
      error -= 360;

    if (error < -180)
      error += 360;
  }

  lcd.setCursor(0, 0);
  lcd.print("Act:");
  lcd.setCursor(4, 0);
  lcd.print(posPercent, 1);
  lcd.print("%   ");

  lcd.setCursor(0, 1);
  lcd.print("Btn:");
  lcd.print(label);
  lcd.print("      ");

  lcd.setCursor(0, 2);
  lcd.print("Hdg:");
  lcd.print(heading, 1);
  lcd.print("      ");

  lcd.setCursor(0, 3);
  lcd.print("Err:");
  lcd.print(error, 1);
  lcd.print("      ");

  lastButtons = b;

  delay(40);
}
