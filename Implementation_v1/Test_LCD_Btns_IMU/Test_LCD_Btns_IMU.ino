/*
  WT901C-485 MODBUS RTU Test
  ===========================

  Reads three registers:
    0x003D = Roll
    0x003E = Pitch
    0x003F = Yaw

  WT901C settings:
    Modbus address: 0x50
    Baud rate:      9600
    Data format:    8N1

  Hardware:
    Arduino Mega 2560
    WT901C-485
    Automatic-direction TTL-to-RS485 module
    20x4 I2C LCD
    74HC165 button input

  Connections:
    Mega TX2 pin 16 -> RS485 module TTL receive/input
    Mega RX2 pin 17 <- RS485 module TTL transmit/output
    Mega GND         -> RS485 module GND
    RS485 A          -> WT901C A
    RS485 B          -> WT901C B
    Common GND recommended

  Arduino Serial Monitor:
    115200 baud
*/

#include <Wire.h>
#include <LiquidCrystal_I2C.h>

LiquidCrystal_I2C lcd(0x27, 20, 4);

// =====================================================
// 74HC165 pins
// =====================================================

const uint8_t PIN_PL = 22;
const uint8_t PIN_CP = 23;
const uint8_t PIN_Q7 = 24;

// =====================================================
// Modbus settings
// =====================================================

const uint8_t IMU_ADDRESS = 0x50;

const unsigned long MODBUS_BAUD = 9600;
const unsigned long POLL_INTERVAL_MS = 200;
const unsigned long RESPONSE_TIMEOUT_MS = 150;
const unsigned long IMU_OFFLINE_TIMEOUT_MS = 1000;

// Request:
//
// Address       50
// Function      03
// Start         00 3D
// Quantity      00 03
// CRC           99 86
//
// CRC is transmitted low byte first.

const uint8_t modbusRequest[] =
{
  0x50,
  0x03,
  0x00, 0x3D,
  0x00, 0x03,
  0x99, 0x86
};

// Expected normal response:
// Address
// Function
// Byte count
// Six data bytes
// CRC low
// CRC high
//
// Total = 11 bytes

const uint8_t RESPONSE_LENGTH = 11;

uint8_t modbusBuffer[RESPONSE_LENGTH];
uint8_t bufferIndex = 0;

// =====================================================
// IMU values
// =====================================================

float rollAngle = 0.0f;
float pitchAngle = 0.0f;
float yawAngle = 0.0f;

bool imuOnline = false;
bool waitingForResponse = false;

unsigned long lastPacketTime = 0;
unsigned long lastRequestTime = 0;
unsigned long requestSentTime = 0;

// =====================================================
// Modbus CRC-16
// =====================================================

uint16_t ModbusCRC(const uint8_t *buffer, uint8_t length)
{
  uint16_t crc = 0xFFFF;

  for (uint8_t position = 0; position < length; position++)
  {
    crc ^= buffer[position];

    for (uint8_t bit = 0; bit < 8; bit++)
    {
      if (crc & 0x0001)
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

// =====================================================
// Print byte as two hexadecimal digits
// =====================================================

void printHexByte(uint8_t value)
{
  if (value < 0x10)
  {
    Serial.print('0');
  }

  Serial.print(value, HEX);
}

// =====================================================
// Send Modbus request
// =====================================================

void sendModbusRequest()
{
  // Discard any old or incomplete bytes before beginning
  // a new transaction.

  while (Serial2.available() > 0)
  {
    Serial2.read();
  }

  bufferIndex = 0;

  Serial.print("TX: ");

  for (uint8_t i = 0; i < sizeof(modbusRequest); i++)
  {
    printHexByte(modbusRequest[i]);
    Serial.print(' ');
  }

  Serial.println();

  Serial2.write(modbusRequest, sizeof(modbusRequest));

  // Wait until all request bytes have physically left UART2.
  Serial2.flush();

  requestSentTime = millis();
  waitingForResponse = true;
}

// =====================================================
// Process complete Modbus response
// =====================================================

void processModbusResponse()
{
  Serial.print("RX: ");

  for (uint8_t i = 0; i < RESPONSE_LENGTH; i++)
  {
    printHexByte(modbusBuffer[i]);
    Serial.print(' ');
  }

  Serial.println();

  // Check address.

  if (modbusBuffer[0] != IMU_ADDRESS)
  {
    Serial.println("Error: wrong device address");
    return;
  }

  // Check function.

  if (modbusBuffer[1] != 0x03)
  {
    Serial.println("Error: unexpected function code");
    return;
  }

  // Three registers should produce six data bytes.

  if (modbusBuffer[2] != 0x06)
  {
    Serial.println("Error: unexpected byte count");
    return;
  }

  // Check CRC over the first nine bytes.

  uint16_t calculatedCRC = ModbusCRC(modbusBuffer, 9);

  uint16_t receivedCRC =
      (uint16_t)modbusBuffer[9]
    | ((uint16_t)modbusBuffer[10] << 8);

  if (calculatedCRC != receivedCRC)
  {
    Serial.print("CRC error. Calculated: 0x");
    Serial.print(calculatedCRC, HEX);

    Serial.print(" Received: 0x");
    Serial.println(receivedCRC, HEX);

    return;
  }

  // Modbus register values are transmitted high byte first.

  int16_t rollRaw =
      ((int16_t)modbusBuffer[3] << 8)
    | modbusBuffer[4];

  int16_t pitchRaw =
      ((int16_t)modbusBuffer[5] << 8)
    | modbusBuffer[6];

  int16_t yawRaw =
      ((int16_t)modbusBuffer[7] << 8)
    | modbusBuffer[8];

  rollAngle  = rollRaw  * 180.0f / 32768.0f;
  pitchAngle = pitchRaw * 180.0f / 32768.0f;
  yawAngle   = yawRaw   * 180.0f / 32768.0f;

  // Convert signed yaw to a 0–360-degree heading.

  if (yawAngle < 0.0f)
  {
    yawAngle += 360.0f;
  }

  lastPacketTime = millis();
  imuOnline = true;

  Serial.print("Roll: ");
  Serial.print(rollAngle, 2);

  Serial.print("  Pitch: ");
  Serial.print(pitchAngle, 2);

  Serial.print("  Heading: ");
  Serial.println(yawAngle, 2);
}

// =====================================================
// Read incoming Modbus bytes
// =====================================================

void readModbusResponse()
{
  while (Serial2.available() > 0)
  {
    uint8_t byteIn = Serial2.read();

    // Synchronise on the device address.

    if (bufferIndex == 0 && byteIn != IMU_ADDRESS)
    {
      Serial.print("Ignored byte: ");
      printHexByte(byteIn);
      Serial.println();

      continue;
    }

    if (bufferIndex < RESPONSE_LENGTH)
    {
      modbusBuffer[bufferIndex++] = byteIn;
    }

    if (bufferIndex == RESPONSE_LENGTH)
    {
      waitingForResponse = false;
      bufferIndex = 0;

      processModbusResponse();
    }
  }
}

// =====================================================
// 74HC165 button reading
// =====================================================

uint8_t readButtons()
{
  digitalWrite(PIN_PL, LOW);
  delayMicroseconds(5);
  digitalWrite(PIN_PL, HIGH);

  uint8_t value = 0;

  for (uint8_t i = 0; i < 8; i++)
  {
    value <<= 1;

    if (digitalRead(PIN_Q7))
    {
      value |= 1;
    }

    digitalWrite(PIN_CP, HIGH);
    delayMicroseconds(1);
    digitalWrite(PIN_CP, LOW);
  }

  return value;
}

// The buttons appear to be active-low:
// 1 = not pressed
// 0 = pressed

const char *decodeButton(uint8_t value)
{
  if (value == 0xFF)
  {
    return "NONE";
  }

  if (!(value & 0b00000001)) return "R_L";
  if (!(value & 0b00000010)) return "Y_L";
  if (!(value & 0b00000100)) return "G_L";
  if (!(value & 0b00001000)) return "B_L";
  if (!(value & 0b00010000)) return "B_R";
  if (!(value & 0b00100000)) return "G_R";
  if (!(value & 0b01000000)) return "Y_R";
  if (!(value & 0b10000000)) return "R_R";

  return "MULTI";
}

// =====================================================
// LCD update
// =====================================================

void updateLCD()
{
  static unsigned long lastDisplayTime = 0;

  unsigned long now = millis();

  if (now - lastDisplayTime < 150)
  {
    return;
  }

  lastDisplayTime = now;

  lcd.setCursor(0, 0);

  if (imuOnline)
  {
    lcd.print("Bearing:            ");

    lcd.setCursor(9, 0);
    lcd.print(yawAngle, 1);
    lcd.write(223); // degree character on most LCDs
  }
  else
  {
    lcd.print("IMU OFFLINE         ");
  }

  lcd.setCursor(0, 1);
  lcd.print("Roll :              ");

  lcd.setCursor(7, 1);
  lcd.print(rollAngle, 1);

  lcd.setCursor(0, 2);
  lcd.print("Pitch:              ");

  lcd.setCursor(7, 2);
  lcd.print(pitchAngle, 1);

  lcd.setCursor(0, 3);
  lcd.print("Btn:                ");

  lcd.setCursor(5, 3);
  lcd.print(decodeButton(readButtons()));
}

// =====================================================
// Setup
// =====================================================

void setup()
{
  pinMode(PIN_PL, OUTPUT);
  pinMode(PIN_CP, OUTPUT);
  pinMode(PIN_Q7, INPUT);

  digitalWrite(PIN_PL, HIGH);
  digitalWrite(PIN_CP, LOW);

  // USB Serial Monitor.
  Serial.begin(115200);

  // WT901C RS485 UART.
  Serial2.begin(MODBUS_BAUD, SERIAL_8N1);

  lcd.init();
  lcd.backlight();
  lcd.clear();

  lcd.setCursor(0, 0);
  lcd.print("WT901C-485 Test");

  Serial.println();
  Serial.println("WT901C-485 Modbus test");
  Serial.println("Serial Monitor: 115200 baud");
  Serial.println("WT901C Serial2: 9600 baud");
  Serial.println("Mega TX2: pin 16");
  Serial.println("Mega RX2: pin 17");
  Serial.println();

  // Check the fixed request CRC at startup.

  uint16_t crc = ModbusCRC(modbusRequest, 6);

  Serial.print("Request CRC calculated as: 0x");
  Serial.println(crc, HEX);

  Serial.println("Expected CRC value: 0x8699");
  Serial.println("Transmitted CRC bytes: 99 86");
  Serial.println();

  delay(1000);
}

// =====================================================
// Main loop
// =====================================================

void loop()
{
  unsigned long now = millis();

  // Continuously collect incoming bytes.

  readModbusResponse();

  // Declare the current request failed after the timeout.

  if (waitingForResponse &&
      now - requestSentTime >= RESPONSE_TIMEOUT_MS)
  {
    waitingForResponse = false;
    bufferIndex = 0;

    Serial.println("RX: no response");
    Serial.println();
  }

  // Send a new request only when the previous request has
  // completed or timed out.

  if (!waitingForResponse &&
      now - lastRequestTime >= POLL_INTERVAL_MS)
  {
    lastRequestTime = now;
    sendModbusRequest();
  }

  // Determine whether the IMU has stopped responding.

  if (imuOnline &&
      now - lastPacketTime > IMU_OFFLINE_TIMEOUT_MS)
  {
    imuOnline = false;
  }

  updateLCD();
}