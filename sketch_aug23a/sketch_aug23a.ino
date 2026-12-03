// IMU Modbus test without LCD output

const byte SLAVE_ADDR = 0x50;
const byte FUNC_READ  = 0x03;

const uint16_t START_REG = 0x0034;
const uint16_t REG_COUNT = 0x000C;

#define RETX_CTRL 30

float roll, pitch, yaw;
float gyroZ;

void setup() {
  pinMode(RETX_CTRL, OUTPUT);
  digitalWrite(RETX_CTRL, LOW);

  Serial.begin(115200);
  Serial1.begin(9600);

  Serial.println("WT901C Modbus IMU (No LCD)");
}

void loop() {

  sendModbusRequest();
  delayMicroseconds(1000);

  bool ok = readModbusResponse();
  delayMicroseconds(1000);

  if (ok) {
    Serial.print("BRG:");
    Serial.print(yaw,1);
    Serial.print(" ROT:");
    Serial.print(gyroZ,1);
    Serial.print(" HEEL:");
    Serial.print(roll,1);
    Serial.print(" TRIM:");
    Serial.println(pitch,1);
  }
}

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

bool readModbusResponse() {
  uint32_t startTime = millis();
  const uint32_t timeout = 80;

  byte response[29];
  int bytesRead = 0;

  while ((millis() - startTime < timeout) && (bytesRead < 29)) {
    if (Serial1.available()) {
      response[bytesRead++] = Serial1.read();
    }
  }

  if (bytesRead != 29) {
    Serial.print("Timeout or bad header (bytes=");
    Serial.print(bytesRead);
    Serial.println(")");
    return false;
  }

  if (response[0] != SLAVE_ADDR || response[1] != FUNC_READ) {
    Serial.println("Bad header");
    return false;
  }

  uint16_t receivedCRC = (response[28] << 8) | response[27];
  if (calculateCRC(response, 27) != receivedCRC) {
    Serial.println("CRC fail");
    return false;
  }

  int16_t rawRoll  = (response[21] << 8) | response[22];
  int16_t rawPitch = (response[23] << 8) | response[24];
  int16_t rawYaw   = (response[25] << 8) | response[26];
  int16_t rawGyroZ = (response[13] << 8) | response[14];

  roll  = rawRoll  / 32768.0 * 180.0;
  pitch = rawPitch / 32768.0 * 180.0;
  yaw   = rawYaw   / 32768.0 * 180.0;

  gyroZ = rawGyroZ / 32768.0 * 2000.0;

  return true;
}

uint16_t calculateCRC(byte *buf, int len) {
  uint16_t crc = 0xFFFF;
  for (int pos = 0; pos < len; pos++) {
    crc ^= buf[pos];
    for (int i = 0; i < 8; i++) {
      if (crc & 1) {
        crc = (crc >> 1) ^ 0xA001;
      } else {
        crc >>= 1;
      }
    }
  }
  return crc;
}
