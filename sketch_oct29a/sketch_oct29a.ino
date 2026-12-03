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

#define RETX_CTRL 7 //30

byte modbusFrame[29];
bool frameReady = false;

// Decoded IMU values
float roll = 0, pitch = 0, yaw = 0;
float gyroZ = 0;

int desiredMheading = 0; // Stores the target magnetic heading when R_R is pressed
int extension_delta = 7; // Target change in ADC units per button press
// ============================================================================
// ACTUATOR FEEDBACK CALIBRATION (RAW ADC LIMITS)
// ============================================================================
const int raw_retract = 979; //985;   // Fully retracted raw ADC 977-981
const int raw_extend  = 725; //710;   // Fully extended raw ADC 722-727
// Automatically calculate the integer midpoint (710 + 985) / 2 = 847.5 -> integer 847
const int centerADC = (raw_retract + raw_extend) / 2; // instead of 850
// ============================================================================
// BUTTONS (74HC165)
// ============================================================================
#define PIN_PL  4 //22
#define PIN_CP  5 //23
#define PIN_Q7  6 //24

// ============================================================================
// ACTUATOR + MOTOR DRIVER (IBT‑2)
// ============================================================================
const int FEEDBACK_PIN = A0; // A10;
const int RPWM          = 9;  // 44;
const int LPWM         = 10; //45;

// ============================================================================
// ACTUATOR FEEDBACK CALIBRATION (4.6V Retracted -> 3.6V Extended)
// ============================================================================
float voltage_retract = 4.85; 
float voltage_extend  = 3.59;   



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

void extendMotor(int speed = 120) {
  // Use raw ADC limit (Fully extended = 725)
  //if (analogRead(FEEDBACK_PIN) <= raw_extend) { 
    if(getSmoothedADC(10) <= raw_extend) { 
    motorStop();
    return;
  }
  analogWrite(LPWM, 0);
  analogWrite(RPWM, speed);
  delay(20);
}

void retractMotor(int speed = 120) {
  // Use raw ADC limit (Fully retracted = 979)
  //if (analogRead(FEEDBACK_PIN) >= raw_retract) { 
    if(getSmoothedADC(10) >= raw_retract) {    
    motorStop();
    return;
  }
  analogWrite(RPWM, 0);
  analogWrite(LPWM, speed);
  delay(20);
}

// Function to get an average number of readings
int getSmoothedADC(int numReadings) {
  long sum = 0; // Use long to prevent potential overflow if taking many readings
  int validCount = 0;

  for (int i = 0; i < numReadings; i++) {
    int reading = analogRead(FEEDBACK_PIN);
    
    // A valid reading must be strictly within the potentiometer bounds
    if (reading >= raw_extend && reading <= raw_retract) {
      sum += reading;
      validCount++;
    }
    
    delayMicroseconds(50);
  }

  int calculatedADC;

  // If we collected at least one valid reading, average them
  if (validCount > 0) {
    calculatedADC = sum / validCount;
  } else {
    // Fallback if all readings were somehow out of bounds (retains previous or defaults to extend)
    calculatedADC = (raw_extend + raw_retract)/2; // centre
  }

  // Apply your boundary corrections
  if (calculatedADC > raw_retract) { 
    calculatedADC = raw_retract - 2; 
  }
  if (calculatedADC < raw_extend)  { 
    calculatedADC = raw_extend + 2; 
  }

  return calculatedADC;
}
/// ============================================================================
// GENERAL POSITIONING FUNCTION (Noise-Resilient & Direction-Locked)
// ============================================================================
void position_the_actuator(int targetADC) {
  // === VARIABLE DECLARATIONS ===
  unsigned long startTime = millis();
  int stableCount = 0;
  bool lowSpeedMode = false; 
  int currentADC = 0; 
  int sum = 0; // Note: sum isn't strictly needed here since getSmoothedADC handles it locally, but kept if used elsewhere

  // Constrain target within safe potentiometer bounds
  if (targetADC < raw_extend)  targetADC = raw_extend + 2;
  if (targetADC > raw_retract) targetADC = raw_retract - 2;

  // Give power rails and analog reference time to stabilize on boot
  delay(300);

  // Flush out any potential ghost charge on the ADC pin by reading it once and throwing it away
  analogRead(FEEDBACK_PIN);

  while (true) {
    // Check timeout flags based on startTime
    if (millis() - startTime > 2000 && !lowSpeedMode) {
      lowSpeedMode = true; 
    }
    if (millis() - startTime > 6000) {
      break; 
    }

    // Average readings to reduce noise on the feedback pin
    currentADC = getSmoothedADC(10);
 
    // Check stability counts (software debounce for reaching target)
    if (abs(currentADC - targetADC) <= 5) {
      stableCount++;
      if (stableCount >= 5) break; 
    } else {
      stableCount = 0; 
    }

    // Set PWM speed based on lowSpeedMode flag
    int currentPWM = lowSpeedMode ? 120 : 180; 

    // Target proximity stop check
    if (abs(currentADC - targetADC) <= 2) {
      motorStop();
      return;
    }

    // Determine direction of movement freshly on every loop iteration
    bool adjustingExtend = (currentADC > targetADC);

    if (adjustingExtend) {
      extendMotor(currentPWM);
    } 
    else {
      retractMotor(currentPWM);
    }
    
    // Safety margin to prevent potentiometer rail saturation lockouts
    if (currentADC <= (raw_extend - 10) || currentADC >= (raw_retract + 10)) {
      motorStop();
      break;
    }
  }
  
  // Ensure the motor stops when the loop exits
  motorStop();
}
// ============================================================================
// SETUP
// ============================================================================
void setup() {
  // Give the IMU hardware time to fully boot up and stabilize after power turn on
  delay(1500);

  pinMode(RETX_CTRL, OUTPUT); // Direction control for RS485 chip (LOW=listen HIGH=send)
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

  lcd.clear();
  lcd.setCursor(0,0);
  lcd.print("Centering actuator");
  
  // Clean, single-line call to center at 850
  position_the_actuator(centerADC);
  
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
  delayMicroseconds(100);

  frameReady = captureModbusFrame();
  delayMicroseconds(100);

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
  delayMicroseconds(100);

  Serial1.write(request, 8);
  Serial1.flush();
  delayMicroseconds(100);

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
  // --- Read Buttons First ---
  uint8_t b = readButtons();
  const char* label = decodeButton(b);

  // If the R_R button is pressed, capture the integer part of yaw
  if (strcmp(label, "R_R") == 0) {
    desiredMheading = (int)yaw; 
  }

// --- Manual Actuator Control via Y_L and Y_R ---
// --- No dependency on pos (readPositionAlt())
if (strcmp(label, "Y_R") == 0) {
    int startADC = analogRead(FEEDBACK_PIN);
    int targetADC = startADC - extension_delta;
    
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("Extending Y_R...");
    lcd.setCursor(0, 1);
    lcd.print("Target: "); lcd.print(targetADC);
    delay(200);

    position_the_actuator(targetADC);
  }
  else if (strcmp(label, "Y_L") == 0) {
    int startADC = analogRead(FEEDBACK_PIN);
    int targetADC = startADC + extension_delta;
    
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("Retracting Y_L...");
    lcd.setCursor(0, 1);
    lcd.print("Target: "); lcd.print(targetADC);
    delay(200);

    position_the_actuator(targetADC);
  }
  // Bearing (magnetic) - Columns 0 to 14
  lcd.setCursor(0,0);
  lcd.print("BRG: ");
  lcd.print(yaw,1);
  lcd.print(" degM "); // Trailing spaces to clear ghost text

  // Desired Heading - Columns 15 to 19 (Top Right)
  // Displays as e.g. " >245" or similar format
  lcd.setCursor(15,0);
  lcd.print(">");
  if (desiredMheading < 100) lcd.print("0");
  if (desiredMheading < 10)  lcd.print("0");
  lcd.print(desiredMheading);

  // ROT - Row 1
  lcd.setCursor(0,1);
  lcd.print("ROT: ");
  lcd.print(gyroZ,1);
  lcd.print(" deg/s   ");

  // Moved Button Label to Row 1, Column 16
  lcd.setCursor(16,1);
  lcd.print(label);
  lcd.print("   ");

  // Heel - Row 2
  lcd.setCursor(0,2);
  lcd.print("HEEL: ");
  lcd.print(roll,1);
  lcd.print(" deg     ");

  // Trim - Row 3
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