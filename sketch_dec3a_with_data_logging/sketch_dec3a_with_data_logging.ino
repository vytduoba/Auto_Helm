#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <math.h>

LiquidCrystal_I2C lcd(0x27, 20, 4);

// ============================================================================
// IMU (WT901C-485 Modbus)
// ============================================================================
const byte SLAVE_ADDR = 0x50;
const byte FUNC_READ  = 0x03;

const uint16_t START_REG = 0x0034;
const uint16_t REG_COUNT = 0x000C;

#define RETX_CTRL 30 // Data direction control for RS485 chip (LOW=listen, HIGH=send)

byte modbusFrame[29];
bool frameReady = false;

// Decoded IMU values
float roll = 0.0, pitch = 0.0, yaw = 0.0;
float gyroZ = 0.0;

// ============================================================================
// OPENLOG DATA LOGGER (Serial2: TX2 = Pin 16, RX2 = Pin 17)
// ============================================================================
const unsigned long LOG_INTERVAL_MS = 1000; // Log CSV telemetry at 1 Hz
float lastHeadingError = 0.0;               // Latest shortest-path heading error (deg)
float lastCommandedDeg = 0.0;               // Latest PID rudder command (deg)

// ============================================================================
// AUTOPILOT & PID STEERING CONFIGURATION
// ============================================================================
bool autoMode = false;          // false = STANDBY, true = AUTO
bool stbyParamMode = false;     // true = STBY_PARAM / PARAM_EDIT active
bool paramEditMode = false;     // false = moving '*' cursor, true = editing selected param
int selectedParamRow = 0;       // 0 = Ki, 1 = Kd, 2 = Kp, 3 = HDB
int desiredMheading = 0;        // Target magnetic heading (0 - 359 deg)

// Power-up default PID & deadband values (used for 10% step increments)
const float DEFAULT_KP = 1.5;
const float DEFAULT_KI = 0.05;
const float DEFAULT_KD = 0.4;
const float DEFAULT_HEADING_DEADBAND = 2.5;

// Active PID Gains & Deadband (Start conservative for dock/sea trials)
float Kp = DEFAULT_KP;                       // Proportional gain (deg rudder per deg heading error)
float Ki = DEFAULT_KI;                       // Integral learning rate (deg/sec per deg error)
float Kd = DEFAULT_KD;                       // Rate-of-turn damping (deg rudder per deg/s gyroZ)
float HEADING_DEADBAND = DEFAULT_HEADING_DEADBAND; // Ignore wave yaw jitter within +/- deg

const float MAX_BIAS_DEG       = 15.0; // Anti-windup cap on learned weather-helm trim
const float MAX_CORRECTION_DEG = 25.0; // Cap commanded rudder angle to prevent rail slam
float learnedBias = 0.0;               // Persistent trim offset (in degrees)

// ============================================================================
// BUTTON INFO MENU STATE (20x4 LCD, 2 pages of 4 lines)
// ============================================================================
const int BTN_MENU_LINES = 8;
const int BTN_MENU_PAGES = 2;

const char* const btnInfoMenu[BTN_MENU_LINES] = {
  "1_1 Standby/Btn Info",
  "1_2 AUTO+Set+B=0    ",
  "2_1 Port/Left 1 deg ",
  "2_2 Stbd/Right 1 deg",
  "3_1 Port/Left 10 deg",
  "3_2 Stbd/Right 10deg",
  "4_1 Reset screen    ",
  "4_2 (Stdby) 0 rudder"
};

bool showBtnInfoPage = false;
int btnInfoPage = 0; // 0 = lines 0..3, 1 = lines 4..7

// ============================================================================
// ACTUATOR FEEDBACK & DEGREE-TO-ADC CALIBRATION
// ============================================================================
const int   raw_retract    = 983;   // Fully retracted raw ADC (~4.85V)
const int   raw_extend     = 736;   // Fully extended raw ADC (~3.59V)
const int   raw_center     = 850;   // Midships / neutral rudder ADC value

// Current ADC span = 983 - 736 = 247 counts (~114 counts active rudder travel)
const int   END_BUFFER_ADC         = 15; // Keeps target ~4.3 deg clear of electrical limits
const int   MANUAL_JOG_BUFFER_ADC  = 25; // Extra margin so Standby jog stops before safe edge

const int   SAFE_MIN_ADC   = raw_extend + END_BUFFER_ADC;        // 751
const int   SAFE_MAX_ADC   = raw_retract - END_BUFFER_ADC;       // 968
const int   JOG_MIN_ADC    = raw_extend + MANUAL_JOG_BUFFER_ADC; // 761
const int   JOG_MAX_ADC    = raw_retract - MANUAL_JOG_BUFFER_ADC; // 958

const float ADC_PER_DEGREE = 3.5;   // ~114 ADC units / ~32 deg max rudder throw
// Set to -1 if extending (lower ADC) steers Starboard; +1 if retracting steers Starboard
const int   STEER_DIR      = -1;
const int   GYRO_Z_DIR     = -1;

int extension_delta      = 10;      // Manual jog step in ADC units
int ADC_smoothing_count  = 5;       // Average over this many valid samples

// Non-blocking actuator target state
int  targetActuatorADC   = raw_center;
int  lastValidADC        = raw_center;
bool actuatorMoving      = false;
int  moveDirection       = 0;       // -1 = extending, +1 = retracting, 0 = stopped

// ============================================================================
// BUTTONS (74HC165 via inverted Q7_bar)
// ============================================================================
#define PIN_PL  22
#define PIN_CP  23
#define PIN_Q7  24

const uint8_t MASK_1_1 = 0b00000001;
const uint8_t MASK_2_1 = 0b00000010;
const uint8_t MASK_3_1 = 0b00000100;
const uint8_t MASK_4_1 = 0b00001000;
const uint8_t MASK_4_2 = 0b00010000;
const uint8_t MASK_3_2 = 0b00100000;
const uint8_t MASK_1_2 = 0b10000000;
const uint8_t MASK_4_1_AND_4_2 = MASK_4_1 | MASK_4_2;

// ============================================================================
// ACTUATOR + MOTOR DRIVER (IBT-2)
// ============================================================================
const int FEEDBACK_PIN = A10;
const int RPWM         = 44;
const int LPWM         = 45;

// ============================================================================
// PARAMETER MENU HELPERS (STBY_PARAM & PARAM_EDIT)
// ============================================================================
float getDefaultForRow(int row) {
  switch (row) {
    case 0:  return DEFAULT_KI;
    case 1:  return DEFAULT_KD;
    case 2:  return DEFAULT_KP;
    case 3:  return DEFAULT_HEADING_DEADBAND;
    default: return 0.0f;
  }
}

float* getParamPointerForRow(int row) {
  switch (row) {
    case 0:  return &Ki;
    case 1:  return &Kd;
    case 2:  return &Kp;
    case 3:  return &HEADING_DEADBAND;
    default: return nullptr;
  }
}

void adjustSelectedParam(int direction) {
  // direction: +1 = increase by 10% of default, -1 = decrease by 10% of default
  float* paramPtr = getParamPointerForRow(selectedParamRow);
  if (paramPtr == nullptr) return;

  float step = 0.10f * getDefaultForRow(selectedParamRow);
  float updated = *paramPtr + (direction * step);
  if (updated < 0.0f) {
    updated = 0.0f;
  }
  *paramPtr = updated;
}

void exitParamModes() {
  stbyParamMode = false;
  paramEditMode = false;
  selectedParamRow = 0;
}

// ============================================================================
// ACTUATOR FEEDBACK & NON-BLOCKING MOTOR CONTROL
// ============================================================================
int getSmoothedADC(int numReadings) {
  long sum = 0;
  int validCount = 0;

  for (int i = 0; i < numReadings; i++) {
    int reading = analogRead(FEEDBACK_PIN);
    if (reading >= raw_extend && reading <= raw_retract) {
      sum += reading;
      validCount++;
    }
    delayMicroseconds(50);
  }

  if (validCount > 0) {
    int calculatedADC = sum / validCount;
    calculatedADC = constrain(calculatedADC, raw_extend, raw_retract);
    lastValidADC = calculatedADC;
    return calculatedADC;
  }

  // Avoid inventing an end-of-travel reading when samples are out of range
  return lastValidADC;
}

void motorStop() {
  analogWrite(RPWM, 0);
  analogWrite(LPWM, 0);
  actuatorMoving = false;
  moveDirection = 0;
}

// Sets a new target ADC position clamped inside the safe travel buffer
void setActuatorTarget(int newTargetADC) {
  targetActuatorADC = constrain(newTargetADC, SAFE_MIN_ADC, SAFE_MAX_ADC);
}

// Sets manual jog target in Standby with extra margin inside the safe buffer
void setManualJogTarget(int newTargetADC) {
  targetActuatorADC = constrain(newTargetADC, JOG_MIN_ADC, JOG_MAX_ADC);
}

// Called every loop() iteration to drive the motor smoothly to targetActuatorADC
void updateActuatorNonBlocking() {
  int currentADC = getSmoothedADC(ADC_smoothing_count);
  int clampedTarget = constrain(targetActuatorADC, SAFE_MIN_ADC, SAFE_MAX_ADC);
  targetActuatorADC = clampedTarget;

  int diff = clampedTarget - currentADC;

  // Stop inside +/- 2 ADC deadband to prevent hunting/chatter
  if (abs(diff) <= 2) {
    if (actuatorMoving) {
      motorStop();
    }
    return;
  }

  // Hard limit protection (still allows movement away from a limit)
  if (currentADC <= raw_extend && diff < 0) {
    motorStop();
    return;
  }
  if (currentADC >= raw_retract && diff > 0) {
    motorStop();
    return;
  }

  // Proportional speed ramping near target (110 min PWM to overcome stiction, 200 max)
  int speed = constrain(abs(diff) * 8, 110, 200);

  if (diff < 0) {
    // Need ADC to decrease -> Extend
    if (moveDirection == 1) {
      motorStop();
      return;
    }
    analogWrite(LPWM, 0);
    analogWrite(RPWM, speed);
    actuatorMoving = true;
    moveDirection = -1;
  } else {
    // Need ADC to increase -> Retract
    if (moveDirection == -1) {
      motorStop();
      return;
    }
    analogWrite(RPWM, 0);
    analogWrite(LPWM, speed);
    actuatorMoving = true;
    moveDirection = 1;
  }
}

// Converts rudder correction in degrees into a clamped target ADC value
int correctionDegToADC(float correctionDeg) {
  float clampedDeg = constrain(correctionDeg, -MAX_CORRECTION_DEG, MAX_CORRECTION_DEG);
  int adcOffset = round(clampedDeg * ADC_PER_DEGREE * STEER_DIR);
  int targetADC = raw_center + adcOffset;
  return constrain(targetADC, SAFE_MIN_ADC, SAFE_MAX_ADC);
}

// ============================================================================
// CLOSED-LOOP AUTOPILOT CONTROLLER
// ============================================================================
void updateAutopilot() {
  static unsigned long lastPidTime = 0;
  unsigned long now = millis();

  // Run steering calculation at ~10 Hz (every 100 ms) for stable dt and motor life
  if (now - lastPidTime < 100) {
    return;
  }
  float dt = (now - lastPidTime) / 1000.0;
  if (dt > 0.5) dt = 0.1; // Guard against first-run or I2C recovery spikes
  lastPidTime = now;

  // 1. Shortest-path heading error in [-180, +180]
  // Positive error = boat is to port of desired heading -> needs starboard rudder
  float error = (float)desiredMheading - yaw;
  if (error > 180.0)  error -= 360.0;
  if (error < -180.0) error += 360.0;
  lastHeadingError = error;

  if (!autoMode) {
    lastCommandedDeg = 0.0;
    return;
  }

  // 2. Learning bias accumulator (compensates for persistent weather helm / leeway)
  if (abs(error) > 1.0) {
    learnedBias += error * Ki * dt;
    learnedBias = constrain(learnedBias, -MAX_BIAS_DEG, MAX_BIAS_DEG);
  }

  // 3. Proportional + Bias + Rate-of-Turn (gyroZ) damping
  float correction = 0.0;
  if (abs(error) > HEADING_DEADBAND) {
    // Note: Check sign of gyroZ on your mount; if boat swings starboard (+gyroZ),
    // damping opposes the swing (- Kd * gyroZ)
    correction = (error * Kp) + learnedBias - (gyroZ * Kd);
  } else {
    // Inside heading deadband: hold learned weather-helm trim and damp yaw rate
    correction = learnedBias - (gyroZ * Kd);
  }

  lastCommandedDeg = constrain(correction, -MAX_CORRECTION_DEG, MAX_CORRECTION_DEG);

  // 4. Convert degrees to ADC and update non-blocking actuator target
  int newTarget = correctionDegToADC(correction);
  setActuatorTarget(newTarget);
}

// ============================================================================
// OPENLOG CSV DATA LOGGING (Serial2 @ 1 Hz)
// ============================================================================
void initDataLogger() {
  Serial2.begin(9600); // Match OpenLog default baud rate (or update config.txt to match)
  // I only want headers before each AUTO run rather than once at bootup (e.g. in standby mode), so line below is commenetd out
  //Serial2.println(F("time_ms,mode,yaw_deg,target_hdg,err_deg,gyroZ_dps,roll_deg,pitch_deg,bias_deg,cmd_deg,adc_cur,adc_tgt,Kp,Ki,Kd,HDB"));
}

void logTelemetryCSV() {
  static unsigned long lastLogTime = 0;
  static bool wasAutoLogging = false;

  // Stop logging immediately when not in AUTO mode
  if (!autoMode) {
    wasAutoLogging = false;
    return;
  }

  unsigned long now = millis();

  // Write a fresh header block each time AUTO logging starts (optional, helpful for parsing runs)
  if (!wasAutoLogging) {
    Serial2.println();
    Serial2.println(F("--- NEW AUTO RUN ---"));
    Serial2.println(F("time_ms,mode,yaw_deg,target_hdg,err_deg,gyroZ_dps,roll_deg,pitch_deg,bias_deg,cmd_deg,adc_cur,adc_tgt,Kp,Ki,Kd,HDB"));
    wasAutoLogging = true;
    lastLogTime = now; // Log the first sample on the next 1000 ms tick (or remove this line to log immediately)
  }

  if (now - lastLogTime < LOG_INTERVAL_MS) {
    return;
  }
  lastLogTime = now;

  int currentADC = getSmoothedADC(ADC_smoothing_count);

  Serial2.print(now);
  Serial2.print(',');
  Serial2.print(F("AUTO"));
  Serial2.print(',');
  Serial2.print(yaw, 1);
  Serial2.print(',');
  Serial2.print(desiredMheading);
  Serial2.print(',');
  Serial2.print(lastHeadingError, 1);
  Serial2.print(',');
  Serial2.print(gyroZ, 2);
  Serial2.print(',');
  Serial2.print(roll, 1);
  Serial2.print(',');
  Serial2.print(pitch, 1);
  Serial2.print(',');
  Serial2.print(learnedBias, 2);
  Serial2.print(',');
  Serial2.print(lastCommandedDeg, 2);
  Serial2.print(',');
  Serial2.print(currentADC);
  Serial2.print(',');
  Serial2.print(targetActuatorADC);
  Serial2.print(',');
  Serial2.print(Kp, 2);
  Serial2.print(',');
  Serial2.print(Ki, 3);
  Serial2.print(',');
  Serial2.print(Kd, 2);
  Serial2.print(',');
  Serial2.println(HEADING_DEADBAND, 1);
}

// ============================================================================
// SETUP
// ============================================================================
void setup() {
  delay(1500); // Allow WT901C-485 IMU and OpenLog SD board to boot and stabilize

  pinMode(RETX_CTRL, OUTPUT);
  digitalWrite(RETX_CTRL, LOW);

  Serial1.begin(9600);
  initDataLogger();

  // LCD & I2C Freeze Protection
  lcd.init();
  lcd.backlight();
  Wire.setWireTimeout(3000, true); // 3ms timeout + auto-reset TWI on loose wire

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("System Startup...");

  // Buttons (74HC165)
  pinMode(PIN_PL, OUTPUT);
  pinMode(PIN_CP, OUTPUT);
  pinMode(PIN_Q7, INPUT);

  // Actuator + Motor Driver
  pinMode(RPWM, OUTPUT);
  pinMode(LPWM, OUTPUT);
  pinMode(FEEDBACK_PIN, INPUT);
  motorStop();

  lastValidADC = getSmoothedADC(ADC_smoothing_count);

  // Non-blocking startup centering (with 4-second safety timeout)
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Centering rudder...");
  setActuatorTarget(raw_center);

  unsigned long centerStart = millis();
  while (millis() - centerStart < 4000) {
    updateActuatorNonBlocking();
    if (!actuatorMoving && abs(getSmoothedADC(ADC_smoothing_count) - raw_center) <= 2) {
      break;
    }
    delay(10);
  }
  motorStop();

  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Ready (STANDBY)");
  delay(800);
  lcd.clear();
}

// ============================================================================
// MAIN LOOP (Completely Non-Blocking)
// ============================================================================
void loop() {
  // 1. Poll IMU over Modbus
  sendModbusRequest();
  delayMicroseconds(100);
  frameReady = captureModbusFrame();
  if (frameReady) {
    decodeFrame();
  }

  // 2. Check buttons & handle mode / manual commands
  handleButtons();

  // 3. Compute autopilot steering correction (if in AUTO mode)
  updateAutopilot();

  // 4. Drive actuator toward targetActuatorADC in small non-blocking slices
  updateActuatorNonBlocking();

  // 5. Refresh HUD display (throttled so I2C doesn't bottleneck loop speed)
  updateLCD();

  // 6. Stream CSV telemetry to OpenLog on Serial2 at 1 Hz
  logTelemetryCSV();
}

// ============================================================================
// BUTTON HANDLING
// ============================================================================
void actionPress1_1() {
  exitParamModes();
  learnedBias = 0.0;

  if (autoMode) {
    autoMode = false;
    // Disengaging to STANDBY immediately halts rudder movement
    setActuatorTarget(getSmoothedADC(ADC_smoothing_count));
    motorStop();
    showBtnInfoPage = true;
    btnInfoPage = 0;
  } else if (!showBtnInfoPage) {
    showBtnInfoPage = true;
    btnInfoPage = 0;
  } else {
    btnInfoPage = (btnInfoPage + 1) % BTN_MENU_PAGES;
  }
  lcd.clear();
}

void actionPress1_2() {
  exitParamModes();
  autoMode = true;
  showBtnInfoPage = false;
  desiredMheading = (int)round(yaw) % 360;
  learnedBias = 0.0;
  lcd.clear();
}

void enterStbyParamMode() {
  if (!autoMode && !stbyParamMode) {
    stbyParamMode = true;
    paramEditMode = false;
    selectedParamRow = 0;
    showBtnInfoPage = false;
    lcd.clear();
  }
}

void handleButtons() {
  uint8_t b = readButtons();
  unsigned long now = millis();

  if (autoMode) {
    exitParamModes();
  }

  static unsigned long lastActionTime = 0;
  static bool comboWindowActive = false;
  static unsigned long comboWindowStart = 0;
  static uint8_t pendingFourMask = 0;
  static uint8_t prevFourMask = 0;

  const unsigned long DEBOUNCE_MS = 250;
  const unsigned long COMBO_WINDOW_MS = 80;

  uint8_t currentFourMask = b & MASK_4_1_AND_4_2;

  // If currently in STBY_PARAM (or PARAM_EDIT):
  // - 1_1 or 1_2 exits back to Standby or AUTO
  // - In STBY_PARAM: 2_1 moves '*' up, 3_1 moves '*' down, 3_2 enters PARAM_EDIT
  // - In PARAM_EDIT: 2_1 increases by +10% of default, 3_1 decreases by -10% of default (>= 0)
  if (stbyParamMode) {
    if (now - lastActionTime >= DEBOUNCE_MS) {
      if (b & MASK_1_1) {
        lastActionTime = now;
        comboWindowActive = false;
        pendingFourMask = 0;
        actionPress1_1();
      } else if (b & MASK_1_2) {
        lastActionTime = now;
        comboWindowActive = false;
        pendingFourMask = 0;
        actionPress1_2();
      } else if (b & MASK_2_1) {
        lastActionTime = now;
        if (paramEditMode) {
          adjustSelectedParam(+1); // +10% of default value
        } else if (selectedParamRow > 0) {
          selectedParamRow--;      // Move '*' up one row
        }
      } else if (b & MASK_3_1) {
        lastActionTime = now;
        if (paramEditMode) {
          adjustSelectedParam(-1); // -10% of default value (min 0.0)
        } else if (selectedParamRow < 3) {
          selectedParamRow++;      // Move '*' down one row
        }
      } else if (!paramEditMode && (b & MASK_3_2)) {
        lastActionTime = now;
        paramEditMode = true;      // Enter PARAM_EDIT on the row where '*' is located
      }
    }
    prevFourMask = currentFourMask;
    return;
  }

  // 1. Check active chord grace window for 4_1 and 4_2
  if (comboWindowActive) {
    if (currentFourMask == MASK_4_1_AND_4_2) {
      comboWindowActive = false;
      pendingFourMask = 0;
      lastActionTime = now;
      prevFourMask = currentFourMask;
      enterStbyParamMode();
      return;
    }

    // If the single button was released before the window ended, fire it immediately
    if (currentFourMask == 0 || (now - comboWindowStart >= COMBO_WINDOW_MS)) {
      comboWindowActive = false;
      uint8_t firedMask = pendingFourMask;
      pendingFourMask = 0;
      lastActionTime = now;
      prevFourMask = currentFourMask;

      if (firedMask == MASK_4_1) {
        lcd.init();
        lcd.backlight();
      } else if (firedMask == MASK_4_2 && !autoMode) {
        setActuatorTarget(raw_center);
      }
      return;
    }

    prevFourMask = currentFourMask;
    return;
  }

  // Global debounce after a committed action
  if (now - lastActionTime < DEBOUNCE_MS) {
    prevFourMask = currentFourMask;
    return;
  }

  // 2. Detect new press of 4_1 and/or 4_2 (ignore release transitions from combo)
  uint8_t newlyPressedFour = currentFourMask & ~prevFourMask;
  if (newlyPressedFour != 0) {
    if (currentFourMask == MASK_4_1_AND_4_2) {
      lastActionTime = now;
      prevFourMask = currentFourMask;
      enterStbyParamMode();
      return;
    } else {
      comboWindowActive = true;
      comboWindowStart = now;
      pendingFourMask = newlyPressedFour;
      prevFourMask = currentFourMask;
      return;
    }
  }
  prevFourMask = currentFourMask;

  // 3. All other single buttons
  const char* label = decodeButton(b);
  if (strcmp(label, "NONE") == 0) {
    return;
  }

  lastActionTime = now;

  if (strcmp(label, "1_1") == 0) {
    actionPress1_1();
  }
  else if (strcmp(label, "1_2") == 0) {
    actionPress1_2();
  }
  // 2_2: Extend actuator (STBY, stops before safe edge) OR +1 deg Starboard trim (AUTO)
  else if (strcmp(label, "2_2") == 0) {
    if (autoMode) {
      desiredMheading = (desiredMheading + 1) % 360;
    } else {
      int currentADC = getSmoothedADC(ADC_smoothing_count);
      setManualJogTarget(currentADC - extension_delta);
    }
  }
  // 2_1: Retract actuator (STBY, stops before safe edge) OR -1 deg Port trim (AUTO)
  else if (strcmp(label, "2_1") == 0) {
    if (autoMode) {
      desiredMheading = (desiredMheading + 359) % 360; // -1 deg with wrap
    } else {
      int currentADC = getSmoothedADC(ADC_smoothing_count);
      setManualJogTarget(currentADC + extension_delta);
    }
  }
  // 3_2: +10 deg Starboard course change (AUTO)
  else if (strcmp(label, "3_2") == 0 && autoMode) {
    desiredMheading = (desiredMheading + 10) % 360;
    learnedBias = 0.0;
  }
  // 3_1: -10 deg Port course change (AUTO)
  else if (strcmp(label, "3_1") == 0 && autoMode) {
    desiredMheading = (desiredMheading + 350) % 360; // -10 deg with wrap
    learnedBias = 0.0;
  }
}

// ============================================================================
// LCD UPDATE (Throttled to 5 Hz + I2C Timeout Auto-Recovery)
// ============================================================================
void printPaddedLine(int row, const char* text) {
  lcd.setCursor(0, row);
  int len = strlen(text);
  for (int col = 0; col < 20; col++) {
    if (col < len) {
      lcd.print(text[col]);
    } else {
      lcd.print(' ');
    }
  }
}

void formatParamLine(char* outBuf, size_t bufSize, int row, const char* label, float value, int decimals) {
  char valStr[10];
  dtostrf(value, 1, decimals, valStr);

  // Prefix shows '*' on the active row, and '[E]' on that row while in PARAM_EDIT
  if (selectedParamRow == row) {
    if (paramEditMode) {
      snprintf(outBuf, bufSize, "*[E]%s: %s", label, valStr);
    } else {
      snprintf(outBuf, bufSize, "* %s: %s", label, valStr);
    }
  } else {
    snprintf(outBuf, bufSize, "  %s: %s", label, valStr);
  }
}

void updateLCD() {
  static unsigned long lastLcdUpdate = 0;
  if (millis() - lastLcdUpdate < 200) {
    return; // Updating LCD 5 times/sec keeps loop() fast and responsive
  }
  lastLcdUpdate = millis();

  // Auto-recover if a loose DuPont wire caused an I2C bus timeout
  if (Wire.getWireTimeoutFlag()) {
    Wire.clearWireTimeoutFlag();
    lcd.init();
    lcd.backlight();
  }

  // Sticky STBY_PARAM / PARAM_EDIT display mode (stays visible until 1_1 or 1_2 is pressed)
  if (!autoMode && stbyParamMode) {
    char lineBuf[21];

    formatParamLine(lineBuf, sizeof(lineBuf), 0, "Ki", Ki, 3);
    printPaddedLine(0, lineBuf);

    formatParamLine(lineBuf, sizeof(lineBuf), 1, "Kd", Kd, 2);
    printPaddedLine(1, lineBuf);

    formatParamLine(lineBuf, sizeof(lineBuf), 2, "Kp", Kp, 2);
    printPaddedLine(2, lineBuf);

    formatParamLine(lineBuf, sizeof(lineBuf), 3, "HDB", HEADING_DEADBAND, 1);
    printPaddedLine(3, lineBuf);
    return;
  }

  // Standby button-reference page mode (4 lines at a time)
  if (!autoMode && showBtnInfoPage) {
    int startLine = btnInfoPage * 4;
    for (int row = 0; row < 4; row++) {
      lcd.setCursor(0, row);
      lcd.print(btnInfoMenu[startLine + row]);
    }
    return;
  }

  // Row 0: Magnetic Bearing & Target Heading
  lcd.setCursor(0, 0);
  lcd.print("BRG:");
  if (yaw < 100.0) lcd.print("0");
  if (yaw < 10.0)  lcd.print("0");
  lcd.print(yaw, 1);
  lcd.print((char)223); // Degree symbol
  lcd.print(" ");

  lcd.setCursor(11, 0);
  lcd.print(autoMode ? "AUTO>" : "STBY>");
  if (desiredMheading < 100) lcd.print("0");
  if (desiredMheading < 10)  lcd.print("0");
  lcd.print(desiredMheading);

  // Row 1: Rate of Turn & Learned Bias
  lcd.setCursor(0, 1);
  lcd.print("ROT:");    // ROT: (Rate of Turn): Shows gyroZ (in degrees per second, °/s)
  lcd.print(gyroZ, 1);
  lcd.print(" B:");
  lcd.print(learnedBias, 1);
  lcd.print("    ");

  // Row 2: Heel & Trim
  lcd.setCursor(0, 2);
  lcd.print("H:");       // H: (Heel): Shows roll (in degrees, °)
  lcd.print(roll, 1);
  lcd.print(" T:");      // T: (Trim): Shows pitch (in degrees, °)
  lcd.print(pitch, 1);
  lcd.print("      ");

  // Row 3: Current ADC vs Target ADC
  int rawVal = getSmoothedADC(ADC_smoothing_count);
  lcd.setCursor(0, 3);
  lcd.print("ADC:");
  lcd.print(rawVal);
  lcd.print("->");
  lcd.print(targetActuatorADC);
  lcd.print("    ");
}

// ============================================================================
// MODBUS REQUEST & CAPTURE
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

  // Deviation correction
  if (yaw < 0) {
    yaw = yaw + 7.0 * sin(-PI * yaw / 180.0);
  } else if (yaw > 0) {
    yaw = yaw - 7.0 * sin(PI * yaw / 180.0);
  }

  // Convert to 0-360 clockwise magnetic north
  if (yaw < 0) {
    yaw = -yaw;
  } else if (yaw > 0) {
    yaw = 360.0 - yaw;
  }

  //gyroZ = rawGyroZ / 32768.0 * 2000.0;
  gyroZ = GYRO_Z_DIR * (rawGyroZ / 32768.0f) * 2000.0f;
}

// ============================================================================
// CRC & 74HC165 BUTTONS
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
  if (b == 0x00) return "NONE";
  if (b & 0b00000001) return "1_1"; // R_L
  if (b & 0b00000010) return "2_1"; // Y_L
  if (b & 0b00000100) return "3_1"; // G_L
  if (b & 0b00001000) return "4_1"; // B_L
  if (b & 0b00010000) return "4_2"; // B_R
  if (b & 0b00100000) return "3_2"; // G_R
  if (b & 0b01000000) return "2_2"; // Y_R
  if (b & 0b10000000) return "1_2"; // R_R
  return "NONE";
}
/*
Here is a clear, plain-text set of operating and parameter-tuning instructions based on your autohelm code.

# ====================================================================
# These instructions should be retained (or updated) but not deleted.
AUTOHELM OPERATING & PARAMETER TUNING INSTRUCTIONS

1. STARTUP & POWER-UP

* Power on the system and wait ~1.5 seconds while the WT901C-485 IMU and OpenLog SD board boot and stabilize.
* On startup, `Serial2` (9600 baud, TX2 Pin 16 -> OpenLog RXI) writes the CSV column header line to the OpenLog SD card.
* The 20x4 LCD displays "System Startup...", followed by "Centering rudder..." as the actuator moves toward the center position (850 ADC, up to a 4-second timeout).
* When finished, the LCD shows "Ready (STANDBY)" briefly before switching to the normal live telemetry display.

2. NORMAL DISPLAY READOUTS (STANDBY & AUTO)

* Row 0: Current magnetic bearing (`BRG:`) in degrees with degree symbol, plus current mode and target heading (`STBY>` or `AUTO>` followed by 3 digits `000`–`359`).
* Row 1: Rate of turn (`ROT:` in deg/s) and learned weather-helm trim (`B:` in degrees).
* Row 2: Heel (`H:`, roll in degrees) and trim (`T:`, pitch in degrees).
* Row 3: Live smoothed feedback reading vs. target ADC (`ADC:current->target`).

3. OPERATING IN STANDBY MODE (`STBY>`)

* Autopilot steering is off; the actuator only moves for manual commands or centering.
* Button `1_1`: Opens the 2-page Button Info reference screen (4 lines per page). Pressing `1_1` again cycles between page 1 and page 2.
* Button `1_2`: Engages `AUTO` mode, locks `desiredMheading` to the current rounded heading (`yaw`), and resets `learnedBias` to `0.0`.
* Button `2_1`: Manual jog in one direction (`currentADC + extension_delta`), clamped within safe jog limits (`JOG_MIN_ADC` to `JOG_MAX_ADC`).
* Button `2_2`: Manual jog in the opposite direction (`currentADC - extension_delta`), clamped within safe jog limits.
* Button `4_1` (single press): Re-initializes the LCD (`lcd.init(); lcd.backlight();`).
* Button `4_2` (single press): Commands the actuator back to `raw_center` (850 ADC) within safe travel limits.
* Buttons `4_1` + `4_2` (pressed together): Enters `STBY_PARAM` mode (with an 80 ms combo detection window).

4. OPERATING IN AUTO MODE (`AUTO>`)

* The closed-loop controller runs every 100 ms (10 Hz), computing shortest-path heading error, accumulating `learnedBias` when error is greater than 1.0 deg (capped at +/- 15.0 deg), and applying `Kp`, `Ki`, `Kd` (with `gyroZ`), and `HEADING_DEADBAND` (+/- deg deadband, +/- 25.0 deg max rudder correction).
* Button `1_1`: Disengages back to `STANDBY`, halts rudder movement at the current ADC position, clears `learnedBias` to `0.0`, and opens the Button Info screen.
* Button `1_2`: Re-locks `desiredMheading` to the current heading (`yaw`) and resets `learnedBias` to `0.0`.
* Button `2_1`: Decreases `desiredMheading` by 1 deg (wraps `359`).
* Button `2_2`: Increases `desiredMheading` by 1 deg (wraps `0`).
* Button `3_1`: Decreases `desiredMheading` by 10 deg (wraps `350`) and resets `learnedBias` to `0.0`.
* Button `3_2`: Increases `desiredMheading` by 10 deg (wraps `0`) and resets `learnedBias` to `0.0`.

5. NAVIGATING & CHANGING PARAMETERS (`STBY_PARAM` & `PARAM_EDIT`)

* Entering `STBY_PARAM`: Press `4_1` and `4_2` together while in `STANDBY`. The LCD displays 4 rows with an asterisk `*` starting on Row 0:
* Row 0: `Ki` (power-up default `0.05`)
* Row 1: `Kd` (power-up default `0.4`)
* Row 2: `Kp` (power-up default `1.5`)
* Row 3: `HDB` / `HEADING_DEADBAND` (power-up default `2.5`)


* Moving the cursor (`*`) in `STBY_PARAM` (before entering edit mode):
* Button `2_1`: Moves `*` UP one row (stops at Row 0).
* Button `3_1`: Moves `*` DOWN one row (stops at Row 3).


* Entering `PARAM_EDIT` mode:
* Button `3_2`: Locks onto the parameter row where `*` is currently positioned and puts that parameter into `PARAM_EDIT` mode (shown on the LCD with `*[E]` on the active row).


* Adjusting the value in `PARAM_EDIT` mode:
* Button `2_1`: INCREASES the selected parameter by 10% of its power-up default value (`0.10 * default`).
* Button `3_1`: DECREASES the selected parameter by 10% of its power-up default value (`0.10 * default`), clamped at `0.0` so it never becomes negative.


* Exiting `STBY_PARAM` or `PARAM_EDIT`:
* Button `1_1`: Exits back to normal `STANDBY` mode and clears parameter/edit state.
* Button `1_2`: Exits directly into `AUTO` mode at the current heading (`yaw`) and clears parameter/edit state.

6. OPENLOG CSV DATA LOGGING (`Serial2`)

* Streams CSV telemetry at 1000 ms (1 Hz) to OpenLog on `Serial2` (`TX2` Pin 16 -> OpenLog `RXI`, `VCC` -> 5V/3.3V, `GND` -> GND) at 9600 baud ONLY while in `AUTO` mode.
* Does not log while in `STANDBY` (and stops immediately when switching back to `STANDBY`).
* Each time `AUTO` mode starts, writes a blank line, `--- NEW AUTO RUN ---`, and the column header (`time_ms,mode,yaw_deg,target_hdg,err_deg,gyroZ_dps,roll_deg,pitch_deg,bias_deg,cmd_deg,adc_cur,adc_tgt,Kp,Ki,Kd,HDB`), then logs one data row every 1 second.
* Each power-up creates a new `LOGxxxxx.TXT` file on the FAT32 microSD card; rename or import as `.csv` for analysis.

7. QUICK SAFETY & RECOVERY NOTES

* Button actions use a 250 ms debounce interval; press and release cleanly for each step.
* Parameter changes made in `STBY_PARAM` / `PARAM_EDIT` are live in memory for the current session and reset to their power-up defaults if the Arduino restarts.
* If an I2C glitch sets the Wire timeout flag, `updateLCD()` automatically clears the flag and re-initializes the LCD.
*/
