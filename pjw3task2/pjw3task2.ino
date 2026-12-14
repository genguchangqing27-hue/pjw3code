/*
 * Task 2: Orientation sensing (MPU-6050) with ramp navigation & LCD display.
 *
 * Wiring: A1 -> IN4, A2 -> IN3, A3 -> IN2, D3 -> IN1.
 * MPU-6050: SDA -> A4, SCL -> A5, VCC -> 5V, GND -> GND.
 * SELECT on the LCD shield starts/stops a run. RIGHT toggles display pages.
 */
#include <Arduino.h>
#include <LiquidCrystal.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <Wire.h>

// LCD keypad shield pins are RS, E, D4, D5, D6 and D7, in that order.
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// The three IR signals are digital. The keypad is an analogue resistor ladder.
const byte LEFT_IR   = 2;
const byte CENTER_IR = 13;
const byte RIGHT_IR  = 12;
const byte KEY_PIN   = A0;

// Reuse the old left-wheel fit on both sides. Full drive is equivalent to
// PWM 255 for the estimate only. The motor pins still use digital switching.
const float OLD_LEFT_MM_PER_PWM_SEC = 2.58881f;
const float FULL_DRIVE_MM_PER_MS = OLD_LEFT_MM_PER_PWM_SEC * 255.0f / 1000.0f;

// Channel A drives OUT1/OUT2. Channel B drives OUT3/OUT4.
// Each pair is ordered so the first input was high in the tested forward setup.
const byte CHANNEL_A_INPUT1 = A3;
const byte CHANNEL_A_INPUT2 = 3;
const byte CHANNEL_B_INPUT1 = A1;
const byte CHANNEL_B_INPUT2 = A2;

// This build assigns OUT3/OUT4 to the left wheels. Confirm with wheels lifted.
const bool LEFT_IS_CHANNEL_B = true;

// Convert each probe's raw level separately. The centre probe has opposite polarity.
const byte LEFT_BLACK_LEVEL   = LOW;
const byte CENTER_BLACK_LEVEL = HIGH;
const byte RIGHT_BLACK_LEVEL  = HIGH;

// Flip the relevant setting if a wheel group drives backwards when commanded forward.
const bool LEFT_FORWARD_HIGH  = true;
const bool RIGHT_FORWARD_HIGH = true;

// Motor states are direction commands, with zero applying dynamic braking.
const int FORWARD = 1;
const int BRAKE = 0;
const int REVERSE = -1;

// Poll sensors and update the motion separately from the slower LCD refresh.
const unsigned long CONTROL_MS = 5;
const unsigned long LCD_MS = 100;
const unsigned long BUTTON_DEBOUNCE_MS = 35;

// Use a recent side detection to select a search direction when all probes go white.
const unsigned long DIRECTION_MEMORY_MS = 350;
// End a run if the line has not been reacquired after 10 seconds.
const unsigned long SEARCH_TIMEOUT_MS = 10000;
// Brake a motor for at least 40 ms before driving it in the opposite direction.
const unsigned long REVERSE_PAUSE_MS = 40;
// Only accept all-black readings after the run has been armed for finish detection.
const unsigned long FINISH_CONFIRM_MS = 15;
unsigned long FINISH_ARM_MS = 13000UL;

// With EN held high, equal input levels brake the motor. Setting both
// inputs low also provides the resting state used at startup.
struct Motor {
  byte firstInput;
  byte secondInput;
  bool forwardHigh;
  int lastDirection;
  int output;
  unsigned long stoppedAt;

  void begin() {
    digitalWrite(firstInput, LOW);
    digitalWrite(secondInput, LOW);
    pinMode(firstInput, OUTPUT);
    pinMode(secondInput, OUTPUT);
    stoppedAt = millis();
  }

  void brake(unsigned long now) {
    if (output == BRAKE) return;
    digitalWrite(firstInput, LOW);
    digitalWrite(secondInput, LOW);
    output = BRAKE;
    stoppedAt = now;
  }

  void drive(int direction, unsigned long now) {
    if (direction == BRAKE) {
      brake(now);
      return;
    }
    if (direction == output) return;

    // Keep the previous driven direction through a stop so quick reversals
    // still respect the braking interval.
    if (lastDirection != BRAKE && direction != lastDirection) {
      brake(now);
      if (now - stoppedAt < REVERSE_PAUSE_MS) return;
    }

    bool firstHigh = direction == FORWARD ? forwardHigh : !forwardHigh;
    digitalWrite(firstInput, firstHigh ? HIGH : LOW);
    digitalWrite(secondInput, firstHigh ? LOW : HIGH);
    lastDirection = direction;
    output = direction;
  }
};

Motor leftMotor = {
  LEFT_IS_CHANNEL_B ? CHANNEL_B_INPUT1 : CHANNEL_A_INPUT1,
  LEFT_IS_CHANNEL_B ? CHANNEL_B_INPUT2 : CHANNEL_A_INPUT2,
  LEFT_FORWARD_HIGH, BRAKE, BRAKE, 0
};
Motor rightMotor = {
  LEFT_IS_CHANNEL_B ? CHANNEL_A_INPUT1 : CHANNEL_B_INPUT1,
  LEFT_IS_CHANNEL_B ? CHANNEL_A_INPUT2 : CHANNEL_B_INPUT2,
  RIGHT_FORWARD_HIGH, BRAKE, BRAKE, 0
};

bool running = false;
bool finished = false;
bool lost = false;

bool leftBlack = false;
bool centerBlack = false;
bool rightBlack = false;

// Record where the line was last seen: -1 left, 1 right, 0 unknown.
int lastSide = 0;
unsigned long lastSideAt = 0;

// Latch the search direction and timeout once per line-loss episode.
bool searching = false;
int searchSide = 0;
unsigned long searchStartedAt = 0;

// A candidate lasts only while all three probes keep reading black.
bool finishCandidate = false;
unsigned long finishSince = 0;

const byte BUTTON_NONE   = 0;
const byte BUTTON_SELECT = 1;
const byte BUTTON_RIGHT  = 2;
const byte BUTTON_OTHER  = 3;

byte rawButton = BUTTON_NONE;
byte stableButton = BUTTON_NONE;
bool buttonsArmed = false;
unsigned long buttonChangedAt = 0;

bool statsPage = false;
unsigned long lastControlAt = 0;
unsigned long lastLcdAt = 0;

unsigned long elapsedMs = 0;
unsigned long lastMeasureAt = 0;
long leftDriveMs = 0;
long rightDriveMs = 0;

char previousLcdRows[2][17];

// ---- MPU6050 slope sensing (accelerometer pitch) ----
const byte MPU_ADDR = 0x68;
const unsigned long IMU_PERIOD_MS = 20;   // read at 50 Hz
const float SLOPE_ON_DEG  = 8.0f;         // above this = on a slope
const float SLOPE_OFF_DEG = 5.0f;         // below this = flat again
const float PITCH_SIGN = 1.0f;            // use -1.0f if nose-up reads negative

bool imuOk = false;
bool imuStrict = true;
float imuMag = 0;
bool onSlope = false;
float pitchDeg = 0;                       // smoothed pitch, + = nose up
float pitchOffset = 0;                    // mounting offset, found at power-up
unsigned long lastImuAt = 0;

int16_t readImuWord() {
  const int16_t hi = Wire.read();
  const int16_t lo = Wire.read();
  return (hi << 8) | lo;
}

// Returns false if the I2C read fails or the car is accelerating hard.
bool readAccelPitch(float &pitch) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);                       // ACCEL_XOUT_H
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, 6) != 6) return false;

  const float ax = readImuWord() / 16384.0f;   // +-2 g range
  const float ay = readImuWord() / 16384.0f;
  const float az = readImuWord() / 16384.0f;

  // Only trust the reading when the total is close to 1 g (not speeding up).
  const float mag2 = ax * ax + ay * ay + az * az;
  imuMag = sqrt(mag2);
  if (imuStrict && (mag2 < 0.72f || mag2 > 1.32f)) return false;

  pitch = PITCH_SIGN * atan2(ax, az) * 57.29578f;
  return true;
}

void initImu() {
  imuOk = false;
  Wire.begin();
#ifdef WIRE_HAS_TIMEOUT
  Wire.setWireTimeout(3000, true);        // do not hang if the bus glitches
#endif
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);                       // PWR_MGMT_1: wake up
  Wire.write(0x00);
  if (Wire.endTransmission() != 0) return;

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1A);                       // CONFIG: low-pass filter
  Wire.write(0x03);
  Wire.endTransmission();
  delay(100);

  // The car is still while zeroing, so accept every sample here.
  imuStrict = false;
  float sum = 0;
  byte good = 0;
  for (byte i = 0; i < 60; ++i) {
    float p;
    if (readAccelPitch(p)) {
      sum += p;
      ++good;
    }
    delay(10);
  }
  imuStrict = true;
  if (good < 20) return;

  pitchOffset = sum / good;
  pitchDeg = 0;
  imuOk = true;
}

void updateSlope(unsigned long now) {
  if (!imuOk || now - lastImuAt < IMU_PERIOD_MS) return;
  lastImuAt = now;

  float raw;
  if (!readAccelPitch(raw)) return;
  pitchDeg += 0.2f * ((raw - pitchOffset) - pitchDeg);   // smooth

  if (!onSlope && fabs(pitchDeg) > SLOPE_ON_DEG) {
    onSlope = true;
  } else if (onSlope && fabs(pitchDeg) < SLOPE_OFF_DEG) {
    onSlope = false;
  }
}

char dirChar(int direction) {
  if (direction == FORWARD) return 'F';
  if (direction == REVERSE) return 'R';
  return 'S';
}

// ---- Ramp sequence: stop on the slope, spin 360 degrees, then carry on ----
const unsigned long RAMP_SETTLE_MS = 600;    // climbing this long before stopping
const unsigned long RAMP_HOLD_MS   = 4000;   // stop time on the slope
const float SPIN_TARGET_DEG = 360.0f;
const float SPIN_EARLY_DEG  = 20.0f;         // brake early, the car coasts a little
const unsigned long SPIN_TIMEOUT_MS = 6000;  // give up on the spin after this

enum RampPhase { RAMP_ARMED, RAMP_HOLD, RAMP_SPIN, RAMP_DONE };
RampPhase rampPhase = RAMP_ARMED;
bool rampClimbing = false;
unsigned long rampSince = 0;     // start of the current phase
unsigned long rampHoldAt = 0;    // start of the whole stop-and-spin
float gyroBiasSum = 0;
unsigned int gyroBiasCount = 0;
float gyroBias = 0;              // deg/s, measured while the car is still
float spinYaw = 0;
const float RAMP_TOP_DEG = 3.0f;   // below this angle after a climb = top of the slope
float slopeSum = 0;                // sum of the angles measured while climbing
unsigned long slopeCount = 0;
float slopeAngle = 0;              // the measured slope angle, in degrees
bool slopeMeasured = false;        // degrees turned so far
unsigned long spinLastUs = 0;

// Gyro Z in deg/s. The range is set to +-500 deg/s (65.5 LSB per deg/s).
bool readGyroZ(float &dps) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x47);                       // GYRO_ZOUT_H
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, 2) != 2) return false;
  dps = readImuWord() / 65.5f;
  return true;
}

// Returns true while this sequence is driving the motors.
bool updateRamp(unsigned long now) {
  if (!imuOk || rampPhase == RAMP_DONE) return false;

  if (rampPhase == RAMP_ARMED) {
    // Climbing: keep driving and collect the angle.
    if (onSlope && pitchDeg > 0) {
      rampClimbing = true;
      if (pitchDeg > SLOPE_ON_DEG) {
        slopeSum += pitchDeg;
        ++slopeCount;
      }
      return false;
    }
    // Not climbing yet: nothing to do.
    if (!rampClimbing) return false;
    // Was climbing, but the angle has not come back to flat yet.
    if (pitchDeg > RAMP_TOP_DEG) return false;

    // Top of the slope: store the slope angle, then stop.
    slopeAngle = slopeCount > 0 ? slopeSum / slopeCount : pitchDeg;
    slopeMeasured = true;

    // Start the stop: set the gyro range and brake both sides.
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x1B);                     // GYRO_CONFIG: +-500 deg/s
    Wire.write(0x08);
    Wire.endTransmission();
    searching = false;
    finishCandidate = false;
    gyroBiasSum = 0;
    gyroBiasCount = 0;
    rampHoldAt = now;
    rampSince = now;
    rampPhase = RAMP_HOLD;
  }

  if (rampPhase == RAMP_HOLD) {
    leftMotor.drive(BRAKE, now);
    rightMotor.drive(BRAKE, now);

    // Still after the first second: average the gyro to find its zero offset.
    float gz;
    if (now - rampSince >= 1000UL && readGyroZ(gz)) {
      gyroBiasSum += gz;
      ++gyroBiasCount;
    }
    if (now - rampSince >= RAMP_HOLD_MS) {
      gyroBias = gyroBiasCount >= 20 ? gyroBiasSum / gyroBiasCount : 0;
      spinYaw = 0;
      spinLastUs = micros();
      rampSince = now;
      rampPhase = RAMP_SPIN;
    }
    return true;
  }

  // RAMP_SPIN: pivot to the right until the gyro says one full turn.
  leftMotor.drive(FORWARD, now);
  rightMotor.drive(REVERSE, now);

  float gz;
  const unsigned long nowUs = micros();
  if (readGyroZ(gz)) {
    spinYaw += (gz - gyroBias) * ((nowUs - spinLastUs) / 1000000.0f);
    spinLastUs = nowUs;
  }

  if (fabs(spinYaw) >= SPIN_TARGET_DEG - SPIN_EARLY_DEG ||
      now - rampSince >= SPIN_TIMEOUT_MS) {
    leftMotor.drive(BRAKE, now);
    rightMotor.drive(BRAKE, now);
    FINISH_ARM_MS += now - rampHoldAt;    // the stop does not count towards finish arming
    lastSide = 0;
    rampPhase = RAMP_DONE;
    return false;
  }
  return true;
}

void readSensors() {
  leftBlack   = digitalRead(LEFT_IR)   == LEFT_BLACK_LEVEL;
  centerBlack = digitalRead(CENTER_IR) == CENTER_BLACK_LEVEL;
  rightBlack  = digitalRead(RIGHT_IR)  == RIGHT_BLACK_LEVEL;
}

// Account for the previous loop interval before handling a start or stop event.
void measureRun(unsigned long now) {
  unsigned long dtMs = now - lastMeasureAt;
  lastMeasureAt = now;
  if (!running) return;

  elapsedMs += dtMs;

  // Exclude search pivots as in the earlier estimate. The motor states are
  // +1 forward, -1 reverse and 0 while braked or waiting to reverse.
  if (!searching) {
    leftDriveMs += static_cast<long>(dtMs) * leftMotor.output;
    rightDriveMs += static_cast<long>(dtMs) * rightMotor.output;
  }
}

void startRun(unsigned long now) {
  running = true;
  rampPhase = RAMP_ARMED;
  rampClimbing = false;
  slopeSum = 0;
  slopeCount = 0;
  slopeMeasured = false;
  FINISH_ARM_MS = 13000UL;

  finished = false;
  lost = false;

  searching = false;
  finishCandidate = false;
  lastSide = 0;
  searchSide = 0;

  elapsedMs = 0;
  lastMeasureAt = now;
  leftDriveMs = 0;
  rightDriveMs = 0;
}

void stopRun(unsigned long now) {
  running = false;
  searching = false;

  leftMotor.drive(BRAKE, now);
  rightMotor.drive(BRAKE, now);
}

void enterAutomatic(unsigned long now) {
  if (running) return;
  stopRun(now);
  statsPage = false;   // Show live pitch / slope angle on the LCD during the run.
  lastControlAt = now - CONTROL_MS;
  startRun(now);
}

void enterManual(unsigned long now) {
  measureRun(now);
  stopRun(now);
  statsPage = false;
}

// Thresholds for the fitted LCD keypad shield. Ignore unused buttons.
byte readButton() {
  int value = analogRead(KEY_PIN);

  if (value < 50) return BUTTON_RIGHT;
  if (value >= 555 && value < 790) return BUTTON_SELECT;
  if (value >= 790) return BUTTON_NONE;
  return BUTTON_OTHER;
}

void updateButtons(unsigned long now) {
  byte button = readButton();

  if (button != rawButton) {
    rawButton = button;
    buttonChangedAt = now;
  }

  if (now - buttonChangedAt < BUTTON_DEBOUNCE_MS) return;

  // Require a stable release at startup so a held SELECT cannot start the car.
  if (!buttonsArmed) {
    if (button == BUTTON_NONE) buttonsArmed = true;
    return;
  }

  // Act only on a new stable press so holding a key does not keep toggling it.
  if (button == stableButton) return;
  stableButton = button;

  if (button == BUTTON_RIGHT) {
    statsPage = !statsPage;
  } else if (button == BUTTON_SELECT) {
    if (running) {
      enterManual(now);
    } else {
      enterAutomatic(now);
    }
  }
}

// Sample even when stopped so the live LCD can be used to check the probes.
void followLine(unsigned long now) {
  readSensors();
  if (!running) return;

  if (updateRamp(now)) return;

  // 111: drive through all-black patches during the initial 13 seconds.
  if (leftBlack && centerBlack && rightBlack) {
    if (true) {
      finishCandidate = false;
      searching = false;

      leftMotor.drive(FORWARD, now);
      rightMotor.drive(FORWARD, now);
      return;
    }

    // Start a fresh confirmation window after arming. Keep the previous
    // motor commands until the reading is confirmed or changes.
    if (!finishCandidate) {
      finishCandidate = true;
      finishSince = now;
    }

    if (now - finishSince >= FINISH_CONFIRM_MS) {
      stopRun(now);
      finished = true;
      statsPage = true;
    }

    return;
  }
  finishCandidate = false;

  int leftTarget = BRAKE;
  int rightTarget = BRAKE;

  // 010: centred on the line, drive both sides forward.
  if (!leftBlack && centerBlack && !rightBlack) {
    searching = false;
    leftTarget = FORWARD;
    rightTarget = FORWARD;

  // 100/110 steer left and 001/011 steer right. Brake the inner side
  // and drive the outer side forward.
  } else if (leftBlack != rightBlack) {
    searching = false;
    lastSide = leftBlack ? -1 : 1;
    lastSideAt = now;

    if (leftBlack) {
      leftTarget = BRAKE;
      rightTarget = FORWARD;
    } else {
      leftTarget = FORWARD;
      rightTarget = BRAKE;
    }

  } else {
    // 000 and 101 enter the same timeout. Only 000 can initiate a pivot,
    // and only when a recent direction was available on entry.
    if (!searching) {
      searching = true;
      searchStartedAt = now;
      searchSide = 0;

      if (lastSide != 0 && now - lastSideAt <= DIRECTION_MEMORY_MS) {
        searchSide = lastSide;
      }
    }

    if (now - searchStartedAt >= SEARCH_TIMEOUT_MS) {
      stopRun(now);
      lost = true;
      return;
    }

    bool allWhite = !leftBlack && !centerBlack && !rightBlack;

    // Pivot toward the remembered side. Leave both sides braked for 101
    // or when there is no recent side detection.
    if (allWhite && searchSide < 0) {
      leftTarget  = REVERSE;
      rightTarget = FORWARD;
    } else if (allWhite && searchSide > 0) {
      leftTarget  = FORWARD;
      rightTarget = REVERSE;
    }
  }

  leftMotor.drive(leftTarget, now);
  rightMotor.drive(rightTarget, now);
}

void printLcdRow(byte row, const char *message) {
  if (strcmp(previousLcdRows[row], message) == 0) return;
  strcpy(previousLcdRows[row], message);
  lcd.setCursor(0, row);
  lcd.print(message);

  // Pad the line to erase any characters left by a longer previous message.
  for (size_t col = strlen(message); col < 16; col++) {
    lcd.print(' ');
  }
}

void updateLcd() {
  char row[17];
  const char *status = "STOP";

  if (finished) {
    status = "FIN";
  } else if (lost) {
    status = "LOST";
  } else if (running) {
    status = searching ? "FIND" : "RUN";
  }

  // The summary shows elapsed time and estimated travel. The live page shows sensor readings
  // left to right, motor states and pitch / slope angle.
  if (statsPage) {
    snprintf(row, sizeof(row), "T:%lu.%lus %s",
             elapsedMs / 1000UL, (elapsedMs % 1000UL) / 100UL, status);
    printLcdRow(0, row);

    const float averageDriveMs = (leftDriveMs + rightDriveMs) * 0.5f;
    const float distanceMm = averageDriveMs * FULL_DRIVE_MM_PER_MS;
    const unsigned long mm = distanceMm > 0.0f
        ? static_cast<unsigned long>(distanceMm + 0.5f) : 0UL;
    snprintf(row, sizeof(row), "D:%lu.%03lu m EST", mm / 1000UL, mm % 1000UL);
    printLcdRow(1, row);
  } else {
    if (running && elapsedMs < FINISH_ARM_MS) {
      unsigned long secondsLeft =
          (FINISH_ARM_MS - elapsedMs + 999UL) / 1000UL;

      snprintf(row, sizeof(row), "IR:%d%d%d %s %lus",
              leftBlack ? 1 : 0,
              centerBlack ? 1 : 0,
              rightBlack ? 1 : 0,
              status, secondsLeft);
    } else {
      snprintf(row, sizeof(row), "IR:%d%d%d %s",
              leftBlack ? 1 : 0,
              centerBlack ? 1 : 0,
              rightBlack ? 1 : 0,
              status);
    }
    printLcdRow(0, row);

    char pitchText[6] = "--";
    if (imuOk) {
      const int pitchInt = static_cast<int>(pitchDeg + (pitchDeg >= 0 ? 0.5f : -0.5f));
      snprintf(pitchText, sizeof(pitchText), "%+d", pitchInt);
    }
    if (slopeMeasured) {
      snprintf(row, sizeof(row), "L:%c R:%c S:%d",
               dirChar(leftMotor.output), dirChar(rightMotor.output),
               static_cast<int>(slopeAngle + 0.5f));
    } else {
      snprintf(row, sizeof(row), "L:%c R:%c P:%s%s",
               dirChar(leftMotor.output), dirChar(rightMotor.output),
               pitchText, onSlope ? "^" : "");
    }
    printLcdRow(1, row);
  }
}

void setup() {
  leftMotor.begin();
  rightMotor.begin();

  pinMode(LEFT_IR, INPUT);
  pinMode(CENTER_IR, INPUT);
  pinMode(RIGHT_IR, INPUT);
  pinMode(KEY_PIN, INPUT);

  rawButton = readButton();
  buttonChangedAt = millis();
  lastMeasureAt = buttonChangedAt;

  lcd.begin(16, 2);
  lcd.print("Zeroing MPU...");
  initImu();
  lcd.setCursor(0, 1);
  if (imuOk) {
    lcd.print("MPU OK g=");
    lcd.print(imuMag, 2);
  } else {
    lcd.print("MPU NO DATA");
  }
  delay(1500);
  readSensors();
  updateLcd();
}

void loop() {
  unsigned long now = millis();

  measureRun(now);
  updateSlope(now);
  updateButtons(now);

  if (now - lastControlAt >= CONTROL_MS) {
    lastControlAt = now;
    followLine(now);
  }

  if (now - lastLcdAt >= LCD_MS) {
    lastLcdAt = now;
    updateLcd();
  }
}
