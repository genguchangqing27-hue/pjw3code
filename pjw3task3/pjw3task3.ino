/*
 * Task 3: Ultrasonic obstacle avoidance (HC-SR04) without line following.
 *
 * Wiring: A1 -> IN4, A2 -> IN3, A3 -> IN2, D3 -> IN1.
 * HC-SR04: TRIG -> D11 directly, ECHO -> D11 through 2.2 kOhm, VCC -> 5V, GND -> GND.
 * SELECT on the LCD shield starts/stops a run. RIGHT toggles display pages.
 */
#include <Arduino.h>
#include <LiquidCrystal.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

// LCD keypad shield pins are RS, E, D4, D5, D6 and D7, in that order.
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// Keypad is an analogue resistor ladder on A0.
const byte KEY_PIN = A0;

// HC-SR04: TRIG goes directly to D11 and ECHO joins D11 through 2.2 kOhm.
// VCC connects to 5 V and GND is shared.
const byte SONAR_SIGNAL = 11;
const unsigned long SONAR_PERIOD_MS = 65;
const unsigned long SONAR_TIMEOUT_US = 9000;
const unsigned long MIN_ECHO_US = 100;           // Reject pulses below the rated 2 cm range.
const unsigned long AVOID_TRIGGER_US = 30UL * 58;  // 30 cm
const unsigned long AVOID_ABORT_US = 15UL * 58;    // 15 cm
const unsigned long OBSTACLE_CLEAR_US = 33UL * 58; // 33 cm, to avoid toggling near 30 cm.
const byte OBSTACLE_CONFIRM_SAMPLES = 3;
const byte AVOID_ABORT_CONFIRM_SAMPLES = 2;  // Keep the close-range stop responsive.
const byte OBSTACLE_CLEAR_SAMPLES = 3;

// Timed avoidance maneuver durations (tune on the actual floor).
const unsigned long TURN_OUT_MS = 500;   // Pivot right to steer away from obstacle
const unsigned long ARC_LEFT_MS = 1600;  // Arc left around the obstacle
const unsigned long TURN_IN_MS  = 250;   // Pivot right to straighten heading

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

// Flip the relevant setting if a wheel group drives backwards when commanded forward.
const bool LEFT_FORWARD_HIGH  = true;
const bool RIGHT_FORWARD_HIGH = true;

// Motor states are direction commands, with zero applying dynamic braking.
const int FORWARD = 1;
const int BRAKE = 0;
const int REVERSE = -1;

// Update motion separately from the slower LCD refresh.
const unsigned long CONTROL_MS = 5;
const unsigned long LCD_MS = 100;
const unsigned long BUTTON_DEBOUNCE_MS = 35;

// Brake a motor for at least 40 ms before driving it in the opposite direction.
const unsigned long REVERSE_PAUSE_MS = 40;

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
bool blockedAhead = false;
byte nearSamples = 0;
byte clearSamples = 0;
byte abortSamples = 0;

enum AvoidPhase { DRIVE_FORWARD, TURN_OUT, ARC_LEFT, TURN_IN };
enum AbortReason { NO_ABORT, OBSTACLE_AGAIN };
AvoidPhase avoidPhase = DRIVE_FORWARD;
AbortReason abortReason = NO_ABORT;
unsigned long phaseStartedAt = 0;
unsigned long pivotMotionAt = 0;
bool pivotTiming = false;
unsigned long lastSonarAt = 0;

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

char dirChar(int direction) {
  if (direction == FORWARD) return 'F';
  if (direction == REVERSE) return 'R';
  return 'S';
}

// Account for the previous loop interval before handling a start or stop event.
void measureRun(unsigned long now) {
  unsigned long dtMs = now - lastMeasureAt;
  lastMeasureAt = now;
  if (!running) return;

  elapsedMs += dtMs;

  if (avoidPhase != TURN_OUT && avoidPhase != TURN_IN) {
    leftDriveMs += static_cast<long>(dtMs) * leftMotor.output;
    rightDriveMs += static_cast<long>(dtMs) * rightMotor.output;
  }
}

void startRun(unsigned long now) {
  running = true;
  abortReason = NO_ABORT;
  avoidPhase = DRIVE_FORWARD;

  elapsedMs = 0;
  lastMeasureAt = now;
  leftDriveMs = 0;
  rightDriveMs = 0;
}

void stopRun(unsigned long now) {
  running = false;
  avoidPhase = DRIVE_FORWARD;

  leftMotor.drive(BRAKE, now);
  rightMotor.drive(BRAKE, now);
}

void enterAutomatic(unsigned long now) {
  if (running) return;
  stopRun(now);
  statsPage = false;
  lastControlAt = now - CONTROL_MS;
  nearSamples = 0;
  startRun(now);
}

void enterManual(unsigned long now) {
  measureRun(now);
  stopRun(now);
  statsPage = false;
}

// The short timeout covers both obstacle thresholds while bounding the
// loop delay when no close echo arrives.
unsigned long readFrontEcho() {
  digitalWrite(SONAR_SIGNAL, LOW);
  pinMode(SONAR_SIGNAL, OUTPUT);
  delayMicroseconds(2);
  digitalWrite(SONAR_SIGNAL, HIGH);
  delayMicroseconds(10);
  digitalWrite(SONAR_SIGNAL, LOW);
  pinMode(SONAR_SIGNAL, INPUT);  // Release D11 before the module sends its echo.
  return pulseIn(SONAR_SIGNAL, HIGH, SONAR_TIMEOUT_US);
}

void abortRun(unsigned long now, AbortReason reason) {
  stopRun(now);
  abortReason = reason;
  statsPage = false;  // Show the reason immediately on the live page.
}

void setAvoidPhase(AvoidPhase phase, unsigned long now) {
  avoidPhase = phase;
  phaseStartedAt = now;
  pivotTiming = false;
  if (phase == DRIVE_FORWARD) nearSamples = 0;
}

void filterObstacle(unsigned long echoUs) {
  // A pulse too short to be trusted breaks both streaks and preserves the latch.
  const bool validEcho = echoUs >= MIN_ECHO_US;
  if (!validEcho || echoUs > AVOID_TRIGGER_US) {
    nearSamples = 0;
  } else if (nearSamples < OBSTACLE_CONFIRM_SAMPLES) {
    ++nearSamples;
  }

  if (!blockedAhead) {
    if (nearSamples >= OBSTACLE_CONFIRM_SAMPLES) blockedAhead = true;
  } else {
    // Zero means no echo inside the bounded measurement window.
    clearSamples = echoUs == 0 || echoUs >= OBSTACLE_CLEAR_US ? clearSamples + 1 : 0;
    if (clearSamples >= OBSTACLE_CLEAR_SAMPLES) {
      blockedAhead = false;
      clearSamples = 0;
    }
  }
}

void updateObstacle(unsigned long now) {
  // The first pivot is the only phase that skips sonar checks.
  if (running && avoidPhase == TURN_OUT) return;
  if (now - lastSonarAt < SONAR_PERIOD_MS) return;
  lastSonarAt = now;

  // A busy ECHO is neither a distance reading nor a completed no-echo ping.
  if (digitalRead(SONAR_SIGNAL) == HIGH) {
    nearSamples = clearSamples = abortSamples = 0;
    return;
  }

  const unsigned long echoUs = readFrontEcho();
  filterObstacle(echoUs);

  if (!running) return;

  if (avoidPhase == DRIVE_FORWARD) {
    if (nearSamples < OBSTACLE_CONFIRM_SAMPLES) return;

    const unsigned long detectedAt = millis();
    measureRun(detectedAt);
    abortSamples = 0;
    setAvoidPhase(TURN_OUT, detectedAt);
  } else {
    const bool closeEcho = echoUs >= MIN_ECHO_US && echoUs <= AVOID_ABORT_US;
    abortSamples = closeEcho ? abortSamples + 1 : 0;
    if (abortSamples >= AVOID_ABORT_CONFIRM_SAMPLES) {
      const unsigned long detectedAt = millis();
      measureRun(detectedAt);
      abortRun(detectedAt, OBSTACLE_AGAIN);
    }
  }
}

// Start the timer only when both wheels are turning as requested, so the
// existing motor reversal delay does not shorten the actual pivot.
bool rightPivotDone(unsigned long now, unsigned long duration) {
  leftMotor.drive(FORWARD, now);
  rightMotor.drive(REVERSE, now);
  if (!pivotTiming && leftMotor.output == FORWARD && rightMotor.output == REVERSE) {
    pivotMotionAt = now;
    pivotTiming = true;
  }
  return pivotTiming && now - pivotMotionAt >= duration;
}

void updateAvoidance(unsigned long now) {
  if (avoidPhase == TURN_OUT) {
    if (rightPivotDone(now, TURN_OUT_MS)) {
      leftMotor.drive(BRAKE, now);
      rightMotor.drive(BRAKE, now);
      setAvoidPhase(ARC_LEFT, now);
    }
    return;
  }

  if (avoidPhase == ARC_LEFT) {
    leftMotor.drive(BRAKE, now);
    rightMotor.drive(FORWARD, now);
    if (now - phaseStartedAt >= ARC_LEFT_MS) {
      setAvoidPhase(TURN_IN, now);
    }
    return;
  }

  if (rightPivotDone(now, TURN_IN_MS)) {
    leftMotor.drive(BRAKE, now);
    rightMotor.drive(BRAKE, now);
    setAvoidPhase(DRIVE_FORWARD, now);
  }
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

void driveAutonomous(unsigned long now) {
  if (!running) return;

  if (avoidPhase != DRIVE_FORWARD) {
    updateAvoidance(now);
    return;
  }

  // No obstacle ahead: drive straight forward.
  leftMotor.drive(FORWARD, now);
  rightMotor.drive(FORWARD, now);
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

  if (abortReason != NO_ABORT) {
    status = "ABORT";
  } else if (running) {
    status = avoidPhase != DRIVE_FORWARD ? "AVD" : "RUN";
  }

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
    snprintf(row, sizeof(row), "OBS:%s %s",
             blockedAhead ? "YES" : "NO ", status);
    printLcdRow(0, row);

    if (abortReason == OBSTACLE_AGAIN) {
      printLcdRow(1, "ABORT: OBSTACLE");
    } else {
      snprintf(row, sizeof(row), "L:%c R:%c",
               dirChar(leftMotor.output), dirChar(rightMotor.output));
      printLcdRow(1, row);
    }
  }
}

void setup() {
  leftMotor.begin();
  rightMotor.begin();

  pinMode(KEY_PIN, INPUT);
  digitalWrite(SONAR_SIGNAL, LOW);  // Disable the internal pull-up.
  pinMode(SONAR_SIGNAL, INPUT);

  rawButton = readButton();
  buttonChangedAt = millis();
  lastMeasureAt = buttonChangedAt;
  lastSonarAt = buttonChangedAt - SONAR_PERIOD_MS;  // Check ahead on the first loop.

  lcd.begin(16, 2);
  updateLcd();
}

void loop() {
  unsigned long now = millis();

  measureRun(now);
  updateObstacle(now);
  now = millis();
  updateButtons(now);

  if (now - lastControlAt >= CONTROL_MS) {
    lastControlAt = now;
    driveAutonomous(now);
  }

  if (now - lastLcdAt >= LCD_MS) {
    lastLcdAt = now;
    updateLcd();
  }
}