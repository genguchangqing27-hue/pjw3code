/*
- EEEE1031 Project Week 3 - Group e11
- Standalone Sketch: Task 1 (Line Following + 110 cm Timed Stop for 2s + LCD Display)
 *
- Start / Stop:
- - Press SELECT on LCD shield OR send BTN_A via Bluetooth to start
- - Press SELECT again OR send BTN_B to stop
 */
#include <Arduino.h>
#include <LiquidCrystal.h>
#include <stdio.h>
#include <string.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

#define bluetooth Serial

// Three digital IR sensors and keypad analog ladder
const byte LEFT_IR   = 2;
const byte CENTER_IR = 13;
const byte RIGHT_IR  = 12;
const byte KEY_PIN   = A0;

// Distance estimation constants (equivalent to PWM 255)
const float OLD_LEFT_MM_PER_PWM_SEC = 2.58881f;
const float FULL_DRIVE_MM_PER_MS = OLD_LEFT_MM_PER_PWM_SEC * 255.0f / 1000.0f;

// L298N motor driver pins
const byte CHANNEL_A_INPUT1 = A3;
const byte CHANNEL_A_INPUT2 = 3;
const byte CHANNEL_B_INPUT1 = A1;
const byte CHANNEL_B_INPUT2 = A2;

const bool LEFT_IS_CHANNEL_B  = true;
const byte LEFT_BLACK_LEVEL   = LOW;
const byte CENTER_BLACK_LEVEL = HIGH;
const byte RIGHT_BLACK_LEVEL  = HIGH;

const bool LEFT_FORWARD_HIGH  = true;
const bool RIGHT_FORWARD_HIGH = true;

const int FORWARD = 1;
const int BRAKE   = 0;
const int REVERSE = -1;

const unsigned long CONTROL_MS         = 5;
const unsigned long LCD_MS             = 100;
const unsigned long BUTTON_DEBOUNCE_MS = 35;

const unsigned long DIRECTION_MEMORY_MS = 350;
const unsigned long SEARCH_TIMEOUT_MS   = 10000;
const unsigned long REVERSE_PAUSE_MS    = 40;

// [e11] Task 1: 110 cm (1100 mm), stop for 2 seconds
const unsigned long TARGET_MM    = 1100;
const unsigned long GOAL_STOP_MS = 2000;
bool goalReached = false;
bool goalHolding = false;
unsigned long goalStopAt = 0;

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
bool lost    = false;

bool leftBlack   = false;
bool centerBlack = false;
bool rightBlack  = false;

int lastSide = 0;
unsigned long lastSideAt = 0;

bool searching = false;
int searchSide = 0;
unsigned long searchStartedAt = 0;

const byte BUTTON_NONE   = 0;
const byte BUTTON_SELECT = 1;
const byte BUTTON_RIGHT  = 2;
const byte BUTTON_OTHER  = 3;

byte rawButton    = BUTTON_NONE;
byte stableButton = BUTTON_NONE;
bool buttonsArmed = false;
unsigned long buttonChangedAt = 0;

unsigned long lastControlAt = 0;
unsigned long lastLcdAt     = 0;

unsigned long elapsedMs     = 0;
unsigned long lastMeasureAt = 0;
long leftDriveMs  = 0;
long rightDriveMs = 0;

char inputLine[32];
byte inputLength = 0;
bool discardLine = false;
char previousLcdRows[2][17];

void readSensors() {
  leftBlack   = digitalRead(LEFT_IR)   == LEFT_BLACK_LEVEL;
  centerBlack = digitalRead(CENTER_IR) == CENTER_BLACK_LEVEL;
  rightBlack  = digitalRead(RIGHT_IR)  == RIGHT_BLACK_LEVEL;
}

void measureRun(unsigned long now) {
  unsigned long dtMs = now - lastMeasureAt;
  lastMeasureAt = now;
  if (!running) return;

  elapsedMs += dtMs;

  if (!searching) {
    leftDriveMs += static_cast<long>(dtMs) * leftMotor.output;
    rightDriveMs += static_cast<long>(dtMs) * rightMotor.output;
  }
}

unsigned long travelledMm() {
  const float averageDriveMs = (leftDriveMs + rightDriveMs) * 0.5f;
  const float mm = averageDriveMs * FULL_DRIVE_MM_PER_MS;
  return mm > 0.0f ? static_cast<unsigned long>(mm + 0.5f) : 0UL;
}

void startRun(unsigned long now) {
  running = true;
  lost = false;

  goalReached = false;
  goalHolding = false;

  searching = false;
  lastSide = 0;
  searchSide = 0;

  elapsedMs = 0;
  lastMeasureAt = now;
  leftDriveMs = 0;
  rightDriveMs = 0;
  lastControlAt = now - CONTROL_MS;
}

void stopRun(unsigned long now) {
  running = false;
  searching = false;
  goalHolding = false;
  leftMotor.drive(BRAKE, now);
  rightMotor.drive(BRAKE, now);
}

// Allow BTN_A to start and BTN_B to stop via Bluetooth as well
void readBluetoothStartStop() {
  for (byte count = 0; count < 32; ++count) {
    const int ch = bluetooth.read();
    if (ch < 0) return;
    if (ch == '\n') {
      if (!discardLine && inputLength > 0) {
        if (inputLine[inputLength - 1] == '\r') --inputLength;
        inputLine[inputLength] = '\0';
        unsigned long now = millis();
        if (strcmp(inputLine, "BTN_A") == 0 && !running) {
          startRun(now);
        } else if (strcmp(inputLine, "BTN_B") == 0) {
          measureRun(now);
          stopRun(now);
        }
      }
      inputLength = 0;
      discardLine = false;
    } else if (ch < 32 && ch != '\r') {
      discardLine = true;
    } else if (!discardLine) {
      if (inputLength < sizeof(inputLine) - 1) {
        inputLine[inputLength++] = static_cast<char>(ch);
      } else {
        discardLine = true;
      }
    }
  }
}

byte readButton() {
  int value = analogRead(KEY_PIN);
  if (value < 50) return BUTTON_RIGHT;
  if (value >= 500 && value < 820) return BUTTON_SELECT; // Widened range for shield tolerance
  if (value >= 850) return BUTTON_NONE;
  return BUTTON_OTHER;
}

void updateButtons(unsigned long now) {
  byte button = readButton();

  if (button != rawButton) {
    rawButton = button;
    buttonChangedAt = now;
  }

  if (now - buttonChangedAt < BUTTON_DEBOUNCE_MS) return;

  if (!buttonsArmed) {
    if (button == BUTTON_NONE) buttonsArmed = true;
    return;
  }

  if (button == stableButton) return;
  stableButton = button;

  if (button == BUTTON_SELECT) {
    if (running) {
      measureRun(now);
      stopRun(now);
    } else {
      startRun(now);
    }
  }
}

void followLine(unsigned long now) {
  readSensors();
  if (!running) return;

  // Hold both wheels braked for 2.0 seconds after reaching 110 cm
  if (goalHolding) {
    leftMotor.drive(BRAKE, now);
    rightMotor.drive(BRAKE, now);
    if (now - goalStopAt >= GOAL_STOP_MS) {
      goalHolding = false;
    }
    return;
  }

  if (!goalReached && travelledMm() >= TARGET_MM) {
    goalReached = true;
    goalHolding = true;
    goalStopAt = now;
    leftMotor.drive(BRAKE, now);
    rightMotor.drive(BRAKE, now);
    return;
  }

  // 111: stop when all three IR sensors detect black
  if (leftBlack && centerBlack && rightBlack) {
    measureRun(now);
    stopRun(now);
    return;
  }

  int leftTarget = BRAKE;
  int rightTarget = BRAKE;

  if (!leftBlack && centerBlack && !rightBlack) {
    searching = false;
    leftTarget = FORWARD;
    rightTarget = FORWARD;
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
  for (size_t col = strlen(message); col < 16; col++) {
    lcd.print(' ');
  }
}

void updateLcd() {
  char row[17];

  if (goalHolding) {
    unsigned long stopMs = millis() - goalStopAt;
    if (stopMs > GOAL_STOP_MS) stopMs = GOAL_STOP_MS;
    const unsigned long mm = travelledMm();
    snprintf(row, sizeof(row), "D:%lu.%03lu m", mm / 1000UL, mm % 1000UL);
    printLcdRow(0, row);
    snprintf(row, sizeof(row), "STOP:%lu.%lus%s",
             stopMs / 1000UL, (stopMs % 1000UL) / 100UL,
             stopMs >= GOAL_STOP_MS ? " DONE" : "");
    printLcdRow(1, row);
    return;
  }

  const char *status = "STOP";
  if (lost) {
    status = "LOST";
  } else if (running) {
    status = searching ? "FIND" : "RUN";
  }

  // Row 0 shows elapsed time AND live IR readings together
  snprintf(row, sizeof(row), "T:%lu.%lus IR:%d%d%d",
           elapsedMs / 1000UL, (elapsedMs % 1000UL) / 100UL,
           leftBlack ? 1 : 0,
           centerBlack ? 1 : 0,
           rightBlack ? 1 : 0);
  printLcdRow(0, row);

  // Row 1 shows travelled distance and current status
  const unsigned long mm = travelledMm();
  snprintf(row, sizeof(row), "D:%lu.%03lu m %s",
           mm / 1000UL, mm % 1000UL, status);
  printLcdRow(1, row);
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

  bluetooth.begin(9600);
  lcd.begin(16, 2);
  readSensors();
  updateLcd();
}

void loop() {
  unsigned long now = millis();

  measureRun(now);
  readBluetoothStartStop();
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