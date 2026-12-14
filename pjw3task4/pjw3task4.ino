/*
 * Standalone Bluetooth Remote Control for Arduino Uno + L298N + HC-05 + LCD1602
 * - Wiring unchanged:
 *   - Right Motor (Channel A): IN1 -> A3, IN2 -> D3, ENA -> 5V jumper
 *   - Left Motor  (Channel B): IN3 -> A1, IN4 -> A2, ENB -> 5V jumper
 *   - HC-05 Bluetooth: TX -> D0 (RX), RX -> disconnected (9600 baud)
 *   - LCD1602 Keypad Shield: RS=8, E=9, D4=4, D5=5, D6=6, D7=7
 * - Note: Disconnect the wire from D0 while uploading this sketch over USB.
 */
#include <Arduino.h>
#include <LiquidCrystal.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

// LCD keypad shield pins
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// HC-05 TX -> Uno D0 (RX)
#define bluetooth Serial

// L298N Motor Pins (identical to original wiring)
const byte CHANNEL_A_INPUT1 = A3;
const byte CHANNEL_A_INPUT2 = 3;
const byte CHANNEL_B_INPUT1 = A1;
const byte CHANNEL_B_INPUT2 = A2;

// Channel B (OUT3/OUT4) drives Left wheels; Channel A (OUT1/OUT2) drives Right wheels
const bool LEFT_IS_CHANNEL_B  = true;
const bool LEFT_FORWARD_HIGH  = true;
const bool RIGHT_FORWARD_HIGH = true;

// Motor direction states
const int FORWARD = 1;
const int BRAKE   = 0;
const int REVERSE = -1;

// Timing constants
const unsigned long MANUAL_CONTROL_MS  = 50;   // 20 Hz motor update
const unsigned long LCD_MS             = 100;  // 10 Hz LCD refresh
const unsigned long COMMAND_TIMEOUT_MS = 250;  // Auto-stop timeout for single-letter keys
const unsigned long REVERSE_PAUSE_MS   = 40;   // Dead-time brake before reversing direction
const int JOYSTICK_DEAD_ZONE           = 15;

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

    // Brief brake before switching between forward and reverse to protect L298N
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

enum Motion {
  STOPPED, DRIVE_FORWARD, BACKWARD, TURN_LEFT, TURN_RIGHT,
  FORWARD_LEFT, FORWARD_RIGHT, BACKWARD_LEFT, BACKWARD_RIGHT
};

const int8_t wheelDirections[][2] = {
  {BRAKE, BRAKE},       // STOPPED
  {FORWARD, FORWARD},   // DRIVE_FORWARD
  {REVERSE, REVERSE},   // BACKWARD
  {REVERSE, FORWARD},   // TURN_LEFT
  {FORWARD, REVERSE},   // TURN_RIGHT
  {BRAKE, FORWARD},     // FORWARD_LEFT
  {FORWARD, BRAKE},     // FORWARD_RIGHT
  {BRAKE, REVERSE},     // BACKWARD_LEFT
  {REVERSE, BRAKE},     // BACKWARD_RIGHT
};

bool joystickHoldsMotion = false;
bool stopLocked = false;
bool hasJoystickFrame = false;
Motion requestedMotion = STOPPED;
int joystickLinear = 0;
int joystickAngular = 0;
char lastKeyCmd = '-';

unsigned long lastControlAt = 0;
unsigned long lastLcdAt = 0;
unsigned long lastDirectionAt = 0;

char inputLine[32];
byte inputLength = 0;
bool discardLine = false;
char previousLcdRows[2][17];

Motion actualMotion() {
  for (byte motion = 0; motion < sizeof(wheelDirections) / sizeof(wheelDirections[0]); ++motion) {
    if (wheelDirections[motion][0] == leftMotor.output &&
        wheelDirections[motion][1] == rightMotor.output) {
      return static_cast<Motion>(motion);
    }
  }
  return STOPPED;
}

// Decode Aero Gamepad joystick format: "JOY:linear,angular" (-255 to 255)
bool decodeJoystick(const char *axes, Motion &motion, int &linearOut, int &angularOut) {
  char *comma;
  const long linear = strtol(axes, &comma, 10);
  if (comma == axes || *comma != ',' || linear < -255 || linear > 255) return false;

  const char *second = comma + 1;
  char *end;
  const long angular = strtol(second, &end, 10);
  if (end == second || *end != '\0' || angular < -255 || angular > 255) return false;

  linearOut = static_cast<int>(linear);
  angularOut = static_cast<int>(angular);
  const long forwardAmount = labs(linear);
  const long turnAmount = labs(angular);

  // Split stick into 8 sectors using tan(22.5 deg) approx 41/100
  if (forwardAmount <= JOYSTICK_DEAD_ZONE && turnAmount <= JOYSTICK_DEAD_ZONE) {
    motion = STOPPED;
  } else if (turnAmount <= JOYSTICK_DEAD_ZONE || 100 * turnAmount < 41 * forwardAmount) {
    motion = linear > 0 ? DRIVE_FORWARD : BACKWARD;
  } else if (forwardAmount <= JOYSTICK_DEAD_ZONE || 100 * forwardAmount < 41 * turnAmount) {
    motion = angular > 0 ? TURN_RIGHT : TURN_LEFT;
  } else if (linear > 0) {
    motion = angular > 0 ? FORWARD_RIGHT : FORWARD_LEFT;
  } else {
    motion = angular > 0 ? BACKWARD_RIGHT : BACKWARD_LEFT;
  }
  return true;
}

void handleLine(const char *line, unsigned long now) {
  if (strncmp(line, "RS:", 3) == 0) return;  // Ignore right stick packets

  // Emergency stop / brake commands
  if (strcmp(line, "BTN_B") == 0 || strcmp(line, "X") == 0 || strcmp(line, "x") == 0) {
    requestedMotion = STOPPED;
    joystickHoldsMotion = false;
    stopLocked = (line[0] == 'X' || line[0] == 'x');
    lastKeyCmd = 'X';
    lastDirectionAt = now;
    leftMotor.brake(now);
    rightMotor.brake(now);
    return;
  }

  Motion motion = STOPPED;
  const bool fromJoystick = strncmp(line, "JOY:", 4) == 0;
  if (fromJoystick) {
    if (!decodeJoystick(line + 4, motion, joystickLinear, joystickAngular)) return;
    hasJoystickFrame = true;
  } else if (strcmp(line, "STP") == 0) {
    joystickLinear = 0;
    joystickAngular = 0;
    motion = STOPPED;
  } else {
    // Single-character commands (W/A/S/D or F/B/L/R)
    if (line[0] == '\0' || line[1] != '\0') return;
    switch (line[0]) {
      case 'w': case 'W': case 'f': case 'F': motion = DRIVE_FORWARD; break;
      case 'a': case 'A': case 'l': case 'L': motion = TURN_LEFT;     break;
      case 's': case 'S': case 'b': case 'B': motion = BACKWARD;      break;
      case 'd': case 'D': case 'r': case 'R': motion = TURN_RIGHT;    break;
      default: return;
    }
    lastKeyCmd = line[0];
  }

  if (motion == STOPPED) {
    requestedMotion = STOPPED;
    joystickHoldsMotion = false;
    leftMotor.brake(now);
    rightMotor.brake(now);
    return;
  }

  if (stopLocked && now - lastDirectionAt >= COMMAND_TIMEOUT_MS) {
    stopLocked = false;
  }
  lastDirectionAt = now;
  if (stopLocked) return;

  requestedMotion = motion;
  joystickHoldsMotion = fromJoystick;
  if (!fromJoystick) hasJoystickFrame = false;
}

void readCommands() {
  for (byte count = 0; count < 32; ++count) {
    const int ch = bluetooth.read();
    if (ch < 0) return;
    if (ch == '\n') {
      if (!discardLine && inputLength > 0) {
        if (inputLine[inputLength - 1] == '\r') --inputLength;
        inputLine[inputLength] = '\0';
        handleLine(inputLine, millis());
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

void updateMotion(unsigned long now) {
  if (!joystickHoldsMotion && requestedMotion != STOPPED &&
      now - lastDirectionAt >= COMMAND_TIMEOUT_MS) {
    requestedMotion = STOPPED;
    leftMotor.brake(now);
    rightMotor.brake(now);
  }

  if (now - lastControlAt < MANUAL_CONTROL_MS) return;
  lastControlAt = now;

  leftMotor.drive(wheelDirections[requestedMotion][0], now);
  rightMotor.drive(wheelDirections[requestedMotion][1], now);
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

const char *motorLabel(int direction) {
  if (direction == FORWARD) return "FWD";
  if (direction == REVERSE) return "REV";
  return "STOP";
}

const char *motionLabel(Motion motion) {
  switch (motion) {
    case DRIVE_FORWARD:  return "FWD";
    case BACKWARD:       return "REV";
    case TURN_LEFT:      return "LEFT";
    case TURN_RIGHT:     return "RIGHT";
    case FORWARD_LEFT:   return "FWD-L";
    case FORWARD_RIGHT:  return "FWD-R";
    case BACKWARD_LEFT:  return "REV-L";
    case BACKWARD_RIGHT: return "REV-R";
    default:             return "STOP";
  }
}

void updateLcd() {
  char row[17];
  const Motion motion = actualMotion();

  if (hasJoystickFrame) {
    snprintf(row, sizeof(row), "JOY:%4d,%4d", joystickLinear, joystickAngular);
  } else {
    snprintf(row, sizeof(row), "BT:%s [%c]", motionLabel(motion), lastKeyCmd);
  }
  printLcdRow(0, row);

  snprintf(row, sizeof(row), "L:%-4s R:%-4s",
           motorLabel(leftMotor.output), motorLabel(rightMotor.output));
  printLcdRow(1, row);
}

void setup() {
  leftMotor.begin();
  rightMotor.begin();

  bluetooth.begin(9600);
  lcd.begin(16, 2);
  updateLcd();
}

void loop() {
  unsigned long now = millis();

  readCommands();
  updateMotion(now);

  if (now - lastLcdAt >= LCD_MS) {
    lastLcdAt = now;
    updateLcd();
  }
}
