#include <Servo.h>
#include <stdlib.h>
#include <string.h>

// ======================================
// HARDWARE CONFIGURATION
// ======================================

const int SERVO1_PIN = 9;
const int SERVO2_PIN = 10;

const int MIN_ANGLE = 0;
const int MAX_ANGLE = 180;
const int HOME_ANGLE = 90;

const unsigned long MIN_DURATION = 500;
const unsigned long MAX_DURATION = 10000;

const unsigned long UPDATE_INTERVAL = 20;

Servo servo1;
Servo servo2;

// ======================================
// MOVEMENT VARIABLES
// ======================================

float currentAngle1 = HOME_ANGLE;
float currentAngle2 = HOME_ANGLE;

float startAngle1 = HOME_ANGLE;
float startAngle2 = HOME_ANGLE;

float targetAngle1 = HOME_ANGLE;
float targetAngle2 = HOME_ANGLE;

unsigned long movementStart = 0;
unsigned long movementDuration = 3000;
unsigned long lastUpdate = 0;

bool moving = false;

// ======================================
// SERIAL BUFFER
// ======================================

char inputBuffer[64];
byte inputIndex = 0;
bool overflow = false;

// ======================================
// SETUP
// ======================================

void setup() {

  Serial.begin(115200);

  servo1.write(HOME_ANGLE);
  servo2.write(HOME_ANGLE);

  servo1.attach(SERVO1_PIN);
  servo2.attach(SERVO2_PIN);

  Serial.println("READY");
}

// ======================================
// MAIN LOOP
// ======================================

void loop() {

  updateMovement();
  readSerial();
}

// ======================================
// READ SERIAL DATA
// ======================================

void readSerial() {

  while (Serial.available() > 0) {

    char c = Serial.read();

    if (c == '\r') {
      continue;
    }

    if (c == '\n') {

      if (!overflow && inputIndex > 0) {

        inputBuffer[inputIndex] = '\0';
        processCommand(inputBuffer);

      } else if (overflow) {

        Serial.println("ERROR:BUFFER");
      }

      inputIndex = 0;
      overflow = false;

    } else if (!overflow) {

      if (inputIndex < sizeof(inputBuffer) - 1) {

        inputBuffer[inputIndex++] = c;

      } else {

        overflow = true;
      }
    }
  }
}

// ======================================
// PROCESS RECEIVED COMMAND
// ======================================

void processCommand(char *command) {

  if (strcmp(command, "PING") == 0) {

    Serial.println("READY");
    return;
  }

  if (strcmp(command, "STOP") == 0) {

    updateMovement();
    moving = false;

    Serial.println("STOPPED");
    return;
  }

  char *end;

  long angle1 = strtol(command, &end, 10);

  if (end == command || *end != ',') {

    Serial.println("ERROR:FORMAT");
    return;
  }

  char *second = end + 1;

  long angle2 = strtol(second, &end, 10);

  if (end == second || *end != ',') {

    Serial.println("ERROR:FORMAT");
    return;
  }

  char *third = end + 1;

  long duration = strtol(third, &end, 10);

  if (end == third || *end != '\0') {

    Serial.println("ERROR:FORMAT");
    return;
  }

  angle1 = constrain(
    angle1, MIN_ANGLE, MAX_ANGLE
  );

  angle2 = constrain(
    angle2, MIN_ANGLE, MAX_ANGLE
  );

  duration = constrain(
    duration,
    (long)MIN_DURATION,
    (long)MAX_DURATION
  );

  startMovement(
    angle1,
    angle2,
    (unsigned long)duration
  );

  Serial.print("ACK:");
  Serial.print(angle1);
  Serial.print(",");
  Serial.print(angle2);
  Serial.print(",");
  Serial.println(duration);
}

// ======================================
// START NEW MOVEMENT
// ======================================

void startMovement(
  int angle1,
  int angle2,
  unsigned long duration
) {

  updateMovement();

  startAngle1 = currentAngle1;
  startAngle2 = currentAngle2;

  targetAngle1 = angle1;
  targetAngle2 = angle2;

  movementDuration = duration;
  movementStart = millis();

  moving = true;
}

// ======================================
// NON-BLOCKING MOVEMENT
// ======================================

void updateMovement() {

  if (!moving) {
    return;
  }

  unsigned long now = millis();

  if (now - lastUpdate < UPDATE_INTERVAL) {
    return;
  }

  lastUpdate = now;

  unsigned long elapsed = now - movementStart;

  float progress =
    (float)elapsed / movementDuration;

  if (progress >= 1.0) {

    progress = 1.0;
    moving = false;
  }

  currentAngle1 = startAngle1 +
    (targetAngle1 - startAngle1) * progress;

  currentAngle2 = startAngle2 +
    (targetAngle2 - startAngle2) * progress;

  servo1.write((int)(currentAngle1 + 0.5));
  servo2.write((int)(currentAngle2 + 0.5));

  if (!moving) {

    Serial.print("DONE:");
    Serial.print((int)targetAngle1);
    Serial.print(",");
    Serial.println((int)targetAngle2);
  }
}
