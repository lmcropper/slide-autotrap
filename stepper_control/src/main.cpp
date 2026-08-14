#include <Arduino.h>
#include <limits.h>

constexpr uint8_t MOTOR_PINS[] = {8, 9, 11, 10};  // ULN2003 IN1..IN4
constexpr uint16_t DEFAULT_SPEED = 300;
constexpr uint16_t MAX_SPEED = 700;
constexpr unsigned long HOLD_TIMEOUT_MS = 35000UL;
constexpr unsigned long CONTINUOUS_TIMEOUT_MS = 300000UL;

// Two energized coils give the geared 28BYJ-48 better low-speed torque than
// the single/dual-coil half-step pattern. Each row is one full motor step.
const uint8_t FULL_STEP_SEQUENCE[4][4] = {
    {1, 0, 0, 1},
    {1, 1, 0, 0},
    {0, 1, 1, 0},
    {0, 0, 1, 1},
};

enum class Motion : uint8_t { STOPPED, FORWARD, BACKWARD, HOMING, POSITIONING };
Motion motion = Motion::STOPPED;
long positionSteps = 0;
long targetPositionSteps = 0;
bool positionMovePending = false;
bool holdActive = false;
unsigned long holdStartedMillis = 0;
unsigned long continuousStartedMillis = 0;
uint8_t sequenceIndex = 0;
uint16_t forwardSpeed = DEFAULT_SPEED, reverseSpeed = DEFAULT_SPEED;
unsigned long lastStepMicros = 0;
String inputLine;

void releaseMotor() {
  holdActive = false;
  for (uint8_t pin : MOTOR_PINS) digitalWrite(pin, LOW);
}

void takeStep(int8_t direction) {
  // Avoid unsigned modulo tricks here: these are deliberately opposite paths
  // through the same coil sequence.
  if (direction > 0)
    sequenceIndex = (sequenceIndex == 3) ? 0 : sequenceIndex + 1;
  else
    sequenceIndex = (sequenceIndex == 0) ? 3 : sequenceIndex - 1;
  for (uint8_t i = 0; i < 4; ++i)
    digitalWrite(MOTOR_PINS[i], FULL_STEP_SEQUENCE[sequenceIndex][i]);
  positionSteps += direction;
}

const __FlashStringHelper *motionName() {
  switch (motion) {
    case Motion::FORWARD: return F("FORWARD");
    case Motion::BACKWARD: return F("BACKWARD");
    case Motion::HOMING: return F("HOMING");
    case Motion::POSITIONING: return F("POSITIONING");
    default: return F("STOPPED");
  }
}

void reportStatus() {
  Serial.print(F("STATUS position=")); Serial.print(positionSteps);
  Serial.print(F(" motion=")); Serial.print(motionName());
  Serial.print(F(" forward_speed=")); Serial.print(forwardSpeed);
  Serial.print(F(" reverse_speed=")); Serial.println(reverseSpeed);
}

void parseSpeed(const String &value, uint16_t &destination) {
  long parsed = value.toInt();
  if (parsed < 1 || parsed > MAX_SPEED) {
    Serial.print(F("ERR speed must be 1-")); Serial.println(MAX_SPEED);
    return;
  }
  destination = static_cast<uint16_t>(parsed);
  Serial.println(F("OK"));
}

void handleCommand(String command) {
  command.trim();
  command.toUpperCase();
  if (command == F("SET_HOME") || command == F("HOME")) {
    motion = Motion::STOPPED; releaseMotor(); positionSteps = 0;
    targetPositionSteps = 0; positionMovePending = false;
    Serial.println(F("OK home set")); reportStatus();
  } else if (command == F("FORWARD") || command == F("FWD")) {
    positionMovePending = false; holdActive = false; motion = Motion::FORWARD;
    continuousStartedMillis = millis(); Serial.println(F("OK forward"));
  } else if (command == F("BACKWARD") || command == F("REVERSE") || command == F("REV")) {
    positionMovePending = false; holdActive = false; motion = Motion::BACKWARD;
    continuousStartedMillis = millis(); Serial.println(F("OK backward"));
  } else if (command == F("STOP")) {
    positionMovePending = false; motion = Motion::STOPPED; releaseMotor();
    Serial.println(F("OK stopped")); reportStatus();
  } else if (command == F("HOLD")) {
    motion = Motion::STOPPED;
    for (uint8_t i = 0; i < 4; ++i)
      digitalWrite(MOTOR_PINS[i], FULL_STEP_SEQUENCE[sequenceIndex][i]);
    holdActive = true; holdStartedMillis = millis();
    Serial.println(F("OK holding")); reportStatus();
  } else if (command == F("RESUME")) {
    if (positionSteps == targetPositionSteps) {
      positionMovePending = false;
      Serial.println(F("OK move complete")); reportStatus();
    } else if (!positionMovePending) {
      Serial.println(F("ERR no paused move"));
    } else {
      holdActive = false;
      motion = Motion::POSITIONING;
      lastStepMicros = micros();
      Serial.print(F("OK resumed target=")); Serial.println(targetPositionSteps);
    }
  } else if (command == F("RETURN_HOME") || command == F("GOTO_HOME")) {
    positionMovePending = false; holdActive = false;
    if (positionSteps == 0) {
      motion = Motion::STOPPED; releaseMotor(); Serial.println(F("OK already home"));
    } else {
      motion = Motion::HOMING; Serial.println(F("OK returning home"));
    }
  } else if (command.startsWith(F("MOVE_REL "))) {
    long distance = command.substring(9).toInt();
    if (distance == 0 || distance < -1000000L || distance > 1000000L) {
      Serial.println(F("ERR move must be -1000000..-1 or 1..1000000"));
    } else if ((distance > 0 && positionSteps > LONG_MAX - distance) ||
               (distance < 0 && positionSteps < LONG_MIN - distance)) {
      Serial.println(F("ERR move would overflow position"));
    } else {
      targetPositionSteps = positionSteps + distance;
      positionMovePending = true; holdActive = false;
      motion = Motion::POSITIONING;
      lastStepMicros = micros();
      Serial.print(F("OK moving target=")); Serial.println(targetPositionSteps);
    }
  } else if (command.startsWith(F("SPEED_FWD "))) {
    parseSpeed(command.substring(10), forwardSpeed);
  } else if (command.startsWith(F("SPEED_REV "))) {
    parseSpeed(command.substring(10), reverseSpeed);
  } else if (command == F("STATUS")) {
    reportStatus();
  } else if (command.length()) {
    Serial.println(F("ERR unknown command"));
  }
}

void readSerial() {
  while (Serial.available()) {
    char incoming = static_cast<char>(Serial.read());
    if (incoming == '\n') {
      handleCommand(inputLine); inputLine = "";
    } else if (incoming != '\r' && inputLine.length() < 63) {
      inputLine += incoming;
    }
  }
}

void updateMotor() {
  if (holdActive && millis() - holdStartedMillis >= HOLD_TIMEOUT_MS) {
    releaseMotor();
    Serial.println(F("ERR hold timeout; motor released"));
  }
  if ((motion == Motion::FORWARD || motion == Motion::BACKWARD) &&
      millis() - continuousStartedMillis >= CONTINUOUS_TIMEOUT_MS) {
    motion = Motion::STOPPED; releaseMotor();
    Serial.println(F("ERR continuous motion timeout; motor released"));
  }
  if (motion == Motion::STOPPED) return;
  int8_t direction = 1;
  uint16_t speed = forwardSpeed;
  if (motion == Motion::BACKWARD || (motion == Motion::HOMING && positionSteps > 0) ||
      (motion == Motion::POSITIONING && positionSteps > targetPositionSteps)) {
    direction = -1; speed = reverseSpeed;
  }
  unsigned long now = micros();
  if (now - lastStepMicros < 1000000UL / speed) return;
  lastStepMicros = now;
  if ((direction > 0 && positionSteps == LONG_MAX) ||
      (direction < 0 && positionSteps == LONG_MIN)) {
    motion = Motion::STOPPED; releaseMotor();
    Serial.println(F("ERR position overflow; motor released"));
    return;
  }
  takeStep(direction);
  if (motion == Motion::HOMING && positionSteps == 0) {
    motion = Motion::STOPPED; releaseMotor();
    Serial.println(F("OK home reached")); reportStatus();
  } else if (motion == Motion::POSITIONING && positionSteps == targetPositionSteps) {
    motion = Motion::STOPPED; positionMovePending = false; releaseMotor();
    Serial.println(F("OK move complete")); reportStatus();
  }
}

void setup() {
  for (uint8_t pin : MOTOR_PINS) pinMode(pin, OUTPUT);
  releaseMotor(); inputLine.reserve(64); Serial.begin(115200);
  Serial.println(F("READY stepper controller")); reportStatus();
}

void loop() {
  readSerial();
  updateMotor();
}
