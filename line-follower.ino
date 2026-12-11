#include <math.h>

// ================================================================
// PINS
// ================================================================

const int STBY = 25;

const int PWMA = 14;
const int AIN1 = 27;
const int AIN2 = 26;

const int PWMB = 13;
const int BIN1 = 18;
const int BIN2 = 19;

const int SENSOR_PINS[3] = {32, 35, 34};
const int THRESHOLD[3] = {2720, 2750, 2550};
const int HYST = 80;

// ================================================================
// MOTOR RPM MATCHING & LINE TUNING
// ================================================================

// 0 = motors already match
// 1 = Left motor (A) spins faster than Right (B) -> boost Right by motorRatio
// 2 = Right motor (B) spins faster than Left (A) -> boost Left by motorRatio
const int FASTER_MOTOR = 1;
float motorRatio = 1.14f;     // e.g., 1.14 means slower motor needs ~14% more PWM for same RPM

int baseSpeed = 135;        // Keep <= (255 / motorRatio) so ratio stays accurate
int steerOffset = 60;       // Inner wheel reduction during line correction
int searchSpeed = 115;      // Recovery speed when line is lost

// Set true if higher ADC value means ON the line; false if LOWER means ON the line
const bool HIGHER_IS_LINE = true;

// ================================================================
// STATE
// ================================================================

int sensorState[3] = {0, 0, 0};
int lastLineSide = 0; // -1 = left, +1 = right, 0 = none

// ================================================================
// MOTOR CONTROL (WITH RPM RATIO COMPENSATION)
// ================================================================

void setMotor(int pwmPin, int in1Pin, int in2Pin, int pwm) {
  pwm = constrain(pwm, -255, 255);

  if (pwm > 0) {
    digitalWrite(in1Pin, HIGH);
    digitalWrite(in2Pin, LOW);
    ledcWrite(pwmPin, pwm);
  } else if (pwm < 0) {
    digitalWrite(in1Pin, LOW);
    digitalWrite(in2Pin, HIGH);
    ledcWrite(pwmPin, -pwm);
  } else {
    digitalWrite(in1Pin, LOW);
    digitalWrite(in2Pin, LOW);
    ledcWrite(pwmPin, 0);
  }
}

void applyRpmRatio(int &leftPWM, int &rightPWM) {
  if (motorRatio <= 1.0f || FASTER_MOTOR == 0) {
    leftPWM = constrain(leftPWM, -255, 255);
    rightPWM = constrain(rightPWM, -255, 255);
    return;
  }

  if (FASTER_MOTOR == 1) {
    // Left is faster -> boost Right to match Left's RPM
    rightPWM = (int)round(rightPWM * motorRatio);
  } else if (FASTER_MOTOR == 2) {
    // Right is faster -> boost Left to match Right's RPM
    leftPWM = (int)round(leftPWM * motorRatio);
  }

  leftPWM = constrain(leftPWM, -255, 255);
  rightPWM = constrain(rightPWM, -255, 255);
}

void driveMotors(int leftPWM, int rightPWM) {
  applyRpmRatio(leftPWM, rightPWM);
  setMotor(PWMA, AIN1, AIN2, leftPWM);
  setMotor(PWMB, BIN1, BIN2, rightPWM);
}

// ================================================================
// SENSOR READING
// ================================================================

void readSensors(int s[3]) {
  for (int i = 0; i < 3; i++) {
    long sum = 0;
    for (int k = 0; k < 4; k++) {
      sum += analogRead(SENSOR_PINS[i]);
    }
    int raw = sum / 4;

    bool active;
    if (HIGHER_IS_LINE) {
      int cutoff = sensorState[i] ? (THRESHOLD[i] - HYST) : (THRESHOLD[i] + HYST);
      active = (raw > cutoff);
    } else {
      int cutoff = sensorState[i] ? (THRESHOLD[i] + HYST) : (THRESHOLD[i] - HYST);
      active = (raw < cutoff);
    }

    sensorState[i] = active ? 1 : 0;
    s[i] = sensorState[i];
  }
}

// ================================================================
// LINE FOLLOWER
// ================================================================

void followLine() {
  int s[3];
  readSensors(s);

  int leftOn  = s[0];
  int midOn   = s[1];
  int rightOn = s[2];

  // Centered on line
  if (!leftOn && midOn && !rightOn) {
    driveMotors(baseSpeed, baseSpeed);
    return;
  }

  // Line is toward the right -> steer right
  if (!leftOn && rightOn) {
    lastLineSide = 1;
    driveMotors(baseSpeed, baseSpeed - steerOffset);
    return;
  }

  // Line is toward the left -> steer left
  if (leftOn && !rightOn) {
    lastLineSide = -1;
    driveMotors(baseSpeed - steerOffset, baseSpeed);
    return;
  }

  // Wide line / crossing -> go straight
  if (leftOn && rightOn) {
    driveMotors(baseSpeed, baseSpeed);
    return;
  }

  // All sensors off line (0, 0, 0) -> recover toward last seen side
  if (lastLineSide > 0) {
    driveMotors(searchSpeed, -searchSpeed / 2);
  } else if (lastLineSide < 0) {
    driveMotors(-searchSpeed / 2, searchSpeed);
  } else {
    driveMotors(baseSpeed / 2, baseSpeed / 2);
  }
}

// ================================================================
// SETUP & LOOP
// ================================================================

void setup() {
  Serial.begin(115200);

  pinMode(STBY, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);

  ledcAttach(PWMA, 5000, 8);
  ledcAttach(PWMB, 5000, 8);

  analogReadResolution(12);
  digitalWrite(STBY, HIGH);
  driveMotors(0, 0);
}

void loop() {
  followLine();
  delay(5);
}
