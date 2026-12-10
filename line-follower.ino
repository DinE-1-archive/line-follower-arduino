
 // =========================================================================
 // 2WD Autonomous Corridor Maze Solver
 // Motor ratio calibration: 1.14
 //
 // ORIGINAL MAZE LOGIC PRESERVED.
 //
 // Improvements:
 //  - 4x ADC average + hysteresis filtering
 //  - Sustained side-wall nudging
 //  - Adaptive steering trim
 //  - Balanced pivot movements
 //  - Sensor-guarded pivots for thin-tape detection
 //  - Central motor ratio compensation
 // =========================================================================

const int STBY    = 25;
const int LED_PIN = 2;

// ---------------- MOTOR PINS ----------------

const int PWMA = 14;
const int AIN1 = 27;
const int AIN2 = 26;

const int PWMB = 13;
const int BIN1 = 18;
const int BIN2 = 19;

// ---------------- SENSOR PINS ----------------

// Left, Center, Right TCRT5000
const int SENSOR_PINS[3] = {32, 35, 34};

const int THRESHOLD[3] = {
  2720, 2750, 2550
};

// ---------------- IMPROVEMENT SWITCHES ----------------

const bool USE_FILTER          = true;
const bool USE_SUSTAINED_NUDGE = true;
const bool USE_ADAPTIVE_TRIM   = true;
const bool USE_PIVOT_TRIM      = true;
const bool USE_PIVOT_GUARD     = true;
const bool DEBUG_SERIAL        = false;

// ---------------- CALIBRATION PARAMETERS ----------------

// Your tested motor calibration.
// Ratio = Left PWM / Right PWM.
float motorRatio = 1.14;

// Forward cruise PWM
int baseSpeed = 140;

// Pivot PWM
int sweepSpeed = 125;

// Old fixed trim replaced by motorRatio
int leftTrim = 0;

// Turn timings
int turn90Ms = 265;
int bigTurnMs = 570;

// Side correction duration
int nudgeMs = 35;

// ---------------- TUNING PARAMETERS ----------------

int extraBackFirstMs  = 30;
int extraBackSecondMs = 55;

int guardBackPwm = 110;

int HYST = 80;

int nudgeMaxMs = 150;

int clearResetMs = 600;

const int TRIM_LIMIT = 10;

// ---------------- INTERNAL STATE ----------------

int wallHitCount = 0;

unsigned long lastTurnEnd = 0;

int trimAdapt = 0;

// Adaptive trim remains independent of motor ratio.
inline int trim() {
  return leftTrim +
         (USE_ADAPTIVE_TRIM ? trimAdapt : 0);
}

// =========================================================================
// SETUP
// =========================================================================

void setup() {

  if (DEBUG_SERIAL) {
    Serial.begin(115200);
  }

  pinMode(LED_PIN, OUTPUT);

  pinMode(STBY, OUTPUT);

  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);

  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);

  // ESP32 LEDC PWM
  ledcAttach(PWMA, 5000, 8);
  ledcAttach(PWMB, 5000, 8);

  analogReadResolution(12);

  digitalWrite(STBY, HIGH);

  digitalWrite(LED_PIN, HIGH);
  delay(200);

  digitalWrite(LED_PIN, LOW);

  delay(1000);

  lastTurnEnd = millis();
}

// =========================================================================
// MAIN LOOP
// =========================================================================

void loop() {

  int s[3];

  readSensors(s);

  // Reset 2-hit counter after inactivity
  if (
    wallHitCount > 0 &&
    millis() - lastTurnEnd > (unsigned long)clearResetMs
  ) {
    wallHitCount = 0;
  }

  // =====================================================================
  // 1. OPEN WHITE CORRIDOR
  // =====================================================================

  if (s[0] == 0 && s[1] == 0 && s[2] == 0) {

    driveMotors(
      baseSpeed + trim(),
      baseSpeed
    );

    return;
  }

  // =====================================================================
  // 2. OPTIONAL SECOND SENSOR READ
  // =====================================================================

  if (!USE_FILTER) {

    int s2[3];

    delay(12);

    readSensors(s2);

    for (int i = 0; i < 3; i++) {
      s[i] = s[i] | s2[i];
    }
  }

  // =====================================================================
  // 3. FRONT WALL HIT
  // =====================================================================

  if (frontBlocked(s)) {

    wallHitCount++;

    driveMotors(0, 0);

    delay(25);

    int extraBackMs =
      (wallHitCount >= 2)
      ? extraBackSecondMs
      : extraBackFirstMs;

    unsigned long t0 = millis();

    while (millis() - t0 < 250) {

      driveMotors(
        -120 - trim(),
        -120
      );

      readSensors(s);

      if (
        s[0] == 0 &&
        s[1] == 0 &&
        s[2] == 0
      ) {

        delay(extraBackMs);

        break;
      }

      delay(2);
    }

    driveMotors(0, 0);

    delay(25);

    if (DEBUG_SERIAL) {

      Serial.print("WALL hit#");
      Serial.print(wallHitCount);

      Serial.print(" trimAdapt=");
      Serial.println(trimAdapt);
    }

    if (wallHitCount >= 2) {

      pivotTurn(bigTurnMs, true);

      wallHitCount = 0;

    } else {

      pivotTurn(turn90Ms, false);
    }

    lastTurnEnd = millis();

    return;
  }

  // =====================================================================
  // 4. SINGLE SIDE-WALL GRAZE
  // =====================================================================

  if (s[0] == 1 && s[2] == 0) {
    nudge(true);
    return;
  }

  if (s[2] == 1 && s[0] == 0) {
    nudge(false);
    return;
  }
}

// =========================================================================
// FRONT BLOCK DETECTION
// =========================================================================

bool frontBlocked(const int s[3]) {

  return (
    s[1] == 1 ||
    (s[0] + s[1] + s[2] >= 2)
  );
}

// =========================================================================
// SIDE-WALL NUDGE
// =========================================================================

void nudge(bool steerRight) {

  int idx = steerRight ? 0 : 2;

  if (USE_ADAPTIVE_TRIM) {

    trimAdapt = constrain(
      trimAdapt + (steerRight ? 1 : -1),
      -TRIM_LIMIT,
      TRIM_LIMIT
    );
  }

  if (USE_SUSTAINED_NUDGE) {

    int s[3];

    unsigned long t0 = millis();

    while (
      millis() - t0 <
      (unsigned long)nudgeMaxMs
    ) {

      if (steerRight) {
        driveMotors(baseSpeed + trim(), 45);
      } else {
        driveMotors(45, baseSpeed);
      }

      delay(2);

      readSensors(s);

      if (frontBlocked(s)) {
        return;
      }

      if (!s[idx]) {
        break;
      }
    }
  }

  if (steerRight) {
    driveMotors(baseSpeed + trim(), 45);
  } else {
    driveMotors(45, baseSpeed);
  }

  delay(nudgeMs);
}

// =========================================================================
// SENSOR READING
// =========================================================================

void readSensors(int s[3]) {

  static bool state[3] = {
    false, false, false
  };

  for (int i = 0; i < 3; i++) {

    if (!USE_FILTER) {

      s[i] =
        (analogRead(SENSOR_PINS[i]) > THRESHOLD[i])
        ? 1 : 0;

      continue;
    }

    long sum = 0;

    for (int k = 0; k < 4; k++) {
      sum += analogRead(SENSOR_PINS[i]);
    }

    int v = sum / 4;

    if (state[i]) {
      state[i] = (v > THRESHOLD[i] - HYST);
    } else {
      state[i] = (v > THRESHOLD[i] + HYST);
    }

    s[i] = state[i] ? 1 : 0;
  }
}

// =========================================================================
// MOTOR CONTROL WITH 1.14 CALIBRATION
// =========================================================================

void driveMotors(int leftPWM, int rightPWM) {

  // Apply the ratio while keeping the faster motor
  // at the originally requested PWM.
  //
  // Example:
  // motorRatio = 1.14
  // left command  = 140
  // right command = 140
  //
  // Actual outputs:
  // left  = 140
  // right = 123
  //
  // This keeps the left/right output ratio at 1.14.

  if (motorRatio >= 1.0) {

    rightPWM = (int)round(
      rightPWM / motorRatio
    );

  } else {

    leftPWM = (int)round(
      leftPWM * motorRatio
    );
  }

  leftPWM = constrain(leftPWM, -255, 255);

  rightPWM = constrain(rightPWM, -255, 255);

  // LEFT MOTOR

  if (leftPWM >= 0) {

    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);

    ledcWrite(PWMA, leftPWM);

  } else {

    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, HIGH);

    ledcWrite(PWMA, -leftPWM);
  }

  // RIGHT MOTOR

  if (rightPWM >= 0) {

    digitalWrite(BIN1, HIGH);
    digitalWrite(BIN2, LOW);

    ledcWrite(PWMB, rightPWM);

  } else {

    digitalWrite(BIN1, LOW);
    digitalWrite(BIN2, HIGH);

    ledcWrite(PWMB, -rightPWM);
  }
}

// =========================================================================
// GUARDED PIVOT TURN
// =========================================================================

void pivotTurn(int durationMs, bool oppositeDir) {

  int l = sweepSpeed;
  int r = sweepSpeed;

  if (USE_PIVOT_TRIM) {

    l = sweepSpeed + leftTrim / 2;

    r = sweepSpeed - leftTrim / 2;
  }

  if (!USE_PIVOT_GUARD) {

    if (oppositeDir) {
      driveMotors(-l, r);
    } else {
      driveMotors(l, -r);
    }

    delay(durationMs);

    driveMotors(0, 0);

    delay(30);

    return;
  }

  int s[3];

  unsigned long needUs =
    (unsigned long)durationMs * 1000UL;

  unsigned long maxUs =
    needUs * 3UL + 150000UL;

  unsigned long rotUs = 0;

  unsigned long startUs = micros();

  unsigned long last = startUs;

  bool rotating = false;

  while (
    rotUs < needUs &&
    (micros() - startUs) < maxUs
  ) {

    unsigned long now = micros();

    if (rotating) {
      rotUs += (now - last);
    }

    last = now;

    readSensors(s);

    if (s[0] || s[1] || s[2]) {

      rotating = false;

      driveMotors(
        -guardBackPwm - trim(),
        -guardBackPwm
      );

    } else {

      rotating = true;

      if (oppositeDir) {
        driveMotors(-l, r);
      } else {
        driveMotors(l, -r);
      }
    }
  }

  driveMotors(0, 0);

  delay(30);
}

