
#include <WiFi.h>
#include <WebServer.h>
#include <math.h>

// ================================================================
// WIFI
// ================================================================

const char* AP_SSID = "Robot-Control";
const char* AP_PASSWORD = "robot123";

WebServer server(80);

// ================================================================
// PINS
// ================================================================

const int STBY = 25;
const int LED_PIN = 2;

const int PWMA = 14;
const int AIN1 = 27;
const int AIN2 = 26;

const int PWMB = 13;
const int BIN1 = 18;
const int BIN2 = 19;

const int SENSOR_PINS[3] = {32, 35, 34};

const int THRESHOLD[3] = {2720, 2750, 2550};

// ================================================================
// CONFIGURATION - NOW CHANGEABLE FROM WEB PAGE
// ================================================================

bool USE_FILTER = true;
bool USE_SUSTAINED_NUDGE = true;
bool USE_ADAPTIVE_TRIM = true;
bool USE_PIVOT_TRIM = true;
bool USE_PIVOT_GUARD = true;

float motorRatio = 1.14;

int baseSpeed = 140;
int sweepSpeed = 125;
int leftTrim = 0;

int turn90Ms = 265;
int bigTurnMs = 570;
int nudgeMs = 35;

int extraBackFirstMs = 30;
int extraBackSecondMs = 55;
int guardBackPwm = 110;

int HYST = 80;
int nudgeMaxMs = 150;
int clearResetMs = 600;

const int TRIM_LIMIT = 10;

// ================================================================
// ROBOT MODES
// ================================================================

enum RobotMode {
  STOPPED,
  AUTO,
  MANUAL,
  DEBUG
};

RobotMode robotMode = STOPPED;

unsigned long lastManualCommand = 0;
const unsigned long MANUAL_TIMEOUT = 500;

int manualLeft = 0;
int manualRight = 0;

bool stopRequested = false;

// Debug actions:
// 0 = none
// 1 = nudge right
// 2 = nudge left
// 3 = normal pivot
// 4 = opposite pivot

int pendingDebugAction = 0;

// ================================================================
// INTERNAL STATE
// ================================================================

int wallHitCount = 0;
unsigned long lastTurnEnd = 0;
int trimAdapt = 0;

int sensorRaw[3] = {0, 0, 0};
int sensorState[3] = {0, 0, 0};

int actualLeftPWM = 0;
int actualRightPWM = 0;

String lastEvent = "Robot initialized";

// Event history
const int LOG_SIZE = 25;
String eventLog[LOG_SIZE];
int logIndex = 0;
int logCount = 0;

// ================================================================
// WEB PAGE
// ================================================================

const char webpage[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Robot Debugger</title>

<style>
body {
  background:#10141c;
  color:#eee;
  font-family:Arial,sans-serif;
  margin:0;
  padding:15px;
}
h2 { margin-top:5px; }
.card {
  background:#1d2532;
  border-radius:12px;
  padding:15px;
  margin-bottom:14px;
}
.grid {
  display:grid;
  grid-template-columns:repeat(3,1fr);
  gap:8px;
}
.sensor {
  text-align:center;
  background:#303b4c;
  border-radius:9px;
  padding:12px 4px;
}
.value {
  font-size:24px;
  font-weight:bold;
  margin:7px 0;
}
button {
  border:0;
  border-radius:9px;
  padding:14px;
  font-size:15px;
  font-weight:bold;
  color:white;
  background:#3c526e;
  cursor:pointer;
  touch-action:none;
}
button:active { opacity:.65; }
.green { background:#16844a; }
.red { background:#bd3434; }
.blue { background:#2768b5; }
.orange { background:#b8751e; }
.controls {
  display:grid;
  grid-template-columns:repeat(3,1fr);
  gap:8px;
}
.controls button { min-height:58px; }
.small {
  font-size:12px;
  color:#aab5c5;
}
.status {
  font-size:20px;
  font-weight:bold;
}
input[type=range] { width:100%; }
input[type=number] {
  width:75px;
  padding:7px;
  background:#303b4c;
  color:white;
  border:0;
  border-radius:5px;
}
label {
  display:flex;
  justify-content:space-between;
  align-items:center;
  margin:12px 0;
}
.log {
  height:180px;
  overflow-y:auto;
  background:#080c12;
  padding:10px;
  border-radius:8px;
  font-family:monospace;
  font-size:12px;
  white-space:pre-wrap;
}
.row {
  display:flex;
  gap:8px;
  flex-wrap:wrap;
}
.row button { flex:1; }
</style>
</head>

<body>

<h2>🤖 Robot Debugger</h2>

<div class="card">
  <div class="small">ROBOT MODE</div>
  <div class="status" id="mode">STOPPED</div>
  <div class="small" id="event">Waiting...</div>
  <br>
  <div class="row">
    <button class="green" onclick="request('/api/start')">START AUTO</button>
    <button class="red" onclick="stopRobot()">STOP</button>
  </div>
</div>

<div class="card">
  <h3>Sensor readings</h3>
  <div class="grid">
    <div class="sensor">
      LEFT
      <div class="value" id="raw0">0</div>
      <div id="state0">CLEAR</div>
    </div>
    <div class="sensor">
      CENTER
      <div class="value" id="raw1">0</div>
      <div id="state1">CLEAR</div>
    </div>
    <div class="sensor">
      RIGHT
      <div class="value" id="raw2">0</div>
      <div id="state2">CLEAR</div>
    </div>
  </div>
  <p class="small">Raw ADC readings and filtered line detection.</p>
</div>

<div class="card">
  <h3>Motor information</h3>
  <p>Left PWM: <b id="leftPWM">0</b></p>
  <p>Right PWM: <b id="rightPWM">0</b></p>
  <p>Wall hit count: <b id="hits">0</b></p>
  <p>Adaptive trim: <b id="trim">0</b></p>
  <p>Motor ratio: <b id="ratioDisplay">1.14</b></p>
</div>

<div class="card">
  <h3>Manual control</h3>
  <p class="small">Hold a direction button to move. Release to stop.</p>

  <div class="controls">
    <div></div>
    <button class="blue" id="forward">▲</button>
    <div></div>

    <button class="blue" id="left">◀</button>
    <button class="red" onclick="stopRobot()">STOP</button>
    <button class="blue" id="right">▶</button>

    <div></div>
    <button class="blue" id="backward">▼</button>
    <div></div>
  </div>

  <p class="small">Manual commands expire automatically after 500 ms.</p>
</div>

<div class="card">
  <h3>Motor test</h3>
  <label>Test PWM <b id="speedLabel">100</b></label>
  <input type="range" min="0" max="200" value="100"
    id="testSpeed" oninput="speedLabel.innerText=this.value">

  <div class="row">
    <button class="orange" onclick="motorTest('left')">TEST LEFT</button>
    <button class="orange" onclick="motorTest('right')">TEST RIGHT</button>
  </div>
</div>

<div class="card">
  <h3>Function debugger</h3>
  <p class="small">Runs the existing correction and pivot functions.</p>
  <div class="row">
    <button class="orange" onclick="debugAction('nudgeRight')">NUDGE RIGHT</button>
    <button class="orange" onclick="debugAction('nudgeLeft')">NUDGE LEFT</button>
  </div>
  <br>
  <div class="row">
    <button class="orange" onclick="debugAction('pivot')">PIVOT 90°</button>
    <button class="orange" onclick="debugAction('pivot180')">PIVOT 180°</button>
  </div>
</div>

<div class="card">
  <h3>Line follower settings</h3>

  <label>
    Base speed
    <input type="number" id="base" min="0" max="255" value="140">
  </label>

  <label>
    Pivot speed
    <input type="number" id="sweep" min="0" max="255" value="125">
  </label>

  <label>
    Motor ratio
    <input type="number" id="ratio" min="0.5" max="2"
      step="0.01" value="1.14">
  </label>

  <label>
    90° turn duration (ms)
    <input type="number" id="turn90" min="50" max="2000" value="265">
  </label>

  <label>
    180° turn duration (ms)
    <input type="number" id="turn180" min="50" max="3000" value="570">
  </label>

  <button class="green" onclick="saveSettings()">SAVE SETTINGS</button>
</div>

<div class="card">
  <h3>Algorithm switches</h3>

  <label>Sensor filter
    <input type="checkbox" id="filter" checked>
  </label>

  <label>Sustained nudge
    <input type="checkbox" id="nudge" checked>
  </label>

  <label>Adaptive trim
    <input type="checkbox" id="adaptive" checked>
  </label>

  <label>Pivot trim
    <input type="checkbox" id="pivotTrim" checked>
  </label>

  <label>Pivot sensor guard
    <input type="checkbox" id="guard" checked>
  </label>

  <button class="green" onclick="saveSettings()">APPLY SWITCHES</button>
</div>

<div class="card">
  <h3>Serial-style event log</h3>
  <div class="log" id="logs">Connecting...</div>
  <br>
  <button onclick="refreshLogs()">REFRESH LOG</button>
</div>

<script>
async function request(url) {
  try {
    return await fetch(url, {cache:'no-store'});
  } catch(e) {
    console.log(e);
  }
}

function stopRobot() {
  request('/api/stop');
}

async function sendManual(left,right) {
  request('/api/manual?left='+left+'&right='+right);
}

function holdButton(id,left,right) {
  const b = document.getElementById(id);

  const start = (e) => {
    e.preventDefault();
    request('/api/manualMode');
    sendManual(left,right);
    b._timer = setInterval(() => sendManual(left,right),150);
  };

  const end = (e) => {
    if(e) e.preventDefault();
    clearInterval(b._timer);
    request('/api/stop');
  };

  b.addEventListener('pointerdown',start);
  b.addEventListener('pointerup',end);
  b.addEventListener('pointercancel',end);
  b.addEventListener('lostpointercapture',end);
  b.addEventListener('contextmenu',e=>e.preventDefault());
}

holdButton('forward',140,140);
holdButton('backward',-100,-100);
holdButton('left',-100,100);
holdButton('right',100,-100);

function motorTest(which) {
  const s = Number(document.getElementById('testSpeed').value);
  const l = which==='left' ? s : 0;
  const r = which==='right' ? s : 0;
  request('/api/manualMode');
  sendManual(l,r);
  setTimeout(stopRobot,700);
}

function debugAction(name) {
  request('/api/action?name='+name);
}

async function saveSettings() {
  const p = new URLSearchParams();

  p.set('base',document.getElementById('base').value);
  p.set('sweep',document.getElementById('sweep').value);
  p.set('ratio',document.getElementById('ratio').value);
  p.set('turn90',document.getElementById('turn90').value);
  p.set('turn180',document.getElementById('turn180').value);

  p.set('filter',+document.getElementById('filter').checked);
  p.set('nudge',+document.getElementById('nudge').checked);
  p.set('adaptive',+document.getElementById('adaptive').checked);
  p.set('pivotTrim',+document.getElementById('pivotTrim').checked);
  p.set('guard',+document.getElementById('guard').checked);

  await request('/api/settings?'+p.toString());
}

async function refreshStatus() {
  try {
    const r = await fetch('/api/status',{cache:'no-store'});
    const d = await r.json();

    document.getElementById('mode').innerText=d.mode;
    document.getElementById('event').innerText=d.event;

    for(let i=0;i<3;i++) {
      document.getElementById('raw'+i).innerText=d.raw[i];
      document.getElementById('state'+i).innerText=
        d.sensors[i] ? 'LINE' : 'CLEAR';
    }

    document.getElementById('leftPWM').innerText=d.leftPWM;
    document.getElementById('rightPWM').innerText=d.rightPWM;
    document.getElementById('hits').innerText=d.hits;
    document.getElementById('trim').innerText=d.trim;
    document.getElementById('ratioDisplay').innerText=d.ratio;
  } catch(e) {}
}

async function refreshLogs() {
  try {
    const r = await fetch('/api/logs',{cache:'no-store'});
    const d = await r.json();
    document.getElementById('logs').innerText=d.join('\n');
    document.getElementById('logs').scrollTop=999999;
  } catch(e) {}
}

setInterval(refreshStatus,250);
setInterval(refreshLogs,1200);
refreshStatus();
refreshLogs();
</script>

</body>
</html>
)rawliteral";

// ================================================================
// EVENT LOGGING
// ================================================================

void logEvent(const String &message) {
  lastEvent = message;

  Serial.println(message);

  eventLog[logIndex] = String(millis()) + "ms: " + message;
  logIndex = (logIndex + 1) % LOG_SIZE;

  if (logCount < LOG_SIZE) logCount++;
}

// ================================================================
// HELPERS
// ================================================================

int trim() {
  return leftTrim + (USE_ADAPTIVE_TRIM ? trimAdapt : 0);
}

bool routineActive() {
  return robotMode == AUTO || robotMode == DEBUG;
}

void delayResponsive(unsigned long duration) {
  unsigned long start = millis();

  while (millis() - start < duration) {
    serviceWeb();
    if (!routineActive()) return;
    delay(2);
  }
}

// ================================================================
// MOTOR CONTROL
// Same central motor function used by all modes
// ================================================================

void driveMotors(int leftPWM, int rightPWM) {

  if (motorRatio >= 1.0) {
    rightPWM = (int)round(rightPWM / motorRatio);
  } else {
    leftPWM = (int)round(leftPWM * motorRatio);
  }

  leftPWM = constrain(leftPWM, -255, 255);
  rightPWM = constrain(rightPWM, -255, 255);

  actualLeftPWM = leftPWM;
  actualRightPWM = rightPWM;

  if (leftPWM >= 0) {
    digitalWrite(AIN1, HIGH);
    digitalWrite(AIN2, LOW);
    ledcWrite(PWMA, leftPWM);
  } else {
    digitalWrite(AIN1, LOW);
    digitalWrite(AIN2, HIGH);
    ledcWrite(PWMA, -leftPWM);
  }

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

// ================================================================
// SENSOR READING
// ================================================================

void readSensors(int s[3]) {

  for (int i = 0; i < 3; i++) {

    if (!USE_FILTER) {
      sensorRaw[i] = analogRead(SENSOR_PINS[i]);
      sensorState[i] =
        sensorRaw[i] > THRESHOLD[i] ? 1 : 0;

      s[i] = sensorState[i];
      continue;
    }

    long sum = 0;

    for (int k = 0; k < 4; k++) {
      sum += analogRead(SENSOR_PINS[i]);
    }

    int v = sum / 4;
    sensorRaw[i] = v;

    if (sensorState[i]) {
      sensorState[i] = v > THRESHOLD[i] - HYST;
    } else {
      sensorState[i] = v > THRESHOLD[i] + HYST;
    }

    s[i] = sensorState[i];
  }
}

// ================================================================
// FRONT DETECTION
// ================================================================

bool frontBlocked(const int s[3]) {
  return (
    s[1] == 1 ||
    (s[0] + s[1] + s[2] >= 2)
  );
}

// ================================================================
// NUDGE
// ================================================================

void nudge(bool steerRight) {

  if (!routineActive()) return;

  int idx = steerRight ? 0 : 2;

  if (USE_ADAPTIVE_TRIM) {
    trimAdapt = constrain(
      trimAdapt + (steerRight ? 1 : -1),
      -TRIM_LIMIT,
      TRIM_LIMIT
    );
  }

  logEvent(steerRight ? "NUDGE RIGHT" : "NUDGE LEFT");

  if (USE_SUSTAINED_NUDGE) {

    int s[3];
    unsigned long t0 = millis();

    while (
      millis() - t0 < (unsigned long)nudgeMaxMs
    ) {
      serviceWeb();
      if (!routineActive()) return;

      if (steerRight) {
        driveMotors(baseSpeed + trim(), 45);
      } else {
        driveMotors(45, baseSpeed);
      }

      readSensors(s);

      if (frontBlocked(s)) return;
      if (!s[idx]) break;

      delay(2);
    }
  }

  if (!routineActive()) return;

  if (steerRight) {
    driveMotors(baseSpeed + trim(), 45);
  } else {
    driveMotors(45, baseSpeed);
  }

  delayResponsive(nudgeMs);
}

// ================================================================
// PIVOT
// ================================================================

void pivotTurn(int durationMs, bool oppositeDir) {

  if (!routineActive()) return;

  int l = sweepSpeed;
  int r = sweepSpeed;

  if (USE_PIVOT_TRIM) {
    l = sweepSpeed + leftTrim / 2;
    r = sweepSpeed - leftTrim / 2;
  }

  logEvent(oppositeDir ? "PIVOT 180" : "PIVOT 90");

  if (!USE_PIVOT_GUARD) {

    if (oppositeDir) {
      driveMotors(-l, r);
    } else {
      driveMotors(l, -r);
    }

    delayResponsive(durationMs);
    driveMotors(0, 0);
    delayResponsive(30);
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
    serviceWeb();
    if (!routineActive()) break;

    unsigned long now = micros();

    if (rotating) rotUs += now - last;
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

    delay(1);
  }

  driveMotors(0, 0);
  delayResponsive(30);
}

// ================================================================
// LINE FOLLOWING LOOP
// ================================================================

void lineFollowerStep() {

  int s[3];
  readSensors(s);

  if (
    wallHitCount > 0 &&
    millis() - lastTurnEnd > (unsigned long)clearResetMs
  ) {
    wallHitCount = 0;
  }

  // Open white corridor
  if (s[0] == 0 && s[1] == 0 && s[2] == 0) {
    driveMotors(baseSpeed + trim(), baseSpeed);
    return;
  }

  // Optional second sensor read
  if (!USE_FILTER) {
    int s2[3];
    delayResponsive(12);
    if (!routineActive()) return;

    readSensors(s2);

    for (int i = 0; i < 3; i++) {
      s[i] = s[i] | s2[i];
    }
  }

  // Front wall
  if (frontBlocked(s)) {

    wallHitCount++;

    logEvent("FRONT BLOCKED");

    driveMotors(0, 0);
    delayResponsive(25);

    if (!routineActive()) return;

    int extraBackMs =
      wallHitCount >= 2
      ? extraBackSecondMs
      : extraBackFirstMs;

    unsigned long t0 = millis();

    while (millis() - t0 < 250) {

      serviceWeb();
      if (!routineActive()) return;

      driveMotors(-120 - trim(), -120);

      readSensors(s);

      if (s[0] == 0 && s[1] == 0 && s[2] == 0) {
        delayResponsive(extraBackMs);
        break;
      }

      delay(2);
    }

    if (!routineActive()) return;

    driveMotors(0, 0);
    delayResponsive(25);

    if (!routineActive()) return;

    if (wallHitCount >= 2) {
      pivotTurn(bigTurnMs, true);
      wallHitCount = 0;
    } else {
      pivotTurn(turn90Ms, false);
    }

    lastTurnEnd = millis();
    return;
  }

  // Side grazes
  if (s[0] == 1 && s[2] == 0) {
    nudge(true);
    return;
  }

  if (s[2] == 1 && s[0] == 0) {
    nudge(false);
    return;
  }
}

// ================================================================
// WEB API
// ================================================================

String modeName() {
  switch (robotMode) {
    case AUTO: return "AUTO";
    case MANUAL: return "MANUAL";
    case DEBUG: return "DEBUG";
    default: return "STOPPED";
  }
}

void stopRobot() {
  robotMode = STOPPED;
  pendingDebugAction = 0;
  manualLeft = 0;
  manualRight = 0;
  driveMotors(0, 0);
  logEvent("STOPPED");
}

void handleStatus() {

  // Take a fresh reading when the webpage requests status
  int s[3];
  readSensors(s);

  String json = "{";

  json += "\"mode\":\"" + modeName() + "\",";
  json += "\"event\":\"" + lastEvent + "\",";

  json += "\"raw\":[";
  for (int i = 0; i < 3; i++) {
    if (i) json += ",";
    json += String(sensorRaw[i]);
  }

  json += "],\"sensors\":[";
  for (int i = 0; i < 3; i++) {
    if (i) json += ",";
    json += String(sensorState[i]);
  }

  json += "],";

  json += "\"leftPWM\":" + String(actualLeftPWM) + ",";
  json += "\"rightPWM\":" + String(actualRightPWM) + ",";
  json += "\"hits\":" + String(wallHitCount) + ",";
  json += "\"trim\":" + String(trimAdapt) + ",";
  json += "\"ratio\":" + String(motorRatio, 2);

  json += "}";

  server.send(200, "application/json", json);
}

void handleLogs() {

  String json = "[";

  for (int i = 0; i < logCount; i++) {
    int index = (logIndex - logCount + i + LOG_SIZE) % LOG_SIZE;

    if (i) json += ",";

    String line = eventLog[index];
    line.replace("\\", "\\\\");
    line.replace("\"", "\\\"");
    line.replace("\n", " ");

    json += "\"" + line + "\"";
  }

  json += "]";

  server.send(200, "application/json", json);
}

void setupWebServer() {

  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html", webpage);
  });

  server.on("/api/start", HTTP_GET, []() {
    pendingDebugAction = 0;
    wallHitCount = 0;
    robotMode = AUTO;
    stopRequested = false;
    driveMotors(0, 0);
    logEvent("AUTONOMOUS MODE STARTED");
    server.send(200, "text/plain", "AUTO");
  });

  server.on("/api/stop", HTTP_GET, []() {
    stopRobot();
    server.send(200, "text/plain", "STOPPED");
  });

  server.on("/api/manualMode", HTTP_GET, []() {
    pendingDebugAction = 0;
    robotMode = MANUAL;
    lastManualCommand = millis();
    driveMotors(0, 0);
    logEvent("MANUAL MODE");
    server.send(200, "text/plain", "MANUAL");
  });

  server.on("/api/manual", HTTP_GET, []() {
    robotMode = MANUAL;

    manualLeft = constrain(server.arg("left").toInt(), -255, 255);
    manualRight = constrain(server.arg("right").toInt(), -255, 255);

    lastManualCommand = millis();

    driveMotors(manualLeft, manualRight);

    server.send(200, "text/plain", "OK");
  });

  server.on("/api/action", HTTP_GET, []() {

    String name = server.arg("name");

    if (robotMode != STOPPED) {
      server.send(409, "text/plain", "Stop robot before debug action");
      return;
    }

    if (name == "nudgeRight") pendingDebugAction = 1;
    else if (name == "nudgeLeft") pendingDebugAction = 2;
    else if (name == "pivot") pendingDebugAction = 3;
    else if (name == "pivot180") pendingDebugAction = 4;
    else {
      server.send(400, "text/plain", "Unknown action");
      return;
    }

    robotMode = DEBUG;
    logEvent("DEBUG ACTION: " + name);
    server.send(200, "text/plain", "DEBUG");
  });

  server.on("/api/settings", HTTP_GET, []() {

    if (server.hasArg("base"))
      baseSpeed = constrain(server.arg("base").toInt(), 0, 255);

    if (server.hasArg("sweep"))
      sweepSpeed = constrain(server.arg("sweep").toInt(), 0, 255);

    if (server.hasArg("ratio")) {
      float v = server.arg("ratio").toFloat();
      if (v >= 0.5 && v <= 2.0) motorRatio = v;
    }

    if (server.hasArg("turn90"))
      turn90Ms = constrain(server.arg("turn90").toInt(), 50, 2000);

    if (server.hasArg("turn180"))
      bigTurnMs = constrain(server.arg("turn180").toInt(), 50, 3000);

    if (server.hasArg("filter"))
      USE_FILTER = server.arg("filter") == "1";

    if (server.hasArg("nudge"))
      USE_SUSTAINED_NUDGE = server.arg("nudge") == "1";

    if (server.hasArg("adaptive"))
      USE_ADAPTIVE_TRIM = server.arg("adaptive") == "1";

    if (server.hasArg("pivotTrim"))
      USE_PIVOT_TRIM = server.arg("pivotTrim") == "1";

    if (server.hasArg("guard"))
      USE_PIVOT_GUARD = server.arg("guard") == "1";

    logEvent("SETTINGS UPDATED");
    server.send(200, "text/plain", "SETTINGS SAVED");
  });

  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/api/logs", HTTP_GET, handleLogs);

  server.begin();
}

// ================================================================
// SERVICE WEB REQUESTS
// ================================================================

void serviceWeb() {

  server.handleClient();

  if (
    robotMode == MANUAL &&
    millis() - lastManualCommand > MANUAL_TIMEOUT
  ) {
    manualLeft = 0;
    manualRight = 0;
    driveMotors(0, 0);
    robotMode = STOPPED;
    logEvent("MANUAL COMMAND TIMEOUT");
  }
}

// ================================================================
// SETUP
// ================================================================

void setup() {

  Serial.begin(115200);

  pinMode(LED_PIN, OUTPUT);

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

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASSWORD);

  setupWebServer();

  lastTurnEnd = millis();

  logEvent("ROBOT READY");
  logEvent("Connect to Robot-Control");
  logEvent("Open http://192.168.4.1");
}

// ================================================================
// MAIN LOOP
// ================================================================

void loop() {

  serviceWeb();

  // Always update sensor readings, regardless of mode
  int telemetrySensors[3];
  readSensors(telemetrySensors);

  if (robotMode == STOPPED) {
    driveMotors(0, 0);
    delay(5);
    return;
  }

  if (robotMode == MANUAL) {
    driveMotors(manualLeft, manualRight);
    delay(5);
    return;
  }

  if (robotMode == DEBUG) {

    int action = pendingDebugAction;
    pendingDebugAction = 0;

    if (action == 1) nudge(true);
    if (action == 2) nudge(false);
    if (action == 3) pivotTurn(turn90Ms, false);
    if (action == 4) pivotTurn(bigTurnMs, true);

    if (robotMode == DEBUG) {
      driveMotors(0, 0);
      robotMode = STOPPED;
      logEvent("DEBUG ACTION COMPLETE");
    }

    return;
  }

  if (robotMode == AUTO) {
    lineFollowerStep();
  }

  delay(2);
}

