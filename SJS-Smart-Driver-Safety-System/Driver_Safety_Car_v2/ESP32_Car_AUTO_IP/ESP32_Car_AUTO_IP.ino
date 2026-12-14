/*
  ESP32-WROOM car controller
  TB6612FNG motor driver + MQ-3 alcohol sensor + eye-lock from the laptop/camera.

  Wiring:
    TB6612: AIN1=13, AIN2=14, BIN1=25, BIN2=26
    MQ-3 AO -> GPIO34 through a divider that keeps the voltage at or below 3.3V
    Red warning LED -> GPIO27 -> 330 ohm -> LED anode; cathode -> GND
    TB6612 STBY, PWMA, PWMB must be at 3.3V (or set STBY_PIN below).
    If the driver is disabled, the pins change but the wheels do not turn.

  Set TOKEN to the same value as SAFETY_TOKEN in the Python program.
  Test with the wheels raised.
*/

#include <WiFi.h>
#include <WebServer.h>
#include <HTTPClient.h>
#include <WiFiUdp.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

// ─── Settings ────────────────────────────────────────────────────────────────
#include "secrets.h"

#define AIN1 13
#define AIN2 14
#define BIN1 25
#define BIN2 26
#define MQ_AO_PIN 34
#define RED_LED_PIN 27
const int STBY_PIN = -1;          // -1 = STBY wired to 3.3V. Set a GPIO number if the ESP32 drives STBY.
const int ALCOHOL_THRESHOLD = 1500;
const unsigned long COMMAND_TIMEOUT_MS = 700;
const uint16_t DISCOVERY_PORT = 4210;

// ─── State ───────────────────────────────────────────────────────────────────
WebServer server(80);
WiFiUDP discovery;
unsigned long lastAnnounce = 0;

String cameraIP = "";
SemaphoreHandle_t ipMutex;

volatile bool eyeAlert = false;
volatile bool alcoholAlert = false;
bool alcoholRestartRequired = false;   // password needed after any alcohol event
int mqValue = 0;
unsigned long lastReadMs = 0;
unsigned long lastCommandMs = 0;
String currentDrive = "stop";

// ─── Camera IP (shared between loop() and the notify task) ───────────────────
void setCameraIP(const String& ip) {
  xSemaphoreTake(ipMutex, portMAX_DELAY);
  cameraIP = ip;
  xSemaphoreGive(ipMutex);
}

String getCameraIP() {
  xSemaphoreTake(ipMutex, portMAX_DELAY);
  String ip = cameraIP;
  xSemaphoreGive(ipMutex);
  return ip;
}

// ─── Discovery (UDP port 4210) ───────────────────────────────────────────────
void discoveryTick() {
  if (WiFi.status() != WL_CONNECTED) return;

  int n = discovery.parsePacket();
  if (n > 0) {
    char buf[80];
    int k = discovery.read(buf, sizeof(buf) - 1);
    if (k > 0) {
      buf[k] = 0;
      if (strncmp(buf, "SAFETY_CAM:", 11) == 0) setCameraIP(String(buf + 11));
      if (strstr(buf, "SAFETY_DISCOVER")) {
        discovery.beginPacket(discovery.remoteIP(), discovery.remotePort());
        discovery.print("SAFETY_CAR:");
        discovery.print(WiFi.localIP());
        discovery.endPacket();
      }
    }
  }

  if (millis() - lastAnnounce >= 1500) {
    lastAnnounce = millis();
    discovery.beginPacket(IPAddress(255, 255, 255, 255), DISCOVERY_PORT);
    discovery.print("SAFETY_CAR:");
    discovery.print(WiFi.localIP());
    discovery.endPacket();
  }
}

// ─── Motor control ───────────────────────────────────────────────────────────
void stopMotors() {
  digitalWrite(AIN1, LOW);
  digitalWrite(AIN2, LOW);
  digitalWrite(BIN1, LOW);
  digitalWrite(BIN2, LOW);
  currentDrive = "stop";
}

bool safetyLocked() {
  return eyeAlert || alcoholAlert || alcoholRestartRequired;
}

// Returns true if the command was applied, false if a safety lock blocked it.
bool moveCar(const String& dir) {
  if (safetyLocked()) {
    stopMotors();
    return false;
  }
  if (dir == "forward") {
    digitalWrite(AIN1, HIGH); digitalWrite(AIN2, LOW);
    digitalWrite(BIN1, LOW);  digitalWrite(BIN2, HIGH);
  } else if (dir == "backward") {
    digitalWrite(AIN1, LOW);  digitalWrite(AIN2, HIGH);
    digitalWrite(BIN1, HIGH); digitalWrite(BIN2, LOW);
  } else if (dir == "left") {
    digitalWrite(AIN1, LOW);  digitalWrite(AIN2, HIGH);
    digitalWrite(BIN1, LOW);  digitalWrite(BIN2, HIGH);
  } else if (dir == "right") {
    digitalWrite(AIN1, HIGH); digitalWrite(AIN2, LOW);
    digitalWrite(BIN1, HIGH); digitalWrite(BIN2, LOW);
  } else {
    stopMotors();
    return true;
  }
  currentDrive = dir;
  lastCommandMs = millis();
  return true;
}

// ─── Background task: tell the camera about alcohol alerts ───────────────────
void alcoholNotifyTask(void*) {
  bool sentState = false;
  bool everSent = false;
  for (;;) {
    bool wanted = alcoholAlert;
    String ip = getCameraIP();
    if (WiFi.status() == WL_CONNECTED && ip.length() && (!everSent || wanted != sentState)) {
      HTTPClient http;
      http.setConnectTimeout(250);
      http.setTimeout(250);
      String url = "http://" + ip + "/alcohol?state=" + (wanted ? "on" : "off") + "&token=" + TOKEN;
      if (http.begin(url)) {
        int code = http.GET();
        http.end();
        if (code == 200) {
          sentState = wanted;
          everSent = true;
        } else {
          Serial.printf("CAM alcohol HTTP: %d (retrying)\n", code);
        }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(300));
  }
}

// ─── Web pages and API ───────────────────────────────────────────────────────
const char PAGE[] PROGMEM = R"HTML(<!doctype html><html><head>
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Driver Safety Car</title>
<style>
body{font-family:Arial;text-align:center;background:#101820;color:#fff;padding:14px}
button,input{font-size:18px;padding:12px;margin:5px;border-radius:8px}
button{min-width:85px}.status{padding:14px;border-radius:10px;background:#243447;font-weight:bold}
</style></head><body>
<h2>Driver Safety Car</h2>
<div class="status" id="status">Connecting...</div>
<p id="mq">MQ-3: -</p>
<div id="pwBox" style="display:none">
  <input id="pw" type="password" inputmode="numeric" placeholder="Password">
  <button onclick="unlock()">Confirm password</button>
</div>
<p id="msg"></p><hr>
<div>
  <button data-dir="forward">Forward</button><br>
  <button data-dir="left">Left</button><button id="stopBtn">STOP</button><button data-dir="right">Right</button><br>
  <button data-dir="backward">Backward</button>
</div>
<script>
const T = new URLSearchParams(location.search).get('token') || '';
let held = null, timer = null, busy = false, queued = null;
async function pump() {
  if (busy) return;
  busy = true;
  while (queued) {
    const job = queued; queued = null;
    try { await fetch('/' + job + '?token=' + encodeURIComponent(T), {cache: 'no-store'}); } catch (e) {}
  }
  busy = false;
}
function cmd(d) { queued = d; pump(); }
function endMove() { held = null; if (timer) { clearInterval(timer); timer = null; } cmd('stop'); }
function startMove(d) { if (held === d) return; endMove(); held = d; cmd(d); timer = setInterval(() => { if (held) cmd(held); }, 180); }
document.querySelectorAll('[data-dir]').forEach(b => {
  b.style.touchAction = 'none';
  b.addEventListener('pointerdown', e => { e.preventDefault(); b.setPointerCapture(e.pointerId); startMove(b.dataset.dir); });
  b.addEventListener('pointerup', endMove);
  b.addEventListener('pointercancel', endMove);
  b.addEventListener('lostpointercapture', endMove);
});
document.getElementById('stopBtn').onclick = endMove;
window.addEventListener('blur', endMove);
document.addEventListener('visibilitychange', () => { if (document.hidden) endMove(); });
window.addEventListener('pagehide', () => navigator.sendBeacon('/stop'));
async function unlock() {
  const body = new URLSearchParams({password: document.getElementById('pw').value, token: T});
  const r = await fetch('/unlock', {method: 'POST', body});
  document.getElementById('msg').textContent = await r.text();
  refresh();
}
async function refresh() {
  try {
    const s = await (await fetch('/status', {cache: 'no-store'})).json();
    document.getElementById('status').textContent = s.status;
    document.getElementById('mq').textContent = 'MQ-3: ' + s.mq + ' (threshold 1500)';
    document.getElementById('pwBox').style.display = s.password_required ? 'block' : 'none';
  } catch (e) {}
}
setInterval(refresh, 700);
refresh();
</script></body></html>)HTML";

void handleRoot() {
  server.send(200, "text/html", PAGE);
}

void handleStatus() {
  String status = alcoholAlert ? "ALCOHOL DETECTED - LOCKED"
                : alcoholRestartRequired ? "ALCOHOL LOCK - ENTER PASSWORD"
                : eyeAlert ? "DROWSINESS DETECTED - LOCKED"
                : "READY";
  String json = "{\"status\":\"" + status +
                "\",\"mq\":" + String(mqValue) +
                ",\"drive\":\"" + currentDrive +
                "\",\"alcohol_alert\":" + (alcoholAlert ? "true" : "false") +
                ",\"eye_alert\":" + (eyeAlert ? "true" : "false") +
                ",\"password_required\":" + (alcoholRestartRequired ? "true" : "false") +
                ",\"locked\":" + (safetyLocked() ? "true" : "false") + "}";
  server.send(200, "application/json", json);
}

bool tokenOK() {
  return server.hasArg("token") && server.arg("token") == TOKEN;
}

void handleMove() {
  if (!tokenOK()) {
    server.send(401, "text/plain", "Bad or missing token");
    return;
  }
  String dir = server.uri().substring(1);   // "/forward" -> "forward"
  if (moveCar(dir)) {
    server.send(200, "text/plain", dir);
  } else {
    server.send(423, "text/plain", "Locked: safety lock active");
  }
}

void handleStop() {
  // Stop is always allowed, so it works even without a token.
  stopMotors();
  server.send(200, "text/plain", "Stopped");
}

void handleEye() {
  if (!tokenOK()) {
    server.send(401, "text/plain", "Bad or missing token");
    return;
  }
  String s = server.arg("state");
  if (s == "on") {
    eyeAlert = true;
    stopMotors();
  } else if (s == "off") {
    eyeAlert = false;
  }
  server.send(200, "text/plain", eyeAlert ? "Eye alert ON" : "Eye alert OFF");
}

void handleUnlock() {
  if (!tokenOK()) {
    server.send(401, "text/plain", "Bad or missing token");
    return;
  }
  if (!alcoholRestartRequired) {
    server.send(400, "text/plain", "No alcohol restart lock is active.");
    return;
  }
  if (alcoholAlert || eyeAlert) {
    stopMotors();
    server.send(423, "text/plain", "Safety alert is still active. Wait until it clears.");
    return;
  }
  if (server.arg("password") != UNLOCK_PASSWORD) {
    stopMotors();
    server.send(403, "text/plain", "Wrong password. Car remains locked.");
    return;
  }
  alcoholRestartRequired = false;
  server.send(200, "text/plain", "Password accepted. Car unlocked.");
}

// ─── Setup and loop ──────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);

  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT);
  pinMode(MQ_AO_PIN, INPUT);
  pinMode(RED_LED_PIN, OUTPUT);
  digitalWrite(RED_LED_PIN, LOW);
  if (STBY_PIN >= 0) {
    pinMode(STBY_PIN, OUTPUT);
    digitalWrite(STBY_PIN, HIGH);
  }
  analogReadResolution(12);
  stopMotors();

  ipMutex = xSemaphoreCreateMutex();

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  Serial.println("Connecting to hotspot using DHCP...");
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 20000) {
    delay(250);
    Serial.print(".");
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("Car controller IP: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("Wi-Fi not connected yet; retrying in loop.");
  }

  server.on("/", HTTP_GET, handleRoot);
  server.on("/status", HTTP_GET, handleStatus);
  server.on("/eye", HTTP_GET, handleEye);
  server.on("/unlock", HTTP_POST, handleUnlock);
  server.on("/forward", HTTP_GET, handleMove);
  server.on("/backward", HTTP_GET, handleMove);
  server.on("/left", HTTP_GET, handleMove);
  server.on("/right", HTTP_GET, handleMove);
  server.on("/stop", handleStop);            // any method
  server.begin();

  discovery.begin(DISCOVERY_PORT);
  xTaskCreatePinnedToCore(alcoholNotifyTask, "camNotify", 8192, nullptr, 1, nullptr, 0);
}

void loop() {
  if (WiFi.status() != WL_CONNECTED) {
    static unsigned long lastRetry = 0;
    if (millis() - lastRetry >= 5000) {
      lastRetry = millis();
      Serial.println("Wi-Fi disconnected; retrying...");
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
      setCameraIP("");
    }
  }

  discoveryTick();
  server.handleClient();

  if (millis() - lastReadMs >= 200) {
    lastReadMs = millis();
    mqValue = analogRead(MQ_AO_PIN);
    bool now = (mqValue >= ALCOHOL_THRESHOLD);
    if (now && !alcoholAlert) {
      alcoholAlert = true;
      alcoholRestartRequired = true;   // password needed even after the sensor clears
      stopMotors();
    } else if (!now && alcoholAlert) {
      alcoholAlert = false;
    }
  }

  digitalWrite(RED_LED_PIN, safetyLocked() ? HIGH : LOW);

  // Stop the motors if movement commands stop arriving.
  if (currentDrive != "stop" && millis() - lastCommandMs > COMMAND_TIMEOUT_MS) {
    stopMotors();
  }
}
