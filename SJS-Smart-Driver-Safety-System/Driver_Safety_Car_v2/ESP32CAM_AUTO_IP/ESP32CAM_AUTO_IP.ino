/*
  AI Thinker ESP32-CAM: camera stream + status page + buzzer.
  Camera: XCLK 15 MHz, QVGA (PSRAM) or QQVGA, JPEG quality 10/12, one frame buffer.
  Servers: status on port 80, MJPEG stream on port 81.
  Buzzer GPIO2 (boot strapping pin; keep the buzzer circuit from preventing boot).
  Flash LED GPIO4.

  Set TOKEN to the same value as SAFETY_TOKEN in the Python program and in the car sketch.
*/

#include "esp_camera.h"
#include <WiFi.h>
#include <HTTPClient.h>
#include <WiFiUdp.h>
#include "esp_http_server.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

// ─── Settings ────────────────────────────────────────────────────────────────
#include "secrets.h"

// AI Thinker ESP32-CAM pins
#define PWDN_GPIO_NUM   32
#define RESET_GPIO_NUM  -1
#define XCLK_GPIO_NUM    0
#define SIOD_GPIO_NUM   26
#define SIOC_GPIO_NUM   27
#define Y9_GPIO_NUM     35
#define Y8_GPIO_NUM     34
#define Y7_GPIO_NUM     39
#define Y6_GPIO_NUM     36
#define Y5_GPIO_NUM     21
#define Y4_GPIO_NUM     19
#define Y3_GPIO_NUM     18
#define Y2_GPIO_NUM      5
#define VSYNC_GPIO_NUM  25
#define HREF_GPIO_NUM   23
#define PCLK_GPIO_NUM   22

#define BUZZER_PIN    2
#define FLASH_LED_PIN 4
const uint16_t DISCOVERY_PORT = 4210;

// ─── State ───────────────────────────────────────────────────────────────────
String carIP = "";
SemaphoreHandle_t ipMutex;
WiFiUDP discovery;
unsigned long lastAnnounce = 0;

volatile bool eyeAlert = false;
volatile bool alcoholAlert = false;
bool serversStarted = false;
httpd_handle_t status_httpd = NULL;
httpd_handle_t stream_httpd = NULL;

const char* STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=frame";
const char* STREAM_BOUNDARY = "\r\n--frame\r\n";
const char* STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

// ─── Car IP (shared between loop() and HTTP handlers) ────────────────────────
void setCarIP(const String& ip) {
  xSemaphoreTake(ipMutex, portMAX_DELAY);
  carIP = ip;
  xSemaphoreGive(ipMutex);
}

String getCarIP() {
  xSemaphoreTake(ipMutex, portMAX_DELAY);
  String ip = carIP;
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
      if (strncmp(buf, "SAFETY_CAR:", 11) == 0) setCarIP(String(buf + 11));
      if (strstr(buf, "SAFETY_DISCOVER")) {
        discovery.beginPacket(discovery.remoteIP(), discovery.remotePort());
        discovery.print("SAFETY_CAM:");
        discovery.print(WiFi.localIP());
        discovery.endPacket();
      }
    }
  }

  if (millis() - lastAnnounce >= 1500) {
    lastAnnounce = millis();
    discovery.beginPacket(IPAddress(255, 255, 255, 255), DISCOVERY_PORT);
    discovery.print("SAFETY_CAM:");
    discovery.print(WiFi.localIP());
    discovery.endPacket();
  }
}

// ─── Outputs ─────────────────────────────────────────────────────────────────
void updateOutputs() {
  bool alarm = eyeAlert || alcoholAlert;
  digitalWrite(BUZZER_PIN, alarm ? HIGH : LOW);
  digitalWrite(FLASH_LED_PIN, alarm ? HIGH : LOW);
}

// ─── Query helpers ───────────────────────────────────────────────────────────
static bool getArg(httpd_req_t* req, const char* key, char* out, size_t outLen) {
  size_t qlen = httpd_req_get_url_query_len(req);
  if (qlen == 0 || qlen >= 160) return false;
  char query[160] = {0};
  if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK) return false;
  return httpd_query_key_value(query, key, out, outLen) == ESP_OK;
}

static bool tokenOK(httpd_req_t* req) {
  char t[80] = {0};
  return getArg(req, "token", t, sizeof(t)) && strcmp(t, TOKEN) == 0;
}

// ─── Handlers ────────────────────────────────────────────────────────────────
static esp_err_t rootHandler(httpd_req_t* req) {
  updateOutputs();
  String ip = WiFi.localIP().toString();
  char page[1024];
  snprintf(page, sizeof(page),
    "<!doctype html><html><head><meta name='viewport' content='width=device-width,initial-scale=1'>"
    "<meta http-equiv='refresh' content='2'><title>Driver Safety Camera</title>"
    "<style>body{font-family:Arial;background:#171923;color:#fff;text-align:center;padding:18px}"
    ".ok{color:#65d68a}.bad{color:#ff6868}"
    ".card{padding:14px;margin:12px auto;max-width:420px;background:#262b38;border-radius:12px}"
    "a{color:#8ab4ff}</style></head><body>"
    "<h2>Driver Safety Camera</h2>"
    "<div class='card'><h3>Eye alert</h3><p class='%s'>%s</p></div>"
    "<div class='card'><h3>Buzzer</h3><p class='%s'>%s</p></div>"
    "<p><a href='http://%s:81/stream'>Open camera stream</a></p>"
    "<p>Eye alert is provided by the laptop detector.</p></body></html>",
    eyeAlert ? "bad" : "ok",
    eyeAlert ? "EYES CLOSED / DROWSINESS ALERT" : "No eye alert",
    (eyeAlert || alcoholAlert) ? "bad" : "ok",
    (eyeAlert || alcoholAlert) ? "ON" : "OFF",
    ip.c_str());
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, page, HTTPD_RESP_USE_STRLEN);
}

// Forward an eye-alert change to the car (runs in the HTTP server task).
static void forwardEyeAlertToCar(bool state) {
  String ip = getCarIP();
  if (WiFi.status() != WL_CONNECTED || ip.length() == 0) return;
  HTTPClient http;
  String url = "http://" + ip + "/eye?state=" + (state ? "on" : "off") + "&token=" + TOKEN;
  http.setConnectTimeout(400);
  http.setTimeout(400);
  if (http.begin(url)) {
    http.GET();
    http.end();
  }
}

static esp_err_t alertHandler(httpd_req_t* req) {
  if (!tokenOK(req)) return httpd_resp_send_err(req, HTTPD_403_FORBIDDEN, "bad token");
  bool oldState = eyeAlert;
  char st[16] = {0};
  if (getArg(req, "state", st, sizeof(st))) {
    if (strcmp(st, "on") == 0) eyeAlert = true;
    else if (strcmp(st, "off") == 0) eyeAlert = false;
  }
  updateOutputs();
  if (eyeAlert != oldState) forwardEyeAlertToCar(eyeAlert);
  httpd_resp_set_type(req, "text/plain");
  return httpd_resp_send(req, eyeAlert ? "Eye alert ON" : "Eye alert OFF", HTTPD_RESP_USE_STRLEN);
}

static esp_err_t alcoholHandler(httpd_req_t* req) {
  if (!tokenOK(req)) return httpd_resp_send_err(req, HTTPD_403_FORBIDDEN, "bad token");
  char st[16] = {0};
  if (getArg(req, "state", st, sizeof(st))) {
    if (strcmp(st, "on") == 0) alcoholAlert = true;
    else if (strcmp(st, "off") == 0) alcoholAlert = false;
  }
  updateOutputs();
  httpd_resp_set_type(req, "text/plain");
  return httpd_resp_send(req, alcoholAlert ? "Alcohol alert ON" : "Alcohol alert OFF", HTTPD_RESP_USE_STRLEN);
}

static esp_err_t sensorHandler(httpd_req_t* req) {
  updateOutputs();
  char json[160];
  snprintf(json, sizeof(json),
    "{\"alcohol_detected\":%s,\"eye_alert\":%s,\"buzzer\":%s}",
    alcoholAlert ? "true" : "false",
    eyeAlert ? "true" : "false",
    (alcoholAlert || eyeAlert) ? "true" : "false");
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t streamHandler(httpd_req_t* req) {
  esp_err_t res = httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
  if (res != ESP_OK) return res;

  while (true) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) return ESP_FAIL;

    uint8_t* jpg = fb->buf;
    size_t jpgLen = fb->len;
    bool allocated = false;
    if (fb->format != PIXFORMAT_JPEG) {
      if (!frame2jpg(fb, 80, &jpg, &jpgLen)) {
        esp_camera_fb_return(fb);
        return ESP_FAIL;
      }
      allocated = true;
    }

    char part[64];
    res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));
    if (res == ESP_OK) {
      size_t hlen = snprintf(part, sizeof(part), STREAM_PART, (unsigned int)jpgLen);
      res = httpd_resp_send_chunk(req, part, hlen);
    }
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char*)jpg, jpgLen);

    if (allocated) free(jpg);
    esp_camera_fb_return(fb);
    if (res != ESP_OK) break;
  }
  return res;
}

void startServers() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port = 80;
  cfg.ctrl_port = 32768;
  cfg.stack_size = 8192;     // HTTP client calls need more than the default 4 KB

  httpd_uri_t root    = {.uri = "/",        .method = HTTP_GET, .handler = rootHandler,    .user_ctx = NULL};
  httpd_uri_t alert   = {.uri = "/alert",   .method = HTTP_GET, .handler = alertHandler,   .user_ctx = NULL};
  httpd_uri_t alcohol = {.uri = "/alcohol", .method = HTTP_GET, .handler = alcoholHandler, .user_ctx = NULL};
  httpd_uri_t sensor  = {.uri = "/sensor",  .method = HTTP_GET, .handler = sensorHandler,  .user_ctx = NULL};

  if (httpd_start(&status_httpd, &cfg) == ESP_OK) {
    httpd_register_uri_handler(status_httpd, &root);
    httpd_register_uri_handler(status_httpd, &alert);
    httpd_register_uri_handler(status_httpd, &alcohol);
    httpd_register_uri_handler(status_httpd, &sensor);
  } else {
    Serial.println("ERROR: status server failed");
  }

  httpd_config_t scfg = HTTPD_DEFAULT_CONFIG();
  scfg.server_port = 81;
  scfg.ctrl_port = 32769;
  scfg.stack_size = 8192;
  scfg.max_uri_handlers = 2;

  httpd_uri_t stream = {.uri = "/stream", .method = HTTP_GET, .handler = streamHandler, .user_ctx = NULL};
  if (httpd_start(&stream_httpd, &scfg) == ESP_OK) {
    httpd_register_uri_handler(stream_httpd, &stream);
  } else {
    Serial.println("ERROR: stream server failed");
  }
}

// ─── Setup and loop ──────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(FLASH_LED_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  digitalWrite(FLASH_LED_PIN, LOW);

  ipMutex = xSemaphoreCreateMutex();

  camera_config_t cfg;
  cfg.ledc_channel = LEDC_CHANNEL_0;
  cfg.ledc_timer = LEDC_TIMER_0;
  cfg.pin_d0 = Y2_GPIO_NUM;
  cfg.pin_d1 = Y3_GPIO_NUM;
  cfg.pin_d2 = Y4_GPIO_NUM;
  cfg.pin_d3 = Y5_GPIO_NUM;
  cfg.pin_d4 = Y6_GPIO_NUM;
  cfg.pin_d5 = Y7_GPIO_NUM;
  cfg.pin_d6 = Y8_GPIO_NUM;
  cfg.pin_d7 = Y9_GPIO_NUM;
  cfg.pin_xclk = XCLK_GPIO_NUM;
  cfg.pin_pclk = PCLK_GPIO_NUM;
  cfg.pin_vsync = VSYNC_GPIO_NUM;
  cfg.pin_href = HREF_GPIO_NUM;
  cfg.pin_sccb_sda = SIOD_GPIO_NUM;
  cfg.pin_sccb_scl = SIOC_GPIO_NUM;
  cfg.pin_pwdn = PWDN_GPIO_NUM;
  cfg.pin_reset = RESET_GPIO_NUM;
  cfg.xclk_freq_hz = 15000000;
  cfg.pixel_format = PIXFORMAT_JPEG;

  if (psramFound()) {
    cfg.frame_size = FRAMESIZE_QVGA;
    cfg.jpeg_quality = 10;
    cfg.fb_count = 1;
  } else {
    cfg.frame_size = FRAMESIZE_QQVGA;
    cfg.jpeg_quality = 12;
    cfg.fb_count = 1;
  }

  esp_err_t err = esp_camera_init(&cfg);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed: 0x%x\n", err);
    while (true) {                 // fatal: buzzer blinks to show the fault
      digitalWrite(BUZZER_PIN, HIGH); delay(100);
      digitalWrite(BUZZER_PIN, LOW);  delay(900);
    }
  }

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.println("Connecting to hotspot...");
}

void loop() {
  // Reconnect if the hotspot is missing (boot-time or later).
  if (WiFi.status() != WL_CONNECTED) {
    static unsigned long lastRetry = 0;
    if (millis() - lastRetry >= 5000) {
      lastRetry = millis();
      Serial.println("Hotspot not connected; retrying...");
      WiFi.disconnect();
      WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
      setCarIP("");
    }
  } else if (!serversStarted) {
    Serial.print("Status page: http://");  Serial.println(WiFi.localIP());
    Serial.print("Camera stream: http://"); Serial.print(WiFi.localIP()); Serial.println(":81/stream");
    discovery.begin(DISCOVERY_PORT);
    startServers();
    serversStarted = true;
  }

  updateOutputs();
  discoveryTick();
  delay(10);
}
