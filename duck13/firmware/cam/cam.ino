// Duck13 eye camera: Seeed XIAO ESP32S3 Sense streaming over Wi-Fi for Fridayy.
// Board: "XIAO_ESP32S3", PSRAM: "OPI PSRAM".
// Wi-Fi: run  python3 set_wifi.py  once. Name and password are kept in the board's flash, never in a file.
//   http://duckcam.local/         page with the live picture
//   http://duckcam.local:81/      the live MJPEG stream itself
//   http://duckcam.local/jpg      one snapshot (what Fridayy grabs)
//   http://duckcam.local/status   temperature, signal, pictures sent
// Microphone test: type "mic" in the serial monitor, then speak; the number must rise. Sound never leaves the board.
#include "esp_camera.h"
#include <WiFi.h>
#include <ESPmDNS.h>
#include "esp_http_server.h"
#include "ESP_I2S.h"
#include <Preferences.h>
#include <atomic>
#include "lwip/sockets.h"

// picture upside down or mirrored in the head: set these to 1
#define CAM_VFLIP 0
#define CAM_HMIRROR 0

// XIAO ESP32S3 Sense: camera (fixed on the board, no header pin is used)
#define PWDN -1
#define RESET -1
#define XCLK 10
#define SIOD 40
#define SIOC 39
#define Y9 48
#define Y8 11
#define Y7 12
#define Y6 14
#define Y5 16
#define Y4 18
#define Y3 17
#define Y2 15
#define VSYNC 38
#define HREF 47
#define PCLK 13
// its PDM microphone
#define MIC_CLK 42
#define MIC_DATA 41

I2SClass mic;
bool micOk = false;

static esp_err_t jpg_handler(httpd_req_t *req) {
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) { httpd_resp_send_500(req); return ESP_FAIL; }
  httpd_resp_set_type(req, "image/jpeg");
  esp_err_t r = httpd_resp_send(req, (const char *)fb->buf, fb->len);
  esp_camera_fb_return(fb);
  return r;
}

static std::atomic<uint32_t> sent{0};                                // pictures streamed since start

static esp_err_t page_handler(httpd_req_t *req) {
  static const char html[] = "<!doctype html><title>Duck camera</title><body style='margin:0;background:#111;text-align:center'>"
                             "<img style='max-width:100%;max-height:100vh' id=v><script>let u=0,go=()=>v.src='http://'+location.hostname+':81/?'+Date.now();go();"
                             "setInterval(()=>fetch('/status').then(r=>r.json()).then(s=>{if(s.up_s<u)go();u=s.up_s}).catch(()=>0),3000)</script>";
  return httpd_resp_send(req, html, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t status_handler(httpd_req_t *req) {
  char b[160];
  snprintf(b, sizeof b, "{\"chip_c\":%.0f,\"signal_dbm\":%d,\"pictures\":%u,\"free_memory\":%u,\"up_s\":%u}\n", temperatureRead(), (int)WiFi.RSSI(),
           (unsigned)sent.load(), (unsigned)ESP.getFreeHeap(), (unsigned)(millis() / 1000));
  httpd_resp_set_type(req, "application/json");
  return httpd_resp_send(req, b, HTTPD_RESP_USE_STRLEN);
}

// every viewer gets an own task, so two can watch at once and the pages stay quick
#define MAX_VIEWERS 2
static std::atomic<int> viewers{0};

static void streamTask(void *arg) {
  httpd_req_t *req = (httpd_req_t *)arg;
  int fd = httpd_req_to_sockfd(req), on = 1;
  setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &on, sizeof on);       // or each picture waits for the viewer's late "received"
  httpd_resp_set_type(req, "multipart/x-mixed-replace;boundary=frame");
  char hdr[80];
  esp_err_t r = ESP_OK;
  while (r == ESP_OK) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) break;
    int n = snprintf(hdr, sizeof hdr, "\r\n--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", (unsigned)fb->len);
    r = httpd_resp_send_chunk(req, hdr, n);
    if (r == ESP_OK) r = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
    esp_camera_fb_return(fb);
    if (r == ESP_OK) sent++;
  }
  httpd_sess_trigger_close(req->handle, fd);
  httpd_req_async_handler_complete(req);
  viewers--;
  vTaskDelete(NULL);
}

static esp_err_t stream_handler(httpd_req_t *req) {
  httpd_req_t *copy;
  if (++viewers > MAX_VIEWERS || httpd_req_async_handler_begin(req, &copy) != ESP_OK) {
    viewers--;
    httpd_resp_set_status(req, "503 Busy");
    return httpd_resp_sendstr(req, "two viewers are already watching");
  }
  if (xTaskCreate(streamTask, "stream", 4096, copy, 5, NULL) != pdPASS) {
    httpd_req_async_handler_complete(copy);
    viewers--;
    return ESP_FAIL;
  }
  return ESP_OK;
}

// loudness for 10 seconds: average distance from the middle, so a constant offset doesn't count
static void micTest() {
  if (!micOk) { Serial.println("microphone failed"); return; }
  static int16_t b[1600];                                        // 0.1 s
  for (int i = 0; i < 100; i++) {
    size_t n = mic.readBytes((char *)b, sizeof b) / 2;
    if (!n) { Serial.println("microphone sends nothing"); return; }
    int64_t mean = 0, dev = 0;
    for (size_t k = 0; k < n; k++) mean += b[k];
    mean /= (int64_t)n;
    for (size_t k = 0; k < n; k++) dev += llabs(b[k] - mean);
    if (i % 5 == 0) Serial.printf("loudness %d\n", (int)(dev / (int64_t)n));
  }
}

static volatile uint8_t wifiWhy = 0;                               // why the last attempt failed

static void joinWifi() {
  Preferences p;
  p.begin("wifi", true);
  String name = p.getString("name", ""), pass = p.getString("pass", "");
  p.end();
  if (!name.length()) { Serial.println("no Wi-Fi saved: run set_wifi.py"); return; }
  WiFi.persistent(false);                                         // our copy is the only one in flash
  WiFi.mode(WIFI_STA);
  WiFi.setHostname("duckcam");
  WiFi.setAutoReconnect(true);
  WiFi.disconnect();
  wifiWhy = 0;
  WiFi.begin(name.c_str(), pass.c_str());
  WiFi.setSleep(false);                                           // steadier stream
  Serial.println("joining the saved Wi-Fi");
}

// the servers start once, on the first connection; a lost connection is taken up again by itself
static void serve() {
  static bool started = false;
  static wl_status_t was = WL_IDLE_STATUS;
  wl_status_t now = WiFi.status();
  if (now != was) {
    was = now;
    if (now == WL_CONNECTED) Serial.printf("WIFI OK http://%s/ or http://duckcam.local/\n", WiFi.localIP().toString().c_str());
  }
  static uint8_t told = 0;                                        // say each reason once, not at every attempt
  uint8_t why = wifiWhy;
  if (now == WL_CONNECTED) { told = 0; wifiWhy = 0; }
  else if (why && why != told) {
    told = why;
    if (why == WIFI_REASON_NO_AP_FOUND) Serial.println("WIFI name not found (it must be 2.4 GHz)");
    else if (why == WIFI_REASON_AUTH_FAIL || why == WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT || why == WIFI_REASON_HANDSHAKE_TIMEOUT) Serial.println("WIFI password refused");
    else Serial.printf("WIFI not connected, reason %u, trying again\n", why);
  }
  static uint32_t lastTry = 0;                                    // router off or out of reach: try again every 20 s
  if (now == WL_CONNECTED) lastTry = millis();
  else if (!wifiWhy) lastTry = millis();                            // still busy with the first try
  else if (millis() - lastTry > 20000) { lastTry = millis(); WiFi.reconnect(); }
  if (now != WL_CONNECTED || started) return;
  started = true;
  MDNS.begin("duckcam");
  httpd_handle_t a, b;
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  if (httpd_start(&a, &cfg) == ESP_OK) {
    httpd_uri_t page = {"/", HTTP_GET, page_handler, NULL}, jpg = {"/jpg", HTTP_GET, jpg_handler, NULL}, st = {"/status", HTTP_GET, status_handler, NULL};
    httpd_register_uri_handler(a, &page);
    httpd_register_uri_handler(a, &jpg);
    httpd_register_uri_handler(a, &st);
  }
  cfg.server_port = 81;                                           // own server: the endless stream would block the pages
  cfg.ctrl_port++;
  if (httpd_start(&b, &cfg) == ESP_OK) {
    httpd_uri_t stream = {"/", HTTP_GET, stream_handler, NULL};
    httpd_register_uri_handler(b, &stream);
  }
}

static void commands() {
  static String line, name;
  static int step = 0;                                            // after "wifi": the next line is the name, then the password
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\r') continue;
    if (ch != '\n') { if (line.length() < 64) line += ch; continue; }
    if (step == 1) { name = line; step = 2; Serial.println("PASSWORD?"); }
    else if (step == 2) {
      Preferences p;
      p.begin("wifi", false);
      bool ok = p.putString("name", name) == name.length() && p.putString("pass", line) == line.length();
      p.end();
      step = 0; name = "";
      Serial.println(ok ? "SAVED" : "saving failed");
      joinWifi();
    }
    else if (line == "wifi") { step = 1; Serial.println("NAME?"); }
    else if (line == "forgetwifi") { Preferences p; p.begin("wifi", false); p.clear(); p.end(); WiFi.disconnect(); Serial.println("Wi-Fi forgotten"); }
    else if (line == "mic") micTest();
    else if (line == "status") Serial.printf("chip %.0f C, wifi %s, free memory %u\n", temperatureRead(),
                                             WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString().c_str() : "off", (unsigned)ESP.getFreeHeap());
    line = "";
  }
}

void setup() {
  Serial.begin(115200);
  for (uint32_t t0 = millis(); !Serial && millis() - t0 < 2000;) delay(10);   // USB monitor, if one is open
  if (!psramFound()) Serial.println("no PSRAM: choose Tools > PSRAM > OPI PSRAM");
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0; c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = Y2; c.pin_d1 = Y3; c.pin_d2 = Y4; c.pin_d3 = Y5; c.pin_d4 = Y6; c.pin_d5 = Y7; c.pin_d6 = Y8; c.pin_d7 = Y9;
  c.pin_xclk = XCLK; c.pin_pclk = PCLK; c.pin_vsync = VSYNC; c.pin_href = HREF;
  c.pin_sccb_sda = SIOD; c.pin_sccb_scl = SIOC; c.pin_pwdn = PWDN; c.pin_reset = RESET;
  c.xclk_freq_hz = 20000000; c.pixel_format = PIXFORMAT_JPEG;
  c.frame_size = FRAMESIZE_VGA; c.jpeg_quality = 12;
  c.fb_count = psramFound() ? 4 : 1;                              // two viewers, one photo, one being taken
  c.fb_location = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  c.grab_mode = CAMERA_GRAB_LATEST;
  if (esp_camera_init(&c) != ESP_OK) { Serial.println("camera init failed: check ribbon cable"); delay(3000); ESP.restart(); }
  sensor_t *s = esp_camera_sensor_get();
  s->set_vflip(s, CAM_VFLIP); s->set_hmirror(s, CAM_HMIRROR);   // camera sits upright in the head cradle

  mic.setPinsPdmRx(MIC_CLK, MIC_DATA);
  micOk = mic.begin(I2S_MODE_PDM_RX, 16000, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO);
  Serial.println(micOk ? "microphone ok (type mic to test)" : "microphone failed");

  WiFi.onEvent([](arduino_event_id_t, arduino_event_info_t info) {
    uint8_t why = info.wifi_sta_disconnected.reason;
    if (why != WIFI_REASON_ASSOC_LEAVE) wifiWhy = why;             // 8 = we left on purpose
  }, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
  joinWifi();
}

void loop() { commands(); serve(); delay(20); }
