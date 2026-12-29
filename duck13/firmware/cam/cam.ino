// Duck13 eye camera: Seeed XIAO ESP32S3 Sense streaming over Wi-Fi for Fridayy.
// Board: "XIAO_ESP32S3", PSRAM: "OPI PSRAM".  Put your Wi-Fi in secrets.h (copy secrets.example.h).
//   http://duckcam.local/      live MJPEG stream
//   http://duckcam.local/jpg   one snapshot (what Fridayy grabs)
// Microphone test: type "mic" in the serial monitor, then speak; the number must rise. Sound never leaves the board.
#include "esp_camera.h"
#include <WiFi.h>
#include <ESPmDNS.h>
#include "esp_http_server.h"
#include "ESP_I2S.h"
#include "secrets.h"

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
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  esp_err_t r = httpd_resp_send(req, (const char *)fb->buf, fb->len);
  esp_camera_fb_return(fb);
  return r;
}

static esp_err_t stream_handler(httpd_req_t *req) {
  httpd_resp_set_type(req, "multipart/x-mixed-replace;boundary=frame");
  char hdr[64];
  while (true) {
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) return ESP_FAIL;
    int n = snprintf(hdr, sizeof hdr, "\r\n--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", fb->len);
    esp_err_t r = httpd_resp_send_chunk(req, hdr, n);
    if (r == ESP_OK) r = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
    esp_camera_fb_return(fb);
    if (r != ESP_OK) return r;
  }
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

static void commands() {
  static String line;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch != '\n' && ch != '\r') { if (line.length() < 32) line += ch; continue; }
    if (line == "mic") micTest();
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
  c.fb_count = psramFound() ? 2 : 1; c.fb_location = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  c.grab_mode = CAMERA_GRAB_LATEST;
  if (esp_camera_init(&c) != ESP_OK) { Serial.println("camera init failed: check ribbon cable"); delay(3000); ESP.restart(); }
  sensor_t *s = esp_camera_sensor_get();
  s->set_vflip(s, CAM_VFLIP); s->set_hmirror(s, CAM_HMIRROR);   // camera sits upright in the head cradle

  mic.setPinsPdmRx(MIC_CLK, MIC_DATA);
  micOk = mic.begin(I2S_MODE_PDM_RX, 16000, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO);
  Serial.println(micOk ? "microphone ok (type mic to test)" : "microphone failed");

  WiFi.setHostname("duckcam");
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.print("Wi-Fi");
  while (WiFi.status() != WL_CONNECTED) { delay(400); Serial.print("."); commands(); }
  Serial.printf("\nhttp://%s/  (or http://duckcam.local/)\n", WiFi.localIP().toString().c_str());
  MDNS.begin("duckcam");

  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  httpd_handle_t srv;
  if (httpd_start(&srv, &cfg) == ESP_OK) {
    httpd_uri_t a = {"/", HTTP_GET, stream_handler, NULL};
    httpd_uri_t b = {"/jpg", HTTP_GET, jpg_handler, NULL};
    httpd_register_uri_handler(srv, &a);
    httpd_register_uri_handler(srv, &b);
  }
}

void loop() { commands(); delay(20); }
