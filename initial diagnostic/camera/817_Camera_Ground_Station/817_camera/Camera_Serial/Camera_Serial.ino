#include "esp_camera.h"
#include <Wire.h>
#include <Adafruit_AMG88xx.h>
#include <TinyGPSPlus.h>

// Match these to the connections you tested with the I2C scanner.
constexpr int THERMAL_SDA = 41;
constexpr int THERMAL_SCL = 42;
constexpr int GPS_RX = 2;  // ESP32 RX <- GPS TX
constexpr int GPS_TX = 1;  // ESP32 TX -> GPS RX; set -1 if not connected
constexpr float TEST_ALERT_C = 40.0; // Placeholder for bench testing only
constexpr unsigned long TELEMETRY_INTERVAL = 2000;
constexpr unsigned long PHOTO_INTERVAL = 15000;


Adafruit_AMG88xx thermal;
TinyGPSPlus gps;
HardwareSerial gpsPort(1);
bool cameraOK = false, thermalOK = false;
unsigned long lastTelemetry = 0, lastPhoto = 0;

// This pin map follows the ESP32-S3-CAM diagram supplied for this project.
bool startCamera() {
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = 11; c.pin_d1 = 9; c.pin_d2 = 8; c.pin_d3 = 10;
  c.pin_d4 = 12; c.pin_d5 = 18; c.pin_d6 = 17; c.pin_d7 = 16;
  c.pin_xclk = 15; c.pin_pclk = 13; c.pin_vsync = 6; c.pin_href = 7;
  c.pin_sccb_sda = 4; c.pin_sccb_scl = 5;
  c.pin_pwdn = -1; c.pin_reset = -1;
  c.xclk_freq_hz = 20000000;
  c.pixel_format = PIXFORMAT_JPEG;
  c.frame_size = FRAMESIZE_QVGA;
  c.jpeg_quality = 15;
  c.fb_count = 1;
  c.fb_location = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  c.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  esp_err_t error = esp_camera_init(&c);
  if (error != ESP_OK) {
    Serial.printf("# Camera initialization failed: 0x%x\n", (unsigned)error);
    return false;
  }
  return true;
}

// Encode JPEG directly to serial without making another image-sized buffer.
void sendBase64(const uint8_t *data, size_t len) {
  static const char alphabet[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  char out[4];
  for (size_t i = 0; i < len; i += 3) {
    uint32_t n = (uint32_t)data[i] << 16;
    if (i + 1 < len) n |= (uint32_t)data[i + 1] << 8;
    if (i + 2 < len) n |= data[i + 2];
    out[0] = alphabet[(n >> 18) & 63]; out[1] = alphabet[(n >> 12) & 63];
    out[2] = i + 1 < len ? alphabet[(n >> 6) & 63] : '=';
    out[3] = i + 2 < len ? alphabet[n & 63] : '=';
    Serial.write((const uint8_t *)out, 4);
  }
}

void photo() {
  if (!cameraOK) { Serial.println("# Camera unavailable"); return; }
  camera_fb_t *frame = esp_camera_fb_get();
  if (!frame) { Serial.println("# Camera capture failed"); return; }
  if (frame->format != PIXFORMAT_JPEG) {
    Serial.println("# Camera did not return JPEG");
    esp_camera_fb_return(frame); return;
  }
  Serial.print("{\"type\":\"image\",\"ms\":"); Serial.print(millis());
  Serial.print(",\"jpeg\":\""); sendBase64(frame->buf, frame->len); Serial.println("\"}");
  esp_camera_fb_return(frame);
}

void telemetry() {
  float pixels[64]; float peak = -1000;
  if (thermalOK) {
    thermal.readPixels(pixels);
    for (float v : pixels) if (isfinite(v) && v > peak) peak = v;
  }
  bool validGPS = gps.location.isValid() && gps.location.age() < 5000;
  Serial.print("{\"type\":\"telemetry\",\"ms\":"); Serial.print(millis());
  Serial.print(",\"thermal_ok\":"); Serial.print(thermalOK ? "true" : "false");
  Serial.print(",\"peak_c\":"); if (thermalOK && peak > -1000) Serial.print(peak, 2); else Serial.print("null");
  Serial.print(",\"alert\":"); Serial.print(thermalOK && peak >= TEST_ALERT_C ? "true" : "false");
  Serial.print(",\"gps_valid\":"); Serial.print(validGPS ? "true" : "false");
  Serial.print(",\"lat\":"); if (validGPS) Serial.print(gps.location.lat(), 6); else Serial.print("null");
  Serial.print(",\"lon\":"); if (validGPS) Serial.print(gps.location.lng(), 6); else Serial.print("null");
  Serial.print(",\"satellites\":"); if (gps.satellites.isValid() && gps.satellites.age() < 5000) Serial.print(gps.satellites.value()); else Serial.print("null");
  Serial.print(",\"pixels\":");
  if (!thermalOK) Serial.print("null");
  else {
    Serial.print('[');
    for (int i = 0; i < 64; i++) { if (i) Serial.print(','); if (isfinite(pixels[i])) Serial.print(pixels[i], 2); else Serial.print("null"); }
    Serial.print(']');
  }
  Serial.println('}');
}

void setup() {
  Serial.begin(115200); delay(1000);
  cameraOK = startCamera();
  Wire.begin(THERMAL_SDA, THERMAL_SCL);
  thermalOK = thermal.begin(0x69, &Wire);
  if (!thermalOK) thermalOK = thermal.begin(0x68, &Wire);
  gpsPort.begin(9600, SERIAL_8N1, GPS_RX, GPS_TX);
  Serial.println("# Ready. Send SNAP for a photo.");
}

void loop() {
  while (gpsPort.available()) gps.encode(gpsPort.read());
  static char command[16]; static size_t used = 0;
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      command[used] = 0;
      if (used && strcmp(command, "SNAP") == 0) { photo(); lastPhoto = millis(); }
      used = 0;
    } else if (used < sizeof(command) - 1) command[used++] = c;
    else used = 0;
  }
  unsigned long now = millis();
  if (now - lastTelemetry >= TELEMETRY_INTERVAL) { lastTelemetry = now; telemetry(); }
  if (now - lastPhoto >= PHOTO_INTERVAL) { lastPhoto = now; photo(); }
}
