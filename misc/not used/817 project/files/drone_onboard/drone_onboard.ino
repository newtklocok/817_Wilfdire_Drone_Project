#include <Arduino.h>
#include <Wire.h>
#include <TinyGPSPlus.h>
#include <Adafruit_AMG88xx.h>
#include "esp_camera.h"
#include "FS.h"
#include "SD_MMC.h"
#include "mbedtls/base64.h"

// ESP32-S3 pins
const int THERMAL_SDA = 41;
const int THERMAL_SCL = 42;
const int GPS_RX_PIN = 1;     // ESP32 RX <- GPS TX
const int GPS_TX_PIN = 2;     // ESP32 TX -> GPS RX
const int RADIO_TX_PIN = 47;  // ESP32 TX -> PJ26 PA10
const int RADIO_RX_PIN = 21;  // ESP32 RX <- PJ26 PA9 on DX-SMART reference firmware

const int SD_CLK_PIN = 39;
const int SD_CMD_PIN = 38;
const int SD_D0_PIN = 40;

// Check these against the schematic for your ESP32-S3 CAM board.
#define CAM_PIN_PWDN   -1
#define CAM_PIN_RESET  -1
#define CAM_PIN_XCLK   15
#define CAM_PIN_SIOD    4
#define CAM_PIN_SIOC    5
#define CAM_PIN_D7     16
#define CAM_PIN_D6     17
#define CAM_PIN_D5     18
#define CAM_PIN_D4     12
#define CAM_PIN_D3     10
#define CAM_PIN_D2      8
#define CAM_PIN_D1      9
#define CAM_PIN_D0     11
#define CAM_PIN_VSYNC   6
#define CAM_PIN_HREF    7
#define CAM_PIN_PCLK   13

const unsigned long GPS_BAUD = 9600;
const unsigned long RADIO_BAUD = 9600;
const unsigned long TELEMETRY_INTERVAL_MS = 5000;
const unsigned long LISTEN_WINDOW_MS = 2500;
const unsigned long TX_GAP_MS = 1500;
const unsigned long ALERT_PHOTO_COOLDOWN_MS = 60000;
const unsigned long REPLY_WAIT_MS = 3000;

const int MAX_END_TRIES = 4;
const int MAX_REPAIR_ROUNDS = 8;
const bool CAMERA_OFF_BETWEEN_PHOTOS = true;
const bool DEBUG_RX = true;

const framesize_t THUMB_FRAMESIZE = FRAMESIZE_QQVGA;  // 160 x 120
const int THUMB_QUALITY = 32;  // Higher values give smaller JPEGs
const int FULLRES_QUALITY = 15;
const size_t PHOTO_CHUNK_BYTES = 150;  // Must match parser.js
const size_t MAX_LINE_BYTES = 240;
const int MAX_PHOTO_CHUNKS = 2000;
const int RESEND_QUEUE_SIZE = 12;

TinyGPSPlus gps;
Adafruit_AMG88xx amg;

float threshold = 40.0;
float pixels[64];
float maxTemp = 0;
bool alertActive = false;
bool thermalOk = false;
bool camOk = false;
bool sdOk = false;
uint8_t amgAddr = 0x69;

uint32_t telemetrySeq = 0;
unsigned long lastTelemetryMs = 0;
uint32_t lastReqSeen = 0;
bool manualPhotoPending = false;

uint8_t* thumbBuf = nullptr;
size_t thumbLen = 0;
uint32_t photoId = 0;
int chunkTotal = 0;
int chunkIndex = 0;
int resendQueue[RESEND_QUEUE_SIZE];
int resendCount = 0;

enum PhotoPhase { PH_IDLE, PH_START, PH_STREAM, PH_END, PH_WAIT };
PhotoPhase phase = PH_IDLE;
bool replyReceived = false;
int repairRounds = 0;
int endTries = 0;
unsigned long waitStartMs = 0;
unsigned long lastRadioTxMs = 0;

bool cameraRunning = false;
bool alertPhotoTaken = false;
unsigned long lastAlertPhotoMs = 0;
uint32_t sdImageCounter = 0;

String rxLine;
bool droppingRxLine = false;
unsigned long rxByteCount = 0;

uint8_t xorChecksum(const char* s, size_t n) {
  uint8_t c = 0;
  for (size_t i = 0; i < n; i++) c ^= (uint8_t)s[i];
  return c;
}

// Every radio line ends with the checksum and a newline.
void sendLine(const char* body) {
  size_t len = strlen(body);
  if (len + 4 > MAX_LINE_BYTES) {
    Serial.println("ERROR: line too long, NOT sent");
    return;
  }

  char out[MAX_LINE_BYTES + 1];
  memcpy(out, body, len);
  snprintf(out + len, 5, "*%02X\n", xorChecksum(body, len));
  Serial2.write((const uint8_t*)out, len + 4);
  lastRadioTxMs = millis();
}

bool radioIdle() {
  return millis() - lastRadioTxMs >= TX_GAP_MS;
}

bool i2cPresent(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

void tryInitThermal() {
  uint8_t addr = i2cPresent(0x69) ? 0x69 : (i2cPresent(0x68) ? 0x68 : 0);
  thermalOk = (addr != 0) && amg.begin(addr);
  if (thermalOk) amgAddr = addr;
}

void readThermal() {
  if (thermalOk && !i2cPresent(amgAddr)) thermalOk = false;
  if (!thermalOk) tryInitThermal();

  if (thermalOk) amg.readPixels(pixels);
  else memset(pixels, 0, sizeof(pixels));

  maxTemp = 0;
  for (int i = 0; i < 64; i++) {
    if (pixels[i] > maxTemp) maxTemp = pixels[i];
  }
  alertActive = thermalOk && maxTemp > threshold;
}

void feedGps() {
  while (Serial1.available()) gps.encode(Serial1.read());
}

void sendTelemetry() {
  // Each thermal pixel is sent as two hex digits in half-degree steps.
  char grid[129];
  for (int i = 0; i < 64; i++) {
    int v = (int)lroundf(pixels[i] * 2.0f);
    if (v < 0) v = 0;
    if (v > 255) v = 255;
    snprintf(grid + 2 * i, 3, "%02X", v);
  }

  bool fix = gps.location.isValid() && gps.location.age() < 10000;
  double lat = gps.location.isValid() ? gps.location.lat() : 0.0;
  double lon = gps.location.isValid() ? gps.location.lng() : 0.0;
  int sats = gps.satellites.isValid() ? (int)gps.satellites.value() : 0;
  int hw = (thermalOk ? 1 : 0) | (camOk ? 2 : 0) | (sdOk ? 4 : 0);

  char body[256];
  snprintf(body, sizeof(body), "T,%lu,%.1f,%d,%.1f,%d,%.6f,%.6f,%d,%lu,%lu,%d,%s",
           (unsigned long)telemetrySeq++, threshold, alertActive ? 1 : 0, maxTemp,
           fix ? 1 : 0, lat, lon, sats,
           millis() / 1000UL, (unsigned long)lastReqSeen, hw, grid);
  sendLine(body);

  Serial.printf("TX telemetry #%lu  max=%.1fC  thr=%.1fC  alert=%d  gpsfix=%d  | bytes received from PJ26 so far: %lu\n",
                (unsigned long)(telemetrySeq - 1), maxTemp, threshold,
                alertActive ? 1 : 0, fix ? 1 : 0, rxByteCount);
}

int splitFields(const String& s, String out[], int maxN) {
  int n = 0;
  int start = 0;
  while (n < maxN) {
    int comma = s.indexOf(',', start);
    if (comma < 0) {
      out[n++] = s.substring(start);
      break;
    }
    out[n++] = s.substring(start, comma);
    start = comma + 1;
  }
  return n;
}

void queueResend(int idx) {
  if (idx < 0 || idx >= chunkTotal || resendCount >= RESEND_QUEUE_SIZE) return;
  for (int i = 0; i < resendCount; i++) {
    if (resendQueue[i] == idx) return;
  }
  resendQueue[resendCount++] = idx;
}

bool parseCounter(const String& field, uint32_t& result) {
  if (field.isEmpty() || field.length() > 10) return false;
  for (size_t i = 0; i < field.length(); i++) {
    if (field[i] < '0' || field[i] > '9') return false;
  }

  const unsigned long long value = strtoull(field.c_str(), nullptr, 10);
  if (value > UINT32_MAX) return false;
  result = (uint32_t)value;
  return true;
}

// C,threshold,photoReq,photoId,missingIndexes
void handleCommand(String line) {
  line.trim();
  int star = line.lastIndexOf('*');
  if (star < 0 || (int)line.length() != star + 3 ||
      !isxdigit((unsigned char)line[star + 1]) ||
      !isxdigit((unsigned char)line[star + 2])) {
    Serial.println("RX line ignored: no valid checksum field");
    return;
  }

  uint8_t given = (uint8_t)strtol(line.substring(star + 1).c_str(), nullptr, 16);
  if (xorChecksum(line.c_str(), star) != given) {
    Serial.println("RX command: bad checksum, ignored");
    return;
  }

  String f[5];
  int n = splitFields(line.substring(0, star), f, 5);
  uint32_t req, replyPhotoId;
  if (n != 5 || f[0] != "C" || !parseCounter(f[2], req) ||
      !parseCounter(f[3], replyPhotoId)) {
    Serial.println("RX line ignored: checksum OK but invalid command");
    return;
  }

  // A nonzero photo ID is a reply to the end-of-round marker.
  if (replyPhotoId != 0) {
    if (phase != PH_WAIT || replyPhotoId != photoId) return;

    const String& list = f[4];
    for (int start = 0; start < (int)list.length();) {
      int semi = list.indexOf(';', start);
      if (semi < 0) semi = list.length();

      uint32_t idx;
      if (parseCounter(list.substring(start, semi), idx) && idx < (uint32_t)chunkTotal) {
        queueResend((int)idx);
      }
      start = semi + 1;
    }

    // Only an empty list can confirm delivery.
    if (!list.isEmpty() && resendCount == 0) return;

    replyReceived = true;
    endTries = 0;
    Serial.printf("RX photo reply: resendQueue=%d\n", resendCount);
    return;
  }

  // PH_START can still be in the listen window after the last telemetry packet.
  if ((phase != PH_IDLE && phase != PH_START) || !f[4].isEmpty()) return;
  float thr = f[1].toFloat();
  if (thr > 0 && thr <= 120) threshold = thr;

  if (req != lastReqSeen) {
    lastReqSeen = req;
    manualPhotoPending = true;
    Serial.println("RX command: photo requested");
  }
  Serial.printf("RX command OK: thr=%.1f req=%lu\n", threshold, (unsigned long)lastReqSeen);
}

void readRadio() {
  while (Serial2.available()) {
    char c = Serial2.read();
    rxByteCount++;

    if (c == '\n') {
      if (DEBUG_RX && rxLine.length() > 0) {
        Serial.printf("RX line (%u chars): %s\n", (unsigned)rxLine.length(), rxLine.c_str());
      }
      if (!droppingRxLine && rxLine.length() > 0) handleCommand(rxLine);
      rxLine = "";
      droppingRxLine = false;
    } else if (c != '\r' && !droppingRxLine) {
      if (rxLine.length() < 160) rxLine += c;
      else droppingRxLine = true;
    }
  }
}

bool initCamera() {
  if (!psramFound()) {
    Serial.println("Camera: no PSRAM found. Enable PSRAM in the Tools menu.");
    return false;
  }

  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = CAM_PIN_D0;
  config.pin_d1 = CAM_PIN_D1;
  config.pin_d2 = CAM_PIN_D2;
  config.pin_d3 = CAM_PIN_D3;
  config.pin_d4 = CAM_PIN_D4;
  config.pin_d5 = CAM_PIN_D5;
  config.pin_d6 = CAM_PIN_D6;
  config.pin_d7 = CAM_PIN_D7;
  config.pin_xclk = CAM_PIN_XCLK;
  config.pin_pclk = CAM_PIN_PCLK;
  config.pin_vsync = CAM_PIN_VSYNC;
  config.pin_href = CAM_PIN_HREF;
  config.pin_sccb_sda = CAM_PIN_SIOD;
  config.pin_sccb_scl = CAM_PIN_SIOC;
  config.pin_pwdn = CAM_PIN_PWDN;
  config.pin_reset = CAM_PIN_RESET;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size = FRAMESIZE_QSXGA;  // Allocate enough space for the 5 MP frame
  config.jpeg_quality = FULLRES_QUALITY;
  config.fb_count = 1;
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed: 0x%x\n", err);
    return false;
  }
  return true;
}

void discardFrames(int n) {
  for (int i = 0; i < n; i++) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (fb) esp_camera_fb_return(fb);
  }
}

bool cameraStart() {
  if (cameraRunning) return true;
  if (!initCamera()) return false;

  cameraRunning = true;
  sensor_t* s = esp_camera_sensor_get();
  s->set_framesize(s, THUMB_FRAMESIZE);
  discardFrames(10);  // Give exposure and white balance time to settle
  return true;
}

void cameraStop() {
  if (CAMERA_OFF_BETWEEN_PHOTOS && cameraRunning) {
    esp_camera_deinit();
    cameraRunning = false;
  }
}

void saveFullResToSD() {
  if (!camOk || !sdOk) return;

  sensor_t* s = esp_camera_sensor_get();
  s->set_framesize(s, FRAMESIZE_QSXGA);
  s->set_quality(s, FULLRES_QUALITY);
  discardFrames(2);

  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) {
    Serial.println("5MP capture failed");
    return;
  }

  char path[32];
  do {
    snprintf(path, sizeof(path), "/img_%04lu.jpg", (unsigned long)sdImageCounter++);
  } while (SD_MMC.exists(path));

  File f = SD_MMC.open(path, FILE_WRITE);
  if (f) {
    f.write(fb->buf, fb->len);
    f.close();
    Serial.printf("Saved %s (%u bytes)\n", path, (unsigned)fb->len);
  } else {
    Serial.println("SD write failed");
  }
  esp_camera_fb_return(fb);
}

bool captureThumbnail() {
  sensor_t* s = esp_camera_sensor_get();
  if (s->set_framesize(s, THUMB_FRAMESIZE) != 0 ||
      s->set_quality(s, THUMB_QUALITY) != 0) {
    Serial.println("Thumbnail camera settings failed");
    return false;
  }
  discardFrames(2);

  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) {
    Serial.println("Thumbnail capture failed");
    return false;
  }

  if (fb->len < 4 || fb->len > PHOTO_CHUNK_BYTES * MAX_PHOTO_CHUNKS ||
      fb->buf[0] != 0xFF || fb->buf[1] != 0xD8 ||
      fb->buf[fb->len - 2] != 0xFF || fb->buf[fb->len - 1] != 0xD9) {
    Serial.println("Thumbnail has invalid JPEG data");
    esp_camera_fb_return(fb);
    return false;
  }

  // Keep a copy so the camera can be turned off before transmission.
  thumbBuf = (uint8_t*)ps_malloc(fb->len);
  if (!thumbBuf) thumbBuf = (uint8_t*)malloc(fb->len);
  if (!thumbBuf) {
    Serial.println("Not enough memory for thumbnail");
    esp_camera_fb_return(fb);
    return false;
  }

  memcpy(thumbBuf, fb->buf, fb->len);
  thumbLen = fb->len;
  esp_camera_fb_return(fb);
  return true;
}

void startSendingThumbnail() {
  if (++photoId == 0) ++photoId;  // Photo ID 0 is reserved for telemetry replies
  chunkTotal = (int)((thumbLen + PHOTO_CHUNK_BYTES - 1) / PHOTO_CHUNK_BYTES);
  chunkIndex = 0;
  resendCount = 0;
  repairRounds = 0;
  endTries = 0;
  replyReceived = false;
  phase = PH_START;
  Serial.printf("Photo #%lu: %u bytes -> %d chunks\n",
                (unsigned long)photoId, (unsigned)thumbLen, chunkTotal);
}

void sendChunk(int idx) {
  if (!thumbBuf || idx < 0 || idx >= chunkTotal) return;

  size_t offset = (size_t)idx * PHOTO_CHUNK_BYTES;
  size_t n = thumbLen - offset;
  if (n > PHOTO_CHUNK_BYTES) n = PHOTO_CHUNK_BYTES;

  unsigned char b64[PHOTO_CHUNK_BYTES * 4 / 3 + 8];
  size_t encodedLen = 0;
  if (mbedtls_base64_encode(b64, sizeof(b64), &encodedLen, thumbBuf + offset, n) != 0) {
    return;
  }
  b64[encodedLen] = 0;

  char body[MAX_LINE_BYTES];
  snprintf(body, sizeof(body), "P,%lu,%d,%d,%s",
           (unsigned long)photoId, idx, chunkTotal, (char*)b64);
  sendLine(body);
  Serial.printf("TX chunk %d/%d\n", idx + 1, chunkTotal);
}

void sendMarker(char type) {
  char body[64];
  if (type == 'S') {
    snprintf(body, sizeof(body), "S,%lu,%d,%u",
             (unsigned long)photoId, chunkTotal, (unsigned)thumbLen);
  } else {
    snprintf(body, sizeof(body), "E,%lu,%d", (unsigned long)photoId, chunkTotal);
  }
  sendLine(body);
  Serial.printf("TX photo marker %c\n", type);
}

void finishPhoto() {
  free(thumbBuf);
  thumbBuf = nullptr;
  thumbLen = 0;
  resendCount = 0;
  phase = PH_IDLE;
}

void giveUpPhoto(const char* why) {
  Serial.printf("Photo #%lu abandoned: %s\n", (unsigned long)photoId, why);
  finishPhoto();
}

// Send S, then the P chunks, then E. After E, listen for missing indexes.
void photoStep() {
  if (phase == PH_IDLE) return;

  if (phase == PH_WAIT) {
    if (replyReceived) {
      replyReceived = false;
      if (resendCount == 0) {
        Serial.println("Photo delivered: ground station has every chunk");
        finishPhoto();
      } else if (++repairRounds > MAX_REPAIR_ROUNDS) {
        giveUpPhoto("too many repair rounds");
      } else {
        phase = PH_STREAM;
      }
    } else if (millis() - waitStartMs > REPLY_WAIT_MS) {
      if (++endTries >= MAX_END_TRIES) giveUpPhoto("no answer from the ground station");
      else phase = PH_END;
    }
    return;
  }

  if (!radioIdle()) return;

  if (phase == PH_START) {
    if (millis() - lastTelemetryMs < LISTEN_WINDOW_MS) return;
    sendMarker('S');
    phase = PH_STREAM;
  } else if (phase == PH_STREAM) {
    if (resendCount > 0) {
      int idx = resendQueue[0];
      for (int i = 1; i < resendCount; i++) resendQueue[i - 1] = resendQueue[i];
      resendCount--;
      sendChunk(idx);
    } else if (chunkIndex < chunkTotal) {
      sendChunk(chunkIndex++);
    } else {
      phase = PH_END;
    }
  } else if (phase == PH_END) {
    sendMarker('E');
    waitStartMs = millis();
    replyReceived = false;
    phase = PH_WAIT;
  }
}

void maybeTakePhoto() {
  if (!camOk) {
    manualPhotoPending = false;
    return;
  }
  if (phase != PH_IDLE) return;

  unsigned long now = millis();
  bool alertPhoto = alertActive &&
                    (!alertPhotoTaken || now - lastAlertPhotoMs >= ALERT_PHOTO_COOLDOWN_MS);
  if (!alertPhoto && !manualPhotoPending) return;

  if (!cameraStart()) {
    Serial.println("Camera could not be started");
    manualPhotoPending = false;
    return;
  }

  if (alertPhoto) {
    alertPhotoTaken = true;
    lastAlertPhotoMs = now;
    saveFullResToSD();
  }

  manualPhotoPending = false;
  if (captureThumbnail()) startSendingThumbnail();
  cameraStop();
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== AER817 on-board firmware ===");

  Serial1.setRxBufferSize(1024);
  Serial1.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  Serial2.setRxBufferSize(512);
  Serial2.begin(RADIO_BAUD, SERIAL_8N1, RADIO_RX_PIN, RADIO_TX_PIN);

  Wire.begin(THERMAL_SDA, THERMAL_SCL);
  tryInitThermal();
  Serial.printf("Thermal camera: %s\n", thermalOk ? "OK" : "NOT FOUND");

  SD_MMC.setPins(SD_CLK_PIN, SD_CMD_PIN, SD_D0_PIN);
  sdOk = SD_MMC.begin("/sdcard", true);
  Serial.printf("SD card: %s\n", sdOk ? "OK" : "NOT FOUND");

  camOk = initCamera();
  cameraRunning = camOk;
  cameraStop();
  Serial.printf("Camera: %s\n", camOk ? "OK" : "FAILED");

  lastTelemetryMs = millis() - TELEMETRY_INTERVAL_MS;
  lastRadioTxMs = millis() - TX_GAP_MS;
}

void loop() {
  feedGps();
  readRadio();

  // The radio carries only photo traffic while a transfer is active.
  if (phase == PH_IDLE && millis() - lastTelemetryMs >= TELEMETRY_INTERVAL_MS && radioIdle()) {
    lastTelemetryMs = millis();
    readThermal();
    sendTelemetry();
    maybeTakePhoto();
  }

  photoStep();
}