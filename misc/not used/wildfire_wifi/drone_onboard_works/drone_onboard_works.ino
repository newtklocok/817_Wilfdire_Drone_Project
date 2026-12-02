/*
  AER 817 - Wildfire Detection Drone
  Onboard firmware for the ESP32-S3 CAM.

  Every 5 seconds it sends thermal and GPS telemetry. It also sends thumbnail
  JPEGs on request or after a thermal alert, and saves the alert photo to the
  SD card. The onboard ESP32 joins the ground ESP32's Wi-Fi access point.

  Arduino IDE: ESP32S3 Dev Module (Espressif Arduino core 3.x), PSRAM enabled
  for your board. Install TinyGPSPlus and Adafruit AMG88xx Library.

  Each UDP datagram is one ASCII line: <body>*<two XOR hex digits>\n
    T,seq,threshold,alert,maxTemp,gpsFix,lat,lon,sats,uptime,reqAck,hw,grid
    P,photoId,chunkIndex,chunkTotal,base64
    C,threshold,photoReq,photoId,idx;idx;idx

  The thermal grid encodes each temperature as an unsigned byte (0.5 C steps).
  The hardware mask holds thermal, camera and SD status in bits 0, 1 and 2.
  The photo request counter is echoed in telemetry. A newer counter requests
  a photo, and the optional index list asks for missing chunks of that photo ID.

  CAMERA NOTE
  The camera is handled exactly like Camera_Serial.ino, which works on this
  board: same settings (QVGA JPEG, 1 buffer, 20 MHz), started once in setup(),
  never stopped or restarted, and frames are only read from loop() and never
  right after start-up. Asking for a frame immediately after esp_camera_init()
  and then restarting the camera is what made every capture time out.
*/

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <errno.h>
#include <math.h>
#include <Wire.h>
#include <TinyGPSPlus.h>
#include <Adafruit_AMG88xx.h>
#include "esp_camera.h"
#include "FS.h"
#include "SD_MMC.h"
#include "mbedtls/base64.h"

// =====================================================================
//  SETTINGS  (change things here)
// =====================================================================

// ---- Pins, named from the ESP32's point of view (same as Camera_Serial.ino) ----
const int THERMAL_SDA  = 41;
const int THERMAL_SCL  = 42;
const int GPS_RX_PIN   = 2;    // ESP32 RX  <-  GPS TX
const int GPS_TX_PIN   = 1;    // ESP32 TX  ->  GPS RX

// SD card (SD_MMC, 1-bit mode). These are the usual pins for ESP32-S3 CAM boards.
const int SD_CLK_PIN = 39;
const int SD_CMD_PIN = 38;
const int SD_D0_PIN  = 40;

// Camera pins (same as Camera_Serial.ino)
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

// ---- GPS and Wi-Fi ------------------------------------------------------
const unsigned long GPS_BAUD = 9600;
// Set the same SSID and password in ground_esp_wifi.ino.
const char WIFI_SSID[] = "AER817-Ground";
const char WIFI_PASSWORD[] = "AER817-Field-42";
const IPAddress GROUND_IP(192, 168, 4, 1);
const uint16_t LINK_PORT = 4210;

// ---- Timing -------------------------------------------------------------
const unsigned long TELEMETRY_INTERVAL_MS = 5000;
const unsigned long WIFI_RETRY_MS = 5000;
const unsigned long CHUNK_GAP_MS = 100; // Pace photo packets for 115200-baud USB serial.
const unsigned long ALERT_PHOTO_COOLDOWN_MS = 60000;
const unsigned long CAMERA_SETTLE_MS = 10000;  // no frame reads this soon after camera start

// ---- Thermal -----------------------------------------------------------
float threshold = 40.0;   // deg C. Default until the ground station sends its own value.

// ---- Photos --------------------------------------------------------------
const size_t PHOTO_CHUNK_BYTES = 600;  // 800 base64 characters, plus framing.

// ---- Protocol limits -----------------------------------------------------
const size_t MAX_LINE_BYTES = 900;   // Includes "*XX\n".
const int MAX_PHOTO_CHUNKS = 2000;
const int RESEND_QUEUE_SIZE = 8;

// =====================================================================
//  GLOBAL STATE
// =====================================================================
TinyGPSPlus gps;

float    pixels[64];             // latest thermal frame, deg C
float    maxTemp     = 0;
bool     alertActive = false;
bool     thermalOk = false, camOk = false, sdOk = false;
uint8_t  amgAddr = 0x69;

uint32_t telemetrySeq = 0;
unsigned long lastTelemetryMs = 0;

// ground-station requests
uint32_t lastReqSeen        = 0;
bool     manualPhotoPending = false;

// photo being sent (the JPEG stays in memory until the next photo so chunks can be resent)
uint8_t* thumbBuf   = nullptr;
size_t   thumbLen   = 0;
uint32_t photoId    = 0;
int      chunkTotal = 0;
int      chunkIndex = 0;         // next chunk to send for the first time
bool     photoSending = false;
int      resendQueue[RESEND_QUEUE_SIZE];
int      resendCount = 0;
unsigned long lastChunkMs = 0;

bool     cameraStarted = false;
unsigned long cameraStartedMs = 0;
bool     alertPhotoTaken  = false;
unsigned long lastAlertPhotoMs = 0;
uint32_t sdImageCounter = 0;

WiFiUDP udp;
bool linkReady = false;
unsigned long lastWifiAttemptMs = 0;

// =====================================================================
//  WI-FI LINK
// =====================================================================
uint8_t xorChecksum(const char* text, size_t length) {
  uint8_t value = 0;
  for (size_t i = 0; i < length; i++) value ^= (uint8_t)text[i];
  return value;
}

void updateWifi() {
  if (WiFi.status() == WL_CONNECTED) {
    if (!linkReady && udp.begin(LINK_PORT)) {
      linkReady = true;
      lastTelemetryMs = millis() - TELEMETRY_INTERVAL_MS;
      Serial.print("Wi-Fi connected, IP ");
      Serial.println(WiFi.localIP());
    }
    return;
  }
  if (linkReady) {
    udp.stop();
    linkReady = false;
    Serial.println("Wi-Fi disconnected, retrying");
  }
  if (millis() - lastWifiAttemptMs >= WIFI_RETRY_MS) {
    lastWifiAttemptMs = millis();
    WiFi.reconnect();
  }
}

bool sendLine(const char* body) {
  size_t length = strlen(body);
  if (!linkReady || length + 4 > MAX_LINE_BYTES) return false;

  char packet[MAX_LINE_BYTES + 1];
  memcpy(packet, body, length);
  snprintf(packet + length, 5, "*%02X\n", xorChecksum(body, length));
  if (!udp.beginPacket(GROUND_IP, LINK_PORT)) return false;
  return udp.write((const uint8_t*)packet, length + 4) == length + 4 && udp.endPacket() == 1;
}

// =====================================================================
//  THERMAL CAMERA (AMG8833) - Adafruit library
// =====================================================================
Adafruit_AMG88xx amg;

// true if something answers at this I2C address
bool i2cPresent(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

void tryInitThermal() {
  uint8_t addr = i2cPresent(0x69) ? 0x69 : (i2cPresent(0x68) ? 0x68 : 0);   // boards use 0x69 or 0x68
  thermalOk = (addr != 0) && amg.begin(addr);
  if (thermalOk) amgAddr = addr;
}

// Reads the sensor, finds the hottest pixel, decides if there is an alert.
void readThermal() {
  if (thermalOk && !i2cPresent(amgAddr)) thermalOk = false;   // library does not report a lost sensor, so we check
  if (!thermalOk) tryInitThermal();                            // try again if it was missing

  if (thermalOk) amg.readPixels(pixels);                       // fills pixels[0..63] in deg C
  else           memset(pixels, 0, sizeof(pixels));

  maxTemp = 0;
  for (int i = 0; i < 64; i++) if (pixels[i] > maxTemp) maxTemp = pixels[i];
  alertActive = thermalOk && (maxTemp > threshold);
}

// =====================================================================
//  GPS
// =====================================================================
void feedGps() {
  while (Serial1.available()) gps.encode(Serial1.read());
}

// =====================================================================
//  TELEMETRY
// =====================================================================
void sendTelemetry() {
  // thermal grid -> 128 hex characters (each pixel = temp x 2 as one byte)
  char grid[129];
  for (int i = 0; i < 64; i++) {
    int v = (int)lroundf(pixels[i] * 2.0f);
    if (v < 0)   v = 0;
    if (v > 255) v = 255;
    snprintf(grid + 2 * i, 3, "%02X", v);
  }

  bool   fix  = gps.location.isValid() && gps.location.age() < 10000;
  double lat  = gps.location.isValid() ? gps.location.lat() : 0.0;   // last known if no live fix
  double lon  = gps.location.isValid() ? gps.location.lng() : 0.0;
  int    sats = gps.satellites.isValid() ? (int)gps.satellites.value() : 0;
  int    hw   = (thermalOk ? 1 : 0) | (camOk ? 2 : 0) | (sdOk ? 4 : 0);

  char body[256];
  snprintf(body, sizeof(body), "T,%lu,%.1f,%d,%.1f,%d,%.6f,%.6f,%d,%lu,%lu,%d,%s",
           (unsigned long)telemetrySeq++, threshold, alertActive ? 1 : 0, maxTemp,
           fix ? 1 : 0, lat, lon, sats,
           millis() / 1000UL, (unsigned long)lastReqSeen, hw, grid);
  if (sendLine(body)) {
    Serial.printf("TX telemetry #%lu  max=%.1f C  threshold=%.1f C  alert=%d  gpsfix=%d\n",
                  (unsigned long)(telemetrySeq - 1), maxTemp, threshold, alertActive ? 1 : 0, fix ? 1 : 0);
  }
}

// =====================================================================
//  COMMANDS FROM THE GROUND STATION
// =====================================================================
bool readUint32(const char* text, uint32_t& value) {
  if (*text == '\0' || strspn(text, "0123456789") != strlen(text)) return false;
  errno = 0;
  unsigned long number = strtoul(text, nullptr, 10);
  if (errno == ERANGE || number > UINT32_MAX) return false;
  value = (uint32_t)number;
  return true;
}

void queueResend(int index) {
  if (index < 0 || index >= chunkTotal || resendCount >= RESEND_QUEUE_SIZE) return;
  for (int i = 0; i < resendCount; i++) if (resendQueue[i] == index) return;
  resendQueue[resendCount++] = index;
}

void handleCommand(char* packet, size_t length) {
  if (length < 7 || packet[0] != 'C' || packet[1] != ',' ||
      packet[length - 4] != '*' || packet[length - 1] != '\n') return;
  size_t bodyLength = length - 4;
  for (size_t i = 0; i < bodyLength; i++) {
    if (packet[i] < ' ' || packet[i] > '~') return;
  }
  char checksum[3];
  snprintf(checksum, sizeof(checksum), "%02X", xorChecksum(packet, bodyLength));
  if (strncasecmp(packet + bodyLength + 1, checksum, 2) != 0) return;
  packet[bodyLength] = '\0';

  char* fields[4] = {packet + 2};
  for (size_t i = 1; i < 4; i++) {
    char* comma = strchr(fields[i - 1], ',');
    if (!comma) return;
    *comma = '\0';
    fields[i] = comma + 1;
  }

  char* end;
  float requestedThreshold = strtof(fields[0], &end);
  uint32_t request, requestedPhotoId;
  if (end == fields[0] || *end != '\0' || !isfinite(requestedThreshold) ||
      requestedThreshold < 1.0f || requestedThreshold > 120.0f ||
      !readUint32(fields[1], request) || !readUint32(fields[2], requestedPhotoId)) return;

  uint32_t missing[RESEND_QUEUE_SIZE];
  int missingCount = 0;
  for (char* item = fields[3]; *item;) {
    char* separator = strchr(item, ';');
    if (separator) *separator = '\0';
    if (missingCount == RESEND_QUEUE_SIZE || !readUint32(item, missing[missingCount]) ||
        missing[missingCount] >= MAX_PHOTO_CHUNKS) return;
    missingCount++;
    if (!separator) break;
    item = separator + 1;
    if (*item == '\0') return;
  }

  threshold = requestedThreshold;
  uint32_t advance = request - lastReqSeen;
  if (advance != 0 && advance < 0x80000000UL) {
    lastReqSeen = request;
    manualPhotoPending = true;
    Serial.printf("Photo requested (#%lu)\n", (unsigned long)request);
  }
  if (thumbBuf && requestedPhotoId == photoId) {
    for (int i = 0; i < missingCount; i++) queueResend((int)missing[i]);
  }
}

void readCommands() {
  if (!linkReady) return;
  char packet[MAX_LINE_BYTES];
  for (int count = 0; count < 4; count++) {
    int length = udp.parsePacket();
    if (length <= 0) break;
    if (length > (int)sizeof(packet) || udp.remoteIP() != GROUND_IP ||
        udp.remotePort() != LINK_PORT) {
      udp.clear();
      continue;
    }
    if (udp.read(packet, length) == length) handleCommand(packet, length);
    udp.clear();
  }
}

// =====================================================================
//  PHOTO TRANSMISSION
// =====================================================================
void startSendingThumbnail() {
  if (++photoId == 0) photoId = 1;
  chunkTotal   = (int)((thumbLen + PHOTO_CHUNK_BYTES - 1) / PHOTO_CHUNK_BYTES);
  chunkIndex   = 0;
  resendCount  = 0;
  photoSending = true;
  lastChunkMs  = millis() - CHUNK_GAP_MS;
  Serial.printf("Photo #%lu: %u bytes -> %d chunks\n",
                (unsigned long)photoId, (unsigned)thumbLen, chunkTotal);
}

// Builds and sends ONE chunk:  P,photoId,index,total,<base64>
bool sendChunk(int idx) {
  if (!thumbBuf || idx < 0 || idx >= chunkTotal) return false;

  size_t offset = (size_t)idx * PHOTO_CHUNK_BYTES;
  size_t n = thumbLen - offset;
  if (n > PHOTO_CHUNK_BYTES) n = PHOTO_CHUNK_BYTES;      // last chunk is usually shorter

  unsigned char b64[PHOTO_CHUNK_BYTES * 4 / 3 + 8];
  size_t olen = 0;
  if (mbedtls_base64_encode(b64, sizeof(b64), &olen, thumbBuf + offset, n) != 0) return false;
  b64[olen] = 0;

  char body[MAX_LINE_BYTES];
  snprintf(body, sizeof(body), "P,%lu,%d,%d,%s",
           (unsigned long)photoId, idx, chunkTotal, (char*)b64);
  return sendLine(body);
}

// Called from loop(): sends the next chunk (resend requests go first).
void sendNextChunk() {
  lastChunkMs = millis();
  int index = resendCount > 0 ? resendQueue[0] : chunkIndex;
  if (!sendChunk(index)) return;

  if (resendCount > 0) {
    for (int i = 1; i < resendCount; i++) resendQueue[i - 1] = resendQueue[i];
    resendCount--;
  } else {
    chunkIndex++;
    photoSending = chunkIndex < chunkTotal;
  }
}

// =====================================================================
//  CAMERA  (same configuration as Camera_Serial.ino)
// =====================================================================
bool startCamera() {
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer   = LEDC_TIMER_0;
  c.pin_d0 = CAM_PIN_D0;  c.pin_d1 = CAM_PIN_D1;
  c.pin_d2 = CAM_PIN_D2;  c.pin_d3 = CAM_PIN_D3;
  c.pin_d4 = CAM_PIN_D4;  c.pin_d5 = CAM_PIN_D5;
  c.pin_d6 = CAM_PIN_D6;  c.pin_d7 = CAM_PIN_D7;
  c.pin_xclk  = CAM_PIN_XCLK;  c.pin_pclk = CAM_PIN_PCLK;
  c.pin_vsync = CAM_PIN_VSYNC; c.pin_href = CAM_PIN_HREF;
  c.pin_sccb_sda = CAM_PIN_SIOD; c.pin_sccb_scl = CAM_PIN_SIOC;
  c.pin_pwdn = CAM_PIN_PWDN;   c.pin_reset = CAM_PIN_RESET;
  c.xclk_freq_hz = 20000000;
  c.pixel_format = PIXFORMAT_JPEG;
  c.frame_size   = FRAMESIZE_QVGA;      // 320x240
  c.jpeg_quality = 15;
  c.fb_count     = 1;
  c.fb_location  = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
  c.grab_mode    = CAMERA_GRAB_WHEN_EMPTY;
  esp_err_t error = esp_camera_init(&c);
  if (error != ESP_OK) {
    Serial.printf("Camera initialization failed: 0x%x\n", (unsigned)error);
    return false;
  }
  return true;
}

// Copies one frame into a new buffer (so it can be resent later). nullptr on failure.
uint8_t* grabJpeg(size_t& length) {
  camera_fb_t* frame = esp_camera_fb_get();
  if (!frame) {
    Serial.println("Camera capture failed (timed out waiting for a frame)");
    return nullptr;
  }
  uint8_t* copy = nullptr;
  if (frame->format == PIXFORMAT_JPEG && frame->len > 0 &&
      frame->len <= PHOTO_CHUNK_BYTES * MAX_PHOTO_CHUNKS) {
    if (psramFound()) copy = (uint8_t*)ps_malloc(frame->len);
    if (!copy) copy = (uint8_t*)malloc(frame->len);
    if (copy) {
      memcpy(copy, frame->buf, frame->len);
      length = frame->len;
    } else {
      Serial.println("Camera could not allocate photo memory");
    }
  } else {
    Serial.printf("Camera did not return a valid JPEG (%u bytes)\n", (unsigned)frame->len);
  }
  esp_camera_fb_return(frame);
  return copy;
}

void savePhotoToSD(const uint8_t* bytes, size_t length) {
  char path[32];
  do {                                                   // find a file name that is not used yet
    snprintf(path, sizeof(path), "/img_%04lu.jpg", (unsigned long)sdImageCounter++);
  } while (SD_MMC.exists(path));

  File f = SD_MMC.open(path, FILE_WRITE);
  if (!f) { Serial.println("SD write failed"); return; }
  size_t written = f.write(bytes, length);
  f.close();
  if (written == length) Serial.printf("Saved %s (%u bytes)\n", path, (unsigned)length);
  else Serial.printf("SD photo write incomplete for %s (%u of %u bytes)\n",
                     path, (unsigned)written, (unsigned)length);
}

// Takes a photo and starts sending it. Runs in loop(), like Camera_Serial.ino.
bool takePhoto(bool saveToSD) {
  size_t length = 0;
  uint8_t* bytes = grabJpeg(length);
  if (!bytes) { camOk = false; return false; }

  // With one buffer the first frame may have been captured long ago. Try for a
  // fresh one, but keep the first if that fails.
  size_t freshLength = 0;
  uint8_t* fresh = grabJpeg(freshLength);
  if (fresh) {
    free(bytes);
    bytes = fresh;
    length = freshLength;
  }
  camOk = true;
  Serial.printf("Camera photo captured (%u bytes)\n", (unsigned)length);

  if (saveToSD && sdOk) savePhotoToSD(bytes, length);

  free(thumbBuf);
  thumbBuf = bytes;
  thumbLen = length;
  startSendingThumbnail();
  return true;
}


// Decides whether to take a photo now (manual request or thermal alert).
void maybeTakePhoto() {
  if (!cameraStarted) { manualPhotoPending = false; return; }
  if (millis() - cameraStartedMs < CAMERA_SETTLE_MS) return;     // keep the request pending
  if (linkReady && (photoSending || resendCount > 0)) return;    // finish the current transfer first

  unsigned long now = millis();
  bool alertPhoto = alertActive &&
                    (!alertPhotoTaken || now - lastAlertPhotoMs >= ALERT_PHOTO_COOLDOWN_MS);
  if (!alertPhoto && !manualPhotoPending) return;

  if (alertPhoto) {
    alertPhotoTaken  = true;
    lastAlertPhotoMs = now;
  }
  manualPhotoPending = false;
  takePhoto(alertPhoto);
}

// =====================================================================
//  SETUP / LOOP
// =====================================================================
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("\n=== AER817 on-board firmware ===");

  // Same order as Camera_Serial.ino: camera, thermal, GPS. No frame is read here.
  cameraStarted = startCamera();
  cameraStartedMs = millis();
  camOk = cameraStarted;
  Serial.printf("Camera: %s\n", camOk ? "OK" : "FAILED");

  Wire.begin(THERMAL_SDA, THERMAL_SCL);
  tryInitThermal();
  Serial.printf("Thermal camera: %s\n", thermalOk ? "OK" : "NOT FOUND");

  Serial1.setRxBufferSize(1024);
  Serial1.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);

  SD_MMC.setPins(SD_CLK_PIN, SD_CMD_PIN, SD_D0_PIN);
  sdOk = SD_MMC.begin("/sdcard", true);                  // true = 1-bit mode
  Serial.printf("SD card: %s\n", sdOk ? "OK" : "NOT FOUND");

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  lastWifiAttemptMs = millis();

  lastTelemetryMs = millis() - TELEMETRY_INTERVAL_MS;
}

void loop() {
  feedGps();
  updateWifi();
  readCommands();

  if (millis() - lastTelemetryMs >= TELEMETRY_INTERVAL_MS) {
    lastTelemetryMs = millis();
    readThermal();
    sendTelemetry();
    maybeTakePhoto();
  }

  if (linkReady && (photoSending || resendCount > 0) && millis() - lastChunkMs >= CHUNK_GAP_MS) {
    sendNextChunk();
  }
  delay(1);
}
