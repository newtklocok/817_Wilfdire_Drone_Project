// LIBRARIES

#include <Arduino.h>
#include <Wire.h>
#include <TinyGPSPlus.h>
#include <Adafruit_AMG88xx.h>
#include "esp_camera.h"
#include "FS.h"
#include "SD_MMC.h"
#include "mbedtls/base64.h"

// =====================================================================
//  SETTINGS
// =====================================================================

// ---- Pins, from the ESP32's point of view ----------------------
const int THERMAL_SDA  = 41;
const int THERMAL_SCL  = 42;
const int GPS_RX_PIN   = 1;    // ESP32 RX  <-  GPS TX
const int GPS_TX_PIN   = 2;    // ESP32 TX  ->  GPS RX
const int RADIO_TX_PIN = 47;   // ESP32 TX  ->  PJ26 PA10
const int RADIO_RX_PIN = 21;   // ESP32 RX  <-  PJ26 PA11

// SD card (SD_MMC, 1-bit mode). These are the usual pins for ESP32-S3 CAM boards.
const int SD_CLK_PIN = 39;
const int SD_CMD_PIN = 38;
const int SD_D0_PIN  = 40;

// Camera pins. These match the common "ESP32-S3 WROOM CAM" boards (Freenove / ESP32-S3-EYE style).
// CHECK THEM against the schematic of YOUR board - wrong pins = "camera init failed".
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

// ---- Serial speeds -----------------------------------------------------
const unsigned long GPS_BAUD   = 9600;
const unsigned long RADIO_BAUD = 9600;    // must match the PJ26 firmware's UART speed

// ---- Timing ------------------------------------------------------------
const unsigned long TELEMETRY_INTERVAL_MS = 5000;  // how often telemetry is sent
const unsigned long LISTEN_WINDOW_MS      = 2500;  // after telemetry, stay silent this long so the
                                                   // ground station can reply (LoRa is half-duplex!)
const unsigned long TX_GAP_MS             = 1000;  // minimum time between ANY two transmissions (telemetry or chunk).
                                                   // Must be longer than the time one line needs (UART at 9600 baud ~0.25 s
                                                   // + airtime), otherwise the LoRa module is still busy and cuts the next
                                                   // line short. 700 is possible on a clean link; 1000 is the safe choice.
const unsigned long ALERT_PHOTO_COOLDOWN_MS = 60000; // while a fire persists, auto-photo at most once a minute

// ---- Thermal -----------------------------------------------------------
float threshold = 40.0;   // deg C. Default until the ground station sends its own value.

// ---- Photo transfer ------------------------------------------------------
const unsigned long REPLY_WAIT_MS   = 3000;  // after sending E, wait this long for the ground station's answer
const int           MAX_END_TRIES   = 4;     // ... and ask this many times before giving up
const int           MAX_REPAIR_ROUNDS = 8;   // resend rounds before giving up

// ---- Camera heat -----------------------------------------------------------
// true  = camera is switched off between photos (runs much cooler, adds ~1 s per photo)
// false = camera stays on all the time
const bool CAMERA_OFF_BETWEEN_PHOTOS = true;

// ---- Photos --------------------------------------------------------------
const size_t PHOTO_CHUNK_BYTES = 162;   // JPEG bytes per radio chunk. Keep a multiple of 3, and <= 162:
                                        // base64 makes it 4/3 bigger and the whole line must stay under MAX_LINE_BYTES
                                        // (bigger chunks = fewer chunks = fewer waiting gaps = faster photo)
const framesize_t THUMB_FRAMESIZE = FRAMESIZE_96X96;    // smallest square size (96x96). If the camera refuses it, use FRAMESIZE_QQVGA (160x120)
const int    THUMB_QUALITY     = 40;    // thumbnail JPEG: 0-63, HIGHER number = smaller file, worse picture.
                                        // 63 = smallest possible (very blocky), 20 = clearer but ~2x bigger
const int    FULLRES_QUALITY   = 15;    // 5 MP JPEG that goes to the SD card

// ---- Protocol limits -----------------------------------------------------
const size_t MAX_LINE_BYTES   = 240;    // hard limit for a whole line incl. "*XX\n" (LoRa limit is 256)
const int    RESEND_QUEUE_SIZE = 12;   // ground station asks for at most 10 chunks per round

// ---- Debugging -----------------------------------------------------------
const bool   DEBUG_RX = true;   // print every line received from the ground station (set false when it works)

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
bool     haveFirstCmd       = false;
bool     manualPhotoPending = false;

// photo being sent (the JPEG stays in memory until the next photo so chunks can be resent)
uint8_t* thumbBuf   = nullptr;
size_t   thumbLen   = 0;
uint32_t photoId    = 0;
int      chunkTotal = 0;
int      chunkIndex = 0;         // next chunk to send for the first time
int      resendQueue[RESEND_QUEUE_SIZE];
int      resendCount = 0;

// where we are in sending a photo
enum PhotoPhase { PH_IDLE, PH_START, PH_STREAM, PH_END, PH_WAIT };
PhotoPhase phase = PH_IDLE;
bool     replyReceived = false;   // ground station answered our "E"
int      repairRounds  = 0;
int      endTries      = 0;
unsigned long waitStartMs = 0;
unsigned long lastRadioTxMs = 0;   // when we last wrote ANY line to the radio

bool     cameraRunning    = false;
bool     alertPhotoTaken  = false;
unsigned long lastAlertPhotoMs = 0;
uint32_t sdImageCounter = 0;

String   rxLine;                 // command line being received
unsigned long rxByteCount = 0;   // every byte that ever arrived from the PJ26 (for debugging)

// =====================================================================
//  RADIO: sending a line
// =====================================================================
uint8_t xorChecksum(const char* s, size_t n) {
  uint8_t c = 0;
  for (size_t i = 0; i < n; i++) c ^= (uint8_t)s[i];
  return c;
}

// Adds "*XX\n" and writes the whole line to the PJ26 in one go.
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

// true when the radio has had time to finish the previous line
bool radioIdle() {
  return (millis() - lastRadioTxMs) >= TX_GAP_MS;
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
  sendLine(body);

  Serial.printf("TX telemetry #%lu  max=%.1fC  thr=%.1fC  alert=%d  gpsfix=%d  | bytes received from PJ26 so far: %lu\n",
                (unsigned long)(telemetrySeq - 1), maxTemp, threshold, alertActive ? 1 : 0, fix ? 1 : 0, rxByteCount);
}

// =====================================================================
//  COMMANDS FROM THE GROUND STATION
// =====================================================================
// splits "a,b,c" into out[0..], returns how many fields were found
int splitFields(const String& s, String out[], int maxN) {
  int n = 0, start = 0;
  while (n < maxN) {
    int comma = s.indexOf(',', start);
    if (comma < 0) { out[n++] = s.substring(start); break; }
    out[n++] = s.substring(start, comma);
    start = comma + 1;
  }
  return n;
}

void queueResend(int idx) {
  if (idx < 0 || idx >= chunkTotal || resendCount >= RESEND_QUEUE_SIZE) return;
  for (int i = 0; i < resendCount; i++) if (resendQueue[i] == idx) return;   // already queued
  resendQueue[resendCount++] = idx;
}

// line example:  C,40.0,3,2,5;9*4F
void handleCommand(String line) {
  line.trim();
  int star = line.lastIndexOf('*');
  if (star < 0 || (int)line.length() < star + 3) {
    Serial.println("RX line ignored: no '*XX' checksum (not one of our commands)");
    return;
  }
  uint8_t given = (uint8_t)strtol(line.substring(star + 1).c_str(), NULL, 16);
  if (xorChecksum(line.c_str(), star) != given) {
    Serial.println("RX command: bad checksum, ignored");
    return;
  }

  String f[5];
  int n = splitFields(line.substring(0, star), f, 5);
  if (n < 3 || f[0] != "C") {
    Serial.println("RX line ignored: checksum OK but not a 'C,...' command");
    return;
  }

  // 1) threshold
  float thr = f[1].toFloat();
  if (thr > 0 && thr < 120) threshold = thr;

  // 2) photo request counter: a CHANGE means "take a photo"
  uint32_t req = (uint32_t)f[2].toInt();
  if (!haveFirstCmd) {                    // first command after boot just syncs the counter
    lastReqSeen = req;
    haveFirstCmd = true;
  } else if (req != lastReqSeen) {
    lastReqSeen = req;
    manualPhotoPending = true;
    Serial.println("RX command: photo requested");
  }

  // 3) answer to our "E": which chunks is the ground station missing? (empty list = none)
  if (phase == PH_WAIT && n >= 4 && thumbBuf && (uint32_t)f[3].toInt() == photoId) {
    replyReceived = true;
    endTries = 0;
    if (n >= 5) {
      const String& list = f[4];
      int start = 0;
      while (start < (int)list.length()) {
        int semi = list.indexOf(';', start);
        if (semi < 0) semi = list.length();
        queueResend(list.substring(start, semi).toInt());
        start = semi + 1;
      }
    }
  }
  Serial.printf("RX command OK: thr=%.1f req=%lu resendQueue=%d\n",
                threshold, (unsigned long)lastReqSeen, resendCount);
}

// Reads whatever bytes arrived from the PJ26 and handles every complete line.
void readRadio() {
  while (Serial2.available()) {
    char c = Serial2.read();
    rxByteCount++;
    if (c == '\n') {
      if (DEBUG_RX && rxLine.length() > 0) Serial.printf("RX line (%u chars): %s\n", (unsigned)rxLine.length(), rxLine.c_str());
      if (rxLine.length() > 0) handleCommand(rxLine);
      rxLine = "";
    } else if (c != '\r') {
      if (rxLine.length() < 160) rxLine += c;
      else rxLine = "";                    // way too long = garbage, start over
    }
  }
}

// =====================================================================
//  CAMERA
// =====================================================================
void discardFrames(int n);

bool initCamera() {
  if (!psramFound()) {
    Serial.println("Camera: no PSRAM found. Enable PSRAM in the Tools menu.");
    return false;
  }
  camera_config_t config = {};
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0 = CAM_PIN_D0;  config.pin_d1 = CAM_PIN_D1;
  config.pin_d2 = CAM_PIN_D2;  config.pin_d3 = CAM_PIN_D3;
  config.pin_d4 = CAM_PIN_D4;  config.pin_d5 = CAM_PIN_D5;
  config.pin_d6 = CAM_PIN_D6;  config.pin_d7 = CAM_PIN_D7;
  config.pin_xclk  = CAM_PIN_XCLK;
  config.pin_pclk  = CAM_PIN_PCLK;
  config.pin_vsync = CAM_PIN_VSYNC;
  config.pin_href  = CAM_PIN_HREF;
  config.pin_sccb_sda = CAM_PIN_SIOD;
  config.pin_sccb_scl = CAM_PIN_SIOC;
  config.pin_pwdn  = CAM_PIN_PWDN;
  config.pin_reset = CAM_PIN_RESET;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;
  config.frame_size   = FRAMESIZE_QSXGA;       // allocate for the BIGGEST size we use (5 MP)
  config.jpeg_quality = FULLRES_QUALITY;
  config.fb_count     = 1;
  config.fb_location  = CAMERA_FB_IN_PSRAM;
  config.grab_mode    = CAMERA_GRAB_WHEN_EMPTY;

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed: 0x%x\n", err);
    return false;
  }
  return true;
}

// Switch the camera on (if it is off) and let auto-exposure settle.
bool cameraStart() {
  if (cameraRunning) return true;
  if (!initCamera()) return false;
  cameraRunning = true;
  sensor_t* s = esp_camera_sensor_get();
  s->set_framesize(s, THUMB_FRAMESIZE);      // small frames are fast; ~10 of them let exposure/white balance settle
  discardFrames(10);
  return true;
}

void cameraStop() {
  if (CAMERA_OFF_BETWEEN_PHOTOS && cameraRunning) {
    esp_camera_deinit();
    cameraRunning = false;
  }
}

// After changing resolution the first frames can be stale, so throw a couple away.
void discardFrames(int n) {
  for (int i = 0; i < n; i++) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (fb) esp_camera_fb_return(fb);
  }
}

// 5 MP photo -> SD card (fire alerts only)
void saveFullResToSD() {
  if (!camOk || !sdOk) return;
  sensor_t* s = esp_camera_sensor_get();
  s->set_framesize(s, FRAMESIZE_QSXGA);
  s->set_quality(s, FULLRES_QUALITY);
  discardFrames(2);

  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) { Serial.println("5MP capture failed"); return; }

  char path[32];
  do {                                                   // find a file name that is not used yet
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

// small square JPEG -> copied into our own buffer (thumbBuf) so it can be sent slowly.
bool captureThumbnail() {
  sensor_t* s = esp_camera_sensor_get();
  s->set_framesize(s, THUMB_FRAMESIZE);
  s->set_quality(s, THUMB_QUALITY);
  discardFrames(2);

  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) { Serial.println("Thumbnail capture failed"); return false; }

  if (thumbBuf) { free(thumbBuf); thumbBuf = nullptr; }
  thumbBuf = (uint8_t*)ps_malloc(fb->len);
  if (!thumbBuf) thumbBuf = (uint8_t*)malloc(fb->len);
  if (!thumbBuf) { esp_camera_fb_return(fb); return false; }

  memcpy(thumbBuf, fb->buf, fb->len);
  thumbLen = fb->len;
  esp_camera_fb_return(fb);
  return true;
}

// =====================================================================
//  PHOTO TRANSMISSION
//
//  How one photo goes out (ground station is silent until we say "E"):
//    S  "photo sending"           -> ground station goes quiet
//    P  P  P  P ... (all chunks)
//    E  "your turn"               -> ground station answers with the list of chunks it is missing
//    P  P ... (only those)        -> E again ... until the list is empty
// =====================================================================
void startSendingThumbnail() {
  photoId++;
  chunkTotal  = (int)((thumbLen + PHOTO_CHUNK_BYTES - 1) / PHOTO_CHUNK_BYTES);
  chunkIndex  = 0;
  resendCount = 0;
  repairRounds = 0;
  endTries    = 0;
  replyReceived = false;
  phase = PH_START;
  Serial.printf("Photo #%lu: %u bytes -> %d chunks\n",
                (unsigned long)photoId, (unsigned)thumbLen, chunkTotal);
}

// Builds and sends ONE chunk:  P,photoId,index,total,<base64>
void sendChunk(int idx) {
  if (!thumbBuf || idx < 0 || idx >= chunkTotal) return;

  size_t offset = (size_t)idx * PHOTO_CHUNK_BYTES;
  size_t n = thumbLen - offset;
  if (n > PHOTO_CHUNK_BYTES) n = PHOTO_CHUNK_BYTES;      // last chunk is usually shorter

  unsigned char b64[PHOTO_CHUNK_BYTES * 4 / 3 + 8];
  size_t olen = 0;
  if (mbedtls_base64_encode(b64, sizeof(b64), &olen, thumbBuf + offset, n) != 0) return;
  b64[olen] = 0;

  char body[MAX_LINE_BYTES];
  snprintf(body, sizeof(body), "P,%lu,%d,%d,%s",
           (unsigned long)photoId, idx, chunkTotal, (char*)b64);
  sendLine(body);
  Serial.printf("TX chunk %d/%d\n", idx + 1, chunkTotal);
}

// 'S' = photo starts,  'E' = end of a round ("your turn")
void sendMarker(char type) {
  char body[64];
  if (type == 'S') snprintf(body, sizeof(body), "S,%lu,%d,%u", (unsigned long)photoId, chunkTotal, (unsigned)thumbLen);
  else             snprintf(body, sizeof(body), "E,%lu,%d",    (unsigned long)photoId, chunkTotal);
  sendLine(body);
  Serial.printf("TX photo marker %c\n", type);
}

void giveUpPhoto(const char* why) {
  Serial.printf("Photo #%lu abandoned: %s\n", (unsigned long)photoId, why);
  resendCount = 0;
  phase = PH_IDLE;
}

// Called all the time from loop(). Sends at most ONE line per call, and only when the radio is idle.
void photoStep() {
  if (phase == PH_IDLE) return;

  // --- waiting for the ground station's answer to "E" ---
  if (phase == PH_WAIT) {
    if (replyReceived) {
      replyReceived = false;
      if (resendCount == 0) {
        Serial.println("Photo delivered: ground station has every chunk");
        phase = PH_IDLE;
      } else if (++repairRounds > MAX_REPAIR_ROUNDS) {
        giveUpPhoto("too many repair rounds");
      } else {
        phase = PH_STREAM;                    // send the chunks it asked for
      }
    } else if (millis() - waitStartMs > REPLY_WAIT_MS) {
      if (++endTries >= MAX_END_TRIES) giveUpPhoto("no answer from the ground station");
      else phase = PH_END;                    // ask again
    }
    return;
  }

  if (!radioIdle()) return;                   // previous line is still on the air

  if (phase == PH_START) {
    // let the ground station finish replying to the last telemetry before we begin
    if (millis() - lastTelemetryMs < LISTEN_WINDOW_MS) return;
    sendMarker('S');
    phase = PH_STREAM;

  } else if (phase == PH_STREAM) {
    if (resendCount > 0) {                    // chunks the ground station asked for come first
      int idx = resendQueue[0];
      for (int i = 1; i < resendCount; i++) resendQueue[i - 1] = resendQueue[i];
      resendCount--;
      sendChunk(idx);
    } else if (chunkIndex < chunkTotal) {     // otherwise the next chunk in order
      sendChunk(chunkIndex++);
    } else {
      phase = PH_END;                         // all sent
    }

  } else if (phase == PH_END) {
    sendMarker('E');
    waitStartMs = millis();
    replyReceived = false;
    phase = PH_WAIT;
  }
}

// Decides whether to take a photo right now (called once per telemetry tick).
void maybeTakePhoto() {
  if (!camOk) { manualPhotoPending = false; return; }
  if (phase != PH_IDLE) return;                           // still busy with the previous photo

  unsigned long now = millis();
  bool alertPhoto = alertActive &&
                    (!alertPhotoTaken || now - lastAlertPhotoMs >= ALERT_PHOTO_COOLDOWN_MS);
  if (!alertPhoto && !manualPhotoPending) return;

  if (!cameraStart()) {                                   // switch the camera on
    Serial.println("Camera could not be started");
    manualPhotoPending = false;
    return;
  }

  if (alertPhoto) {
    alertPhotoTaken  = true;
    lastAlertPhotoMs = now;
    saveFullResToSD();                                    // 5 MP -> SD card
  }
  manualPhotoPending = false;
  if (captureThumbnail()) startSendingThumbnail();        // thumbnail -> radio
  cameraStop();                                           // and off again
}

// =====================================================================
//  SETUP / LOOP
// =====================================================================
void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("\n=== AER817 on-board firmware ===");

  // Two hardware UARTs: Serial1 = GPS, Serial2 = radio (PJ26)
  Serial1.setRxBufferSize(1024);
  Serial1.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  Serial2.setRxBufferSize(512);
  Serial2.begin(RADIO_BAUD, SERIAL_8N1, RADIO_RX_PIN, RADIO_TX_PIN);

  // Thermal camera on I2C port 0 (the camera driver uses port 1, so no clash)
  Wire.begin(THERMAL_SDA, THERMAL_SCL);
  tryInitThermal();
  Serial.printf("Thermal camera: %s\n", thermalOk ? "OK" : "NOT FOUND");

  SD_MMC.setPins(SD_CLK_PIN, SD_CMD_PIN, SD_D0_PIN);
  sdOk = SD_MMC.begin("/sdcard", true);                  // true = 1-bit mode
  Serial.printf("SD card: %s\n", sdOk ? "OK" : "NOT FOUND");

  camOk = initCamera();                                  // test at boot...
  cameraRunning = camOk;
  cameraStop();                                          // ...then switch it off until needed
  Serial.printf("Camera: %s\n", camOk ? "OK" : "FAILED");

  lastTelemetryMs = millis() - TELEMETRY_INTERVAL_MS;    // first telemetry right away
  lastRadioTxMs   = millis() - TX_GAP_MS;
}

void loop() {
  feedGps();
  readRadio();

  // ---- Every 5 s: thermal + telemetry (+ start a photo if needed).
  //      Not while a photo is being sent: then the radio only carries the photo. ----
  if (phase == PH_IDLE && millis() - lastTelemetryMs >= TELEMETRY_INTERVAL_MS && radioIdle()) {
    lastTelemetryMs = millis();
    readThermal();
    sendTelemetry();
    maybeTakePhoto();            // can take a few seconds; the ground station reply waits in the UART buffer
  }

  // ---- Photo sending (does nothing when no photo is in progress) ----
  photoStep();
}
