#include <Wire.h>
#include <TinyGPSPlus.h>
#include <Adafruit_AMG88xx.h>

// ============================ SETTINGS ============================
const int THERMAL_SDA  = 21;
const int THERMAL_SCL  = 22;
const int GPS_RX_PIN   = 16;     // ESP32 RX2  <-  GPS TX
const int GPS_TX_PIN   = 17;     // ESP32 TX2  ->  GPS RX
const int RADIO_RX_PIN = 19;     // ESP32 D19  <-  PJ26 TX
const int RADIO_TX_PIN = 18;     // ESP32 D18  ->  PJ26 RX

const unsigned long GPS_BAUD   = 9600;
const unsigned long RADIO_BAUD = 9600;     // must match the PJ26 firmware

const unsigned long TELEMETRY_INTERVAL_MS = 5000;

// ============================== STATE ==============================
HardwareSerial& GpsSerial   = Serial2;
HardwareSerial& RadioSerial = Serial1;     // remapped to pins 18/19 in setup()

TinyGPSPlus      gps;
Adafruit_AMG88xx amg;

float    threshold = 40.0;                 // deg C, changed by the ground station
float    pixels[64];
float    maxTemp = 0;
bool     alertActive = false;
bool     thermalOk = false;
uint8_t  amgAddr = 0x69;
uint32_t seq = 0;
unsigned long lastTelemetryMs = 0;
String   rxLine;

// ============================== RADIO ==============================
uint8_t xorChecksum(const char* s, size_t n) {
  uint8_t c = 0;
  for (size_t i = 0; i < n; i++) c ^= (uint8_t)s[i];
  return c;
}

// adds "*XX\n" and writes the whole line in one go
void sendLine(const char* body) {
  size_t len = strlen(body);
  if (len > 240) { Serial.println("ERROR: line too long, not sent"); return; }
  char out[256];
  memcpy(out, body, len);
  snprintf(out + len, 5, "*%02X\n", xorChecksum(body, len));
  RadioSerial.write((const uint8_t*)out, len + 4);
}

// line example:  C,45.0*3B
void handleCommand(String line) {
  line.trim();
  Serial.printf("RX line: %s\n", line.c_str());
  int star = line.lastIndexOf('*');
  if (star < 0 || (int)line.length() < star + 3) return;
  uint8_t given = (uint8_t)strtol(line.substring(star + 1).c_str(), NULL, 16);
  if (xorChecksum(line.c_str(), star) != given) { Serial.println("  -> bad checksum, ignored"); return; }
  if (!line.startsWith("C,")) return;

  float thr = line.substring(2, star).toFloat();
  if (thr > 0 && thr < 120) {
    threshold = thr;
    Serial.printf("  -> new threshold %.1f C\n", threshold);
  }
}

void readRadio() {
  while (RadioSerial.available()) {
    char c = RadioSerial.read();
    if (c == '\n') {
      if (rxLine.length() > 0) handleCommand(rxLine);
      rxLine = "";
    } else if (c != '\r') {
      if (rxLine.length() < 80) rxLine += c;
      else rxLine = "";                         // too long = garbage, start over
    }
  }
}

// ============================ THERMAL ==============================
bool i2cPresent(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

void tryInitThermal() {
  uint8_t addr = i2cPresent(0x69) ? 0x69 : (i2cPresent(0x68) ? 0x68 : 0);   // boards use 0x69 or 0x68
  thermalOk = (addr != 0) && amg.begin(addr);
  if (thermalOk) amgAddr = addr;
}

void readThermal() {
  if (thermalOk && !i2cPresent(amgAddr)) thermalOk = false;   // sensor unplugged?
  if (!thermalOk) tryInitThermal();                            // try again every tick

  if (thermalOk) amg.readPixels(pixels);
  else           memset(pixels, 0, sizeof(pixels));

  maxTemp = 0;
  for (int i = 0; i < 64; i++) if (pixels[i] > maxTemp) maxTemp = pixels[i];
  alertActive = thermalOk && (maxTemp > threshold);
}

// ============================ TELEMETRY ============================
void sendTelemetry() {
  char grid[129];                                   // 64 pixels -> 128 hex characters
  for (int i = 0; i < 64; i++) {
    int v = (int)lroundf(pixels[i] * 2.0f);
    if (v < 0)   v = 0;
    if (v > 255) v = 255;
    snprintf(grid + 2 * i, 3, "%02X", v);
  }

  bool   fix  = gps.location.isValid() && gps.location.age() < 10000;
  double lat  = gps.location.isValid() ? gps.location.lat() : 0.0;   // last known position if no live fix
  double lon  = gps.location.isValid() ? gps.location.lng() : 0.0;
  int    sats = gps.satellites.isValid() ? (int)gps.satellites.value() : 0;

  char body[256];
  snprintf(body, sizeof(body), "T,%lu,%.1f,%d,%.1f,%d,%d,%.6f,%.6f,%d,%lu,%s",
           (unsigned long)seq++, threshold, alertActive ? 1 : 0, maxTemp,
           thermalOk ? 1 : 0, fix ? 1 : 0, lat, lon, sats, millis() / 1000UL, grid);
  sendLine(body);

  Serial.printf("TX #%lu  max=%.1fC  thr=%.1fC  alert=%d  thermal=%s  gps=%s (%d sats)\n",
                (unsigned long)(seq - 1), maxTemp, threshold, alertActive ? 1 : 0,
                thermalOk ? "OK" : "MISSING", fix ? "fix" : "no fix", sats);
}

// ============================ SETUP / LOOP =========================
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== AER817 simple on-board firmware ===");

  GpsSerial.setRxBufferSize(1024);
  GpsSerial.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
  RadioSerial.begin(RADIO_BAUD, SERIAL_8N1, RADIO_RX_PIN, RADIO_TX_PIN);

  Wire.begin(THERMAL_SDA, THERMAL_SCL);
  tryInitThermal();
  Serial.printf("Thermal camera: %s\n", thermalOk ? "OK" : "NOT FOUND (check wiring)");

  lastTelemetryMs = millis() - TELEMETRY_INTERVAL_MS;   // first telemetry right away
}

void loop() {
  while (GpsSerial.available()) gps.encode(GpsSerial.read());   // keep the GPS parser fed
  readRadio();

  if (millis() - lastTelemetryMs >= TELEMETRY_INTERVAL_MS) {
    lastTelemetryMs = millis();
    readThermal();
    sendTelemetry();
  }
}
