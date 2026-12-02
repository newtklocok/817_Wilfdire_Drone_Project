// Libraries: TinyGPSPlus, Adafruit AMG88xx Library.

#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include <TinyGPSPlus.h>
#include <Adafruit_AMG88xx.h>
#include "esp_wifi.h"

// Settings
const int THERMAL_SDA = 41;
const int THERMAL_SCL = 42;
const int GPS_RX_PIN = 2; // ESP32 RX <- GPS TX
const int GPS_TX_PIN = 1; // ESP32 TX -> GPS RX
const unsigned long GPS_BAUD = 9600;

const char WIFI_SSID[] = "AER817-Ground"; // same as ground_esp_wifi.ino
const char WIFI_PASSWORD[] = "AER817-Field-42";
const IPAddress GROUND_IP(192, 168, 4, 1);
const uint16_t LINK_PORT = 4210;
const bool USE_LONG_RANGE = true; // must match ground_esp_wifi.ino

const unsigned long SEND_INTERVAL_MS = 1500;

// State
TinyGPSPlus gps;
Adafruit_AMG88xx amg;
WiFiUDP udp;
bool thermalOk = false;
uint8_t thermalAddr = 0x69;
float pixels[64];
uint32_t seq = 0;
unsigned long lastSendMs = 0;

bool i2cPresent(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

void startThermal() {
  if (amg.begin(0x69))      { thermalOk = true; thermalAddr = 0x69; }
  else if (amg.begin(0x68)) { thermalOk = true; thermalAddr = 0x68; }
  else                      { thermalOk = false; }
}

void sendTelemetry() {
  // Thermal: re-check the sensor every time so a loose wire is reported.
  if (thermalOk && !i2cPresent(thermalAddr)) thermalOk = false;
  if (!thermalOk) startThermal();
  if (thermalOk) amg.readPixels(pixels);
  else for (int i = 0; i < 64; i++) pixels[i] = 0;

  float maxTemp = pixels[0];
  for (int i = 1; i < 64; i++) if (pixels[i] > maxTemp) maxTemp = pixels[i];

  // GPS: lat/lon are the last known position, gpsFix says if it is live.
  bool fix = gps.location.isValid() && gps.location.age() < 5000;
  double lat = gps.location.isValid() ? gps.location.lat() : 0.0;
  double lon = gps.location.isValid() ? gps.location.lng() : 0.0;
  int sats = gps.satellites.isValid() ? (int)gps.satellites.value() : 0;

  // Create telemetry packet
  String line = "T," + String(seq++) + "," + String(thermalOk ? 1 : 0) + "," +
                String(maxTemp, 1) + "," + String(fix ? 1 : 0) + "," +
                String(lat, 6) + "," + String(lon, 6) + "," + String(sats) + "," +
                String(millis() / 1000);
  for (int i = 0; i < 64; i++) line += "," + String(pixels[i], 1);

  uint8_t checksum = 0;
  for (size_t i = 0; i < line.length(); i++) checksum ^= (uint8_t)line[i];
  char tail[6];
  snprintf(tail, sizeof(tail), "*%02X\n", checksum);
  line += tail;

  Serial.print(line);  // also shown in the Serial Monitor
  if (WiFi.status() == WL_CONNECTED) {
    udp.beginPacket(GROUND_IP, LINK_PORT);
    udp.print(line);
    udp.endPacket();
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("=== AER817 onboard (thermal + GPS) ===");

  Wire.begin(THERMAL_SDA, THERMAL_SCL);
  startThermal();
  Serial.println(thermalOk ? "Thermal sensor: OK" : "Thermal sensor: NOT FOUND");

  Serial1.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);

  WiFi.mode(WIFI_STA);
  if (USE_LONG_RANGE) esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_LR);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

void loop() {
  while (Serial1.available()) gps.encode(Serial1.read());

  if (millis() - lastSendMs >= SEND_INTERVAL_MS) {
    lastSendMs = millis();
    sendTelemetry();
  }
}
