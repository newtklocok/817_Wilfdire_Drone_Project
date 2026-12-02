#include <Wire.h>
#include <Adafruit_AMG88xx.h>
#include <TinyGPSPlus.h>
#include <HardwareSerial.h>

constexpr int THERMAL_SDA = 41;
constexpr int THERMAL_SCL = 42;
constexpr int GPS_RX = 2;      // GPS TX -> GPIO 1
constexpr int GPS_TX = 1;      // GPS RX -> GPIO 2
constexpr int RADIO_TX = 47;   // GPIO 47 -> airborne PJ26 PA10
constexpr int RADIO_RX = 21;   // GPIO 21 -> airborne PJ26 PA11
constexpr unsigned long AFTER_THERMAL_MS = 2000; // waiting time
constexpr unsigned long AFTER_GPS_MS = 2700;

HardwareSerial radio(2), gpsSerial(1);
TinyGPSPlus gps;
Adafruit_AMG88xx thermal;
bool thermalReady = false;
bool sendThermalNext = true;
uint32_t sequence = 0;
unsigned long lastSend = 0, waitMs = 0;

// 128 binary bytes -> 172 printable Base64 characters.
String encode64(const uint8_t *bytes, size_t len) {
  const char *alphabet = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  String result; result.reserve(((len + 2) / 3) * 4);
  for (size_t i = 0; i < len; i += 3) {
    uint32_t v = (uint32_t)bytes[i] << 16;
    if (i + 1 < len) v |= (uint32_t)bytes[i + 1] << 8;
    if (i + 2 < len) v |= bytes[i + 2];
    result += alphabet[(v >> 18) & 63];
    result += alphabet[(v >> 12) & 63];
    result += i + 1 < len ? alphabet[(v >> 6) & 63] : '=';
    result += i + 2 < len ? alphabet[v & 63] : '=';
  }
  return result;
}

void sendPacket(const String &body) {
  uint8_t checksum = 0;
  for (size_t i = 0; i < body.length(); i++) checksum ^= (uint8_t)body[i];
  char end[5]; snprintf(end, sizeof(end), "*%02X\n", checksum);
  String message = body + end;
  radio.write((const uint8_t *)message.c_str(), message.length());
  radio.flush(); // waits for local UART bytes, NOT LoRa transmission completion
  Serial.print("TX bytes="); Serial.print(message.length()); Serial.print(" "); Serial.print(message);
}

void sendThermalFrame() {
  sequence++;
  if (!thermalReady) {
    thermalReady = thermal.begin(0x69, &Wire);
    if (!thermalReady) thermalReady = thermal.begin(0x68, &Wire);
  }
  if (!thermalReady) { sendPacket("@E," + String(sequence) + ",THERMAL"); return; }
  float pixels[64];
  thermal.readPixels(pixels);
  uint8_t packed[128];
  for (int i = 0; i < 64; i++) {
    if (!isfinite(pixels[i]) || pixels[i] < -40 || pixels[i] > 125) {
      thermalReady = false; sendPacket("@E," + String(sequence) + ",THERMAL"); return;
    }
    // Signed integer tenths of a degree, low byte first.
    int16_t temp = (int16_t)lroundf(pixels[i] * 10);
    uint16_t bits = (uint16_t)temp;
    packed[2*i] = bits & 0xff;
    packed[2*i+1] = bits >> 8;
  }
  sendPacket("@B," + String(sequence) + "," + encode64(packed, sizeof(packed)));
}

void sendGPS() {
  bool valid = gps.location.isValid() && gps.location.age() < 5000;
  String message = "@G," + String(sequence) + ",";
  if (valid) message += "1," + String(gps.location.lat(), 6) + "," + String(gps.location.lng(), 6);
  else message += "0,,";
  message += ",";
  if (gps.satellites.isValid() && gps.satellites.age() < 5000) message += String(gps.satellites.value());
  sendPacket(message);
}

void setup() {
  Serial.begin(115200);
  Wire.begin(THERMAL_SDA, THERMAL_SCL);
  gpsSerial.begin(9600, SERIAL_8N1, GPS_RX, GPS_TX);
  radio.begin(9600, SERIAL_8N1, -1, RADIO_TX);
  Serial.println("Single-message thermal and separate GPS test started.");
}

void loop() {
  while (gpsSerial.available()) gps.encode(gpsSerial.read());
  if (millis() - lastSend < waitMs) return;
  if (sendThermalNext) { sendThermalFrame(); waitMs = AFTER_THERMAL_MS; }
  else { sendGPS(); waitMs = AFTER_GPS_MS; }
  sendThermalNext = !sendThermalNext;
  lastSend = millis();
}
