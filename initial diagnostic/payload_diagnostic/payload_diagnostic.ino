// 817 Project: USB sensor diagnostic. Set the four GPIOs to match YOUR wiring.
// This sketch does not drive the PJ26 or camera.
#include <Wire.h>
#include <Adafruit_AMG88xx.h>
#include <TinyGPSPlus.h>

constexpr int I2C_SDA = 41; // CHANGE to ESP32 GPIO connected to AMG8833 SDA
constexpr int I2C_SCL = 42; // CHANGE to ESP32 GPIO connected to AMG8833 SCL
constexpr int GPS_RX = 1;  // CHANGE to ESP32 GPIO connected to GPS TX
constexpr int GPS_TX = 2;  // CHANGE to ESP32 GPIO connected to GPS RX, or leave -1
constexpr float ALERT_C = 40.0f; // Bench-test placeholder, not a validated fire threshold
constexpr unsigned long PERIOD_MS = 2000;

Adafruit_AMG88xx thermal;
TinyGPSPlus gps;
HardwareSerial gpsSerial(1);
bool thermalOK = false;
bool gpsOK = false;
unsigned long previous = 0;

void setup() {
  Serial.begin(115200);
  delay(1000);
  if (I2C_SDA >= 0 && I2C_SCL >= 0 && I2C_SDA != I2C_SCL) {
    Wire.begin(I2C_SDA, I2C_SCL);
    thermalOK = thermal.begin(0x69, &Wire);
    if (!thermalOK) thermalOK = thermal.begin(0x68, &Wire);
  }
  if (GPS_RX >= 0) {
    gpsSerial.begin(9600, SERIAL_8N1, GPS_RX, GPS_TX);
    gpsOK = true;
  }
  Serial.println("# USB diagnostic started. Configure GPIOs in sketch.");
}

void loop() {
  if (gpsOK) while (gpsSerial.available()) gps.encode(gpsSerial.read());
  if (millis() - previous < PERIOD_MS) return;
  previous = millis();

  float pixels[64];
  if (thermalOK) thermal.readPixels(pixels);
  // The Adafruit readPixels API does not expose a per-frame success status.
  // Reset or reinitialize if you observe disconnected or implausible readings.
  float peak = -1000;
  if (thermalOK) for (float pixel : pixels) if (isfinite(pixel) && pixel > peak) peak = pixel;

  Serial.print("{\"type\":\"telemetry\",\"ms\":"); Serial.print(millis());
  Serial.print(",\"thermal_ok\":"); Serial.print(thermalOK ? "true" : "false");
  Serial.print(",\"peak_c\":"); if (thermalOK && peak > -1000) Serial.print(peak, 2); else Serial.print("null");
  Serial.print(",\"alert\":"); Serial.print(thermalOK && peak >= ALERT_C ? "true" : "false");
  bool fix = gpsOK && gps.location.isValid() && gps.location.age() < 5000;
  Serial.print(",\"gps_valid\":"); Serial.print(fix ? "true" : "false");
  Serial.print(",\"lat\":"); if (fix) Serial.print(gps.location.lat(), 6); else Serial.print("null");
  Serial.print(",\"lon\":"); if (fix) Serial.print(gps.location.lng(), 6); else Serial.print("null");
  Serial.print(",\"satellites\":"); if (gps.satellites.isValid() && gps.satellites.age() < 5000) Serial.print(gps.satellites.value()); else Serial.print("null");
  Serial.print(",\"pixels\":");
  if (!thermalOK) Serial.print("null");
  else {
    Serial.print('[');
    for (int i = 0; i < 64; i++) {
      if (i) Serial.print(',');
      if (isfinite(pixels[i])) Serial.print(pixels[i], 2); else Serial.print("null");
    }
    Serial.print(']');
  }
  Serial.println('}');
}
