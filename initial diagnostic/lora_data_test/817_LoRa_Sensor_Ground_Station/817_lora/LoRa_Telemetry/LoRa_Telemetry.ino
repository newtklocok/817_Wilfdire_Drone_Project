#include <Wire.h>
#include <Adafruit_AMG88xx.h>
#include <TinyGPSPlus.h>
#include <HardwareSerial.h>

// Match these to your tested wiring.
constexpr int THERMAL_SDA = 41;
constexpr int THERMAL_SCL = 42;
constexpr int GPS_RX = 1;   // GPS TX -> GPIO 1
constexpr int GPS_TX = 2;   // GPS RX -> GPIO 2; -1 if not connected
constexpr int RADIO_TX = 47; // GPIO 47 -> airborne PJ26 PA10 (RX)
constexpr unsigned long PACKET_GAP_MS = 600; // provisional; tune after testing
constexpr unsigned long FRAME_PAUSE_MS = 1000;

HardwareSerial radio(2);
HardwareSerial gpsSerial(1);
TinyGPSPlus gps;
Adafruit_AMG88xx thermal;
float pixels[64];
bool sensorReady = false;
uint32_t frameNumber = 0;
int nextPart = -1; // -1 starts a new cycle; 0-7 send thermal rows; 8 sends GPS
unsigned long nextSend = 0;

// Checksum is XOR of characters before '*'; newline marks the end of a message.
void sendPacket(const String &body) {
  uint8_t checksum = 0;
  for (size_t i = 0; i < body.length(); ++i) checksum ^= (uint8_t)body[i];
  char suffix[6];
  snprintf(suffix, sizeof(suffix), "*%02X\n", checksum);
  radio.print(body);
  radio.print(suffix);
  Serial.print("TX "); Serial.print(body); Serial.print(suffix);
}

void startCycle() {
  frameNumber++;
  if (!sensorReady) {
    sensorReady = thermal.begin(0x69, &Wire);
    if (!sensorReady) sensorReady = thermal.begin(0x68, &Wire);
  }
  if (sensorReady) thermal.readPixels(pixels);
  // readPixels doesn't report transfer failure; the value checks here do not
  // prove the sensor is still connected. Check measurements during testing.
  bool plausible = sensorReady;
  if (plausible) for (int i = 0; i < 64; ++i)
    if (!isfinite(pixels[i]) || pixels[i] < -40 || pixels[i] > 125) plausible = false;
  if (!plausible) {
    sensorReady = false;
    sendPacket("@E," + String(frameNumber) + ",THERMAL");
    nextPart = 8;
  } else {
    nextPart = 0;
  }
}

void sendRow() {
  String line = "@T," + String(frameNumber) + "," + String(nextPart);
  // Integers are tenths of a degree C; signed values are supported.
  for (int col = 0; col < 8; ++col) line += "," + String((int)lroundf(pixels[nextPart * 8 + col] * 10));
  sendPacket(line);
  nextPart++;
}

void sendGPS() {
  bool valid = gps.location.isValid() && gps.location.age() < 5000;
  String line = "@G," + String(frameNumber) + ",";
  if (valid) {
    line += "1," + String(gps.location.lat(), 6) + "," + String(gps.location.lng(), 6);
  } else line += "0,,";
  line += ",";
  if (gps.satellites.isValid() && gps.satellites.age() < 5000) line += String(gps.satellites.value());
  sendPacket(line);
  nextPart = -1;
}

void setup() {
  Serial.begin(115200);
  Wire.begin(THERMAL_SDA, THERMAL_SCL);
  gpsSerial.begin(9600, SERIAL_8N1, GPS_RX, GPS_TX);
  radio.begin(9600, SERIAL_8N1, -1, RADIO_TX);
  delay(500);
  Serial.println("LoRa sensor telemetry started.");
}

void loop() {
  while (gpsSerial.available()) gps.encode(gpsSerial.read());
  unsigned long now = millis();
  if ((long)(now - nextSend) >= 0) {
    if (nextPart == -1) startCycle();
    else if (nextPart < 8) sendRow();
    else sendGPS();
    nextSend = millis() + (nextPart == -1 ? FRAME_PAUSE_MS : PACKET_GAP_MS);
  }
}
