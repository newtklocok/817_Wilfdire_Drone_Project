#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_AMG88xx.h>
#include <TinyGPSPlus.h>

#if !defined(CONFIG_IDF_TARGET_ESP32)
#error "This pin map is for the classic ESP32. Select ESP32 Dev Module for a WROOM-32 dev board."
#endif

constexpr int THERMAL_SDA = 21;
constexpr int THERMAL_SCL = 22;
constexpr int GPS_RX = 32;    // ESP32 RX <- NEO-6M TX
constexpr int GPS_TX = 33;    // ESP32 TX -> NEO-6M RX, optional
constexpr int RADIO_RX = 25;  // ESP32 RX <- airborne PJ26 PA9
constexpr int RADIO_TX = 26;  // ESP32 TX -> airborne PJ26 PA10

constexpr unsigned long GPS_BAUD = 9600;
constexpr unsigned long RADIO_BAUD = 9600;
constexpr unsigned long TELEMETRY_MS = 5000;
constexpr unsigned long GPS_FIX_MAX_AGE_MS = 10000;

Adafruit_AMG88xx thermal;
TinyGPSPlus gps;
float pixels[64] = {};
float threshold = 40.0f;
uint8_t thermalAddress = 0;
uint32_t sequence = 0;
unsigned long lastTelemetry = 0;
char command[48] = {};
size_t commandLength = 0;
bool commandOverflow = false;

bool i2cPresent(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission() == 0;
}

bool readThermalFrame(float& peak) {
  if (!thermalAddress || !i2cPresent(thermalAddress)) {
    thermalAddress = 0;
    for (uint8_t address : {0x69, 0x68}) {
      if (i2cPresent(address) && thermal.begin(address)) {
        thermalAddress = address;
        break;
      }
    }
  }
  if (!thermalAddress) return false;

  constexpr size_t FRAME_BYTES = 128;
  Wire.beginTransmission(thermalAddress);
  Wire.write(0x80);
  if (Wire.endTransmission(false) != 0 ||
      Wire.requestFrom(thermalAddress, FRAME_BYTES) != FRAME_BYTES) {
    thermalAddress = 0;
    Serial.println("AMG8833: I2C frame read failed");
    return false;
  }

  // Wide corruption guard. Panasonic rates the AMG8833 for 0–80 °C.
  constexpr int MAX_QUARTER_DEGREES = 510;
  peak = -MAX_QUARTER_DEGREES * 0.25f;

  for (float& pixel : pixels) {
    int low = Wire.read();
    int high = Wire.read();
    if (low < 0 || high < 0) return false;

    int raw = ((high & 0x0F) << 8) | low;
    if (raw & 0x0800) raw -= 0x1000;
    if (raw < -MAX_QUARTER_DEGREES || raw > MAX_QUARTER_DEGREES) {
      Serial.println("AMG8833: invalid pixel data");
      return false;
    }

    pixel = raw * 0.25f;
    if (pixel > peak) peak = pixel;
  }
  return true;
}

bool readThermal(float& peak) {
  if (readThermalFrame(peak)) return true;
  memset(pixels, 0, sizeof(pixels));
  peak = 0;
  return false;
}

uint8_t checksum(const char* data, size_t length) {
  uint8_t result = 0;
  for (size_t i = 0; i < length; ++i) result ^= (uint8_t)data[i];
  return result;
}

void sendTelemetry() {
  float peak;
  bool thermalOk = readThermal(peak);
  bool alert = thermalOk && peak > threshold;
  bool hasLocation = gps.location.isValid();
  bool gpsFix = hasLocation && gps.location.age() < GPS_FIX_MAX_AGE_MS;
  double latitude = hasLocation ? gps.location.lat() : 0;
  double longitude = hasLocation ? gps.location.lng() : 0;
  unsigned long satellites = gps.satellites.isValid() ? gps.satellites.value() : 0;

  // The 8x8 grid uses two hex digits per pixel in 0.5 degree steps.
  char grid[129];
  for (size_t i = 0; i < 64; ++i) {
    int value = constrain((int)lroundf(pixels[i] * 2.0f), 0, 255);
    snprintf(grid + 2 * i, 3, "%02X", (unsigned)value);
  }

  char line[241];
  int length = snprintf(
    line, sizeof(line), "T,%lu,%.1f,%d,%.1f,%d,%.6f,%.6f,%lu,%lu,%d,%s",
    (unsigned long)sequence++, threshold, (int)alert, peak, (int)gpsFix,
    latitude, longitude, satellites, millis() / 1000UL, (int)thermalOk, grid
  );
  if (length < 0 || length > (int)sizeof(line) - 5) return;

  snprintf(line + length, 5, "*%02X\n", (unsigned)checksum(line, length));
  Serial2.write((const uint8_t*)line, length + 4);
  Serial.print(line);
}

void handleCommand(char* line) {
  char* star = strrchr(line, '*');
  if (!star || strlen(star) != 3 || strncmp(line, "C,", 2) != 0) return;
  if (!isxdigit((unsigned char)star[1]) || !isxdigit((unsigned char)star[2])) return;
  if (checksum(line, star - line) != strtoul(star + 1, nullptr, 16)) return;

  *star = '\0';
  char* end;
  const char* number = line + 2;
  float newThreshold = strtof(number, &end);
  if (end != number && *end == '\0' && newThreshold >= 1 && newThreshold <= 120) {
    if (threshold != newThreshold) {
      threshold = newThreshold;
      Serial.printf("New alert threshold: %.1f C\n", threshold);
    }
  }
}

void readRadio() {
  while (Serial2.available()) {
    char c = Serial2.read();
    if (c == '\n') {
      if (!commandOverflow && commandLength > 0) {
        command[commandLength] = '\0';
        handleCommand(command);
      }
      commandLength = 0;
      commandOverflow = false;
    } else if (c != '\r' && !commandOverflow) {
      if (commandLength < sizeof(command) - 1) command[commandLength++] = c;
      else commandOverflow = true;
    }
  }
}

void setup() {
  Serial.begin(115200);
  Wire.begin(THERMAL_SDA, THERMAL_SCL);
  Serial1.setRxBufferSize(1024);
  Serial1.begin(GPS_BAUD, SERIAL_8N1, GPS_RX, GPS_TX);
  Serial2.begin(RADIO_BAUD, SERIAL_8N1, RADIO_RX, RADIO_TX);
  lastTelemetry = millis() - TELEMETRY_MS;
}

void loop() {
  while (Serial1.available()) gps.encode(Serial1.read());
  readRadio();

  if (millis() - lastTelemetry >= TELEMETRY_MS) {
    lastTelemetry = millis();
    sendTelemetry();
  }
}