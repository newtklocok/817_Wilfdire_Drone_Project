/*
  AER 817 - Ground ESP32 Wi-Fi / USB serial bridge

  Arduino IDE: select your ground ESP32 board with Espressif Arduino core 3.x.
  For a native USB port, enable USB CDC On Boot if your board has that option.
  Set the same SSID and password in the onboard sketch.

  The onboard ESP32 joins this board's private Wi-Fi access point.
  The computer connects to this board at 115200 baud over USB serial and
  keeps using its usual internet connection for the ground station map.
*/
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>

const char WIFI_SSID[] = "AER817-Ground";
const char WIFI_PASSWORD[] = "AER817-Field-42";
const IPAddress GROUND_IP(192, 168, 4, 1);
const IPAddress SUBNET_MASK(255, 255, 255, 0);
const uint16_t LINK_PORT = 4210;
const unsigned long USB_BAUD = 115200;
const unsigned long START_RETRY_MS = 5000;
const unsigned long PEER_TIMEOUT_MS = 15000;
const size_t MAX_LINE_BYTES = 900; // Includes the newline.

WiFiUDP udp;
bool bridgeReady = false;
unsigned long lastStartAttempt = 0;
bool havePeer = false;
IPAddress peerIp;
unsigned long lastPeerPacket = 0;

char serialLine[MAX_LINE_BYTES];
size_t serialLength = 0;
bool discardSerialLine = false;

// Accept a single printable, checksummed protocol line.
bool validLine(const char* line, size_t length) {
  if (length < 7 || length > MAX_LINE_BYTES || line[1] != ',' ||
      line[length - 4] != '*' || line[length - 1] != '\n') return false;
  uint8_t checksum = 0;
  for (size_t i = 0; i < length - 4; i++) {
    if (line[i] < ' ' || line[i] > '~') return false;
    checksum ^= (uint8_t)line[i];
  }
  char expected[3];
  snprintf(expected, sizeof(expected), "%02X", checksum);
  return strncasecmp(line + length - 3, expected, 2) == 0;
}

void startBridge() {
  lastStartAttempt = millis();
  if (!WiFi.softAPConfig(GROUND_IP, GROUND_IP, SUBNET_MASK) ||
      !WiFi.softAP(WIFI_SSID, WIFI_PASSWORD, 1, false, 1) ||
      !udp.begin(LINK_PORT)) {
    Serial.println("# Wi-Fi bridge could not start. Retrying in 5 seconds.");
    return;
  }
  bridgeReady = true;
  Serial.println("# Wi-Fi bridge ready. Waiting for the onboard ESP32.");
}

void readWifi() {
  char packet[MAX_LINE_BYTES];
  for (int count = 0; count < 4; count++) {
    int length = udp.parsePacket();
    if (length <= 0) break;
    if (length <= (int)sizeof(packet) && udp.remotePort() == LINK_PORT &&
        udp.read(packet, length) == length &&
        (packet[0] == 'T' || packet[0] == 'P') && validLine(packet, length)) {
      if (!havePeer) Serial.println("# Onboard ESP32 linked over Wi-Fi.");
      peerIp = udp.remoteIP();
      havePeer = true;
      lastPeerPacket = millis();
      Serial.write((const uint8_t*)packet, length);
    }
    udp.clear();
  }
}

void readSerial() {
  // Keep checking Wi-Fi while the computer sends serial data.
  for (int count = 0; count < 256 && Serial.available(); count++) {
    char next = Serial.read();
    if (next == '\n') {
      if (!discardSerialLine) {
        if (serialLength && serialLine[serialLength - 1] == '\r') serialLength--;
        serialLine[serialLength++] = '\n';
        if (havePeer && serialLine[0] == 'C' && validLine(serialLine, serialLength) &&
            udp.beginPacket(peerIp, LINK_PORT)) {
          udp.write((const uint8_t*)serialLine, serialLength);
          udp.endPacket();
        }
      }
      serialLength = 0;
      discardSerialLine = false;
    } else if (!discardSerialLine) {
      if (serialLength < sizeof(serialLine) - 1) serialLine[serialLength++] = next;
      else discardSerialLine = true;
    }
  }
}

void setup() {
  Serial.begin(USB_BAUD);
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  startBridge();
}

void loop() {
  if (!bridgeReady && millis() - lastStartAttempt >= START_RETRY_MS) startBridge();
  if (bridgeReady) {
    readWifi();
    if (havePeer && millis() - lastPeerPacket >= PEER_TIMEOUT_MS) {
      havePeer = false;
      Serial.println("# Onboard Wi-Fi link timed out.");
    }
  }
  readSerial();
  delay(1);
}
