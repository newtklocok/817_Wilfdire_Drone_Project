#include <WiFi.h>
#include <WiFiUdp.h>
#include "esp_wifi.h"

const char WIFI_SSID[] = "AER817-Ground"; // same as onboard
const char WIFI_PASSWORD[] = "AER817-Field-42";
const IPAddress GROUND_IP(192, 168, 4, 1);
const IPAddress SUBNET_MASK(255, 255, 255, 0);
const uint16_t LINK_PORT = 4210;
const bool USE_LONG_RANGE = true; // must match onboard

WiFiUDP udp;
char packet[1024];

void setup() {
  Serial.begin(115200);
  delay(1000);

  WiFi.mode(WIFI_AP);
  if (USE_LONG_RANGE) esp_wifi_set_protocol(WIFI_IF_AP, WIFI_PROTOCOL_LR);
  WiFi.softAPConfig(GROUND_IP, GROUND_IP, SUBNET_MASK);
  if (WiFi.softAP(WIFI_SSID, WIFI_PASSWORD) && udp.begin(LINK_PORT)) {
    Serial.println("# Ground ESP32 ready, waiting for the drone");
  } else {
    Serial.println("# Ground ESP32 Wi-Fi failed to start - press reset");
  }
}

void loop() {
  int length = udp.parsePacket();
  if (length > 0) {
    int n = udp.read(packet, sizeof(packet));
    if (n > 0) Serial.write((const uint8_t*)packet, n);
  }
  delay(1);
}
