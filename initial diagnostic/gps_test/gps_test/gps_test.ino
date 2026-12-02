#include <HardwareSerial.h>

HardwareSerial gpsSerial(1);

void setup() {
  // Communication from the ESP32 to your computer
  Serial.begin(115200);

  // Communication from the GPS to the ESP32
  // 9600 baud, ESP32 receives on GPIO 1
  gpsSerial.begin(9600, SERIAL_8N1, 1, -1);

  delay(1000);
  Serial.println("Listening for GPS data...");
}

void loop() {
  // Print any characters received from the GPS
  while (gpsSerial.available()) {
    Serial.write(gpsSerial.read());
  }
}