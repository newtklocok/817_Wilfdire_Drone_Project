#include <HardwareSerial.h>

// UART 1 is separate from the USB Serial Monitor connection.
HardwareSerial loraSerial(1);

constexpr int LORA_TX = 47;  // ESP32 TX -> PJ26 PA10 / RX

void setup() {
  // Messages from the ESP32 to the computer
  Serial.begin(115200);

  // Messages from the ESP32 to the airborne PJ26
  // -1 means we aren't using an ESP32 RX pin for this test.
  loraSerial.begin(9600, SERIAL_8N1, -1, LORA_TX);

  delay(1000);
  Serial.println("ESP32 LoRa test started.");
}

void loop() {
  loraSerial.println("Hello from the ESP32!");

  // This confirms the ESP32 attempted to send the message.
  Serial.println("Sent: Hello from the ESP32!");

  delay(10000);
}