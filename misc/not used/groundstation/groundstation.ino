#include <SPI.h>
#include <LoRa.h>

// Pin mapping (ESP32 GPIO numbers)
#define LORA_SCK   18
#define LORA_MISO  19
#define LORA_MOSI  23
#define LORA_CS     5
#define LORA_RST   27
#define LORA_DIO0  26   // G0 on the breakout

#define LORA_FREQ  915E6

void setup() {
  Serial.begin(115200);
  while (!Serial) { delay(10); }

  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_CS);
  LoRa.setPins(LORA_CS, LORA_RST, LORA_DIO0);

  if (!LoRa.begin(LORA_FREQ)) {
    Serial.println("LoRa init failed. Check wiring.");
    while (true) { delay(1000); }
  }

  // These must match the transmitter. Defaults shown:
  // LoRa.setSpreadingFactor(7);
  // LoRa.setSignalBandwidth(125E3);
  // LoRa.setCodingRate4(5);
  // LoRa.setSyncWord(0x12);

  Serial.println("LoRa receiver ready on 915 MHz");
}

void loop() {
  int packetSize = LoRa.parsePacket();
  if (packetSize) {
    Serial.print("Received (");
    Serial.print(packetSize);
    Serial.print(" bytes): ");

    while (LoRa.available()) {
      Serial.write(LoRa.read());
    }

    Serial.print("  | RSSI: ");
    Serial.print(LoRa.packetRssi());
    Serial.print(" dBm, SNR: ");
    Serial.println(LoRa.packetSnr());
  }
}