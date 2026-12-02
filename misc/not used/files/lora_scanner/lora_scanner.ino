// lora_scanner.ino
// Run this on the RECEIVER ESP32 (RFM9x). It listens with every common LoRa setting in turn
// and stops as soon as it hears the drone, printing the settings that worked.
// Serial monitor: 115200 baud. The drone must be powered and sending (telemetry every 5 s).
// Library: "LoRa" by Sandeep Mistry.

#include <SPI.h>
#include <LoRa.h>

#define LORA_SCK   18
#define LORA_MISO  19
#define LORA_MOSI  23
#define LORA_CS     5
#define LORA_RST   27
#define LORA_DIO0  26

const long FREQ = 915E6;                         // if nothing is found, try 914E6 / 916E6 / 902.3E6 etc.
const int  SYNC_WORDS[] = {0x12, 0x34};
const long BWS[]        = {125000, 250000, 500000};

void setup() {
  Serial.begin(115200);
  delay(1000);
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_CS);
  LoRa.setPins(LORA_CS, LORA_RST, LORA_DIO0);
  if (!LoRa.begin(FREQ)) {
    Serial.println("LoRa init failed - check wiring");
    while (true) delay(1000);
  }
  Serial.println("Scanning... (takes up to ~6 minutes)");

  for (int s = 0; s < 2; s++) {
    for (int b = 0; b < 3; b++) {
      for (int sf = 7; sf <= 12; sf++) {
        LoRa.setSyncWord(SYNC_WORDS[s]);
        LoRa.setSignalBandwidth(BWS[b]);
        LoRa.setSpreadingFactor(sf);
        Serial.printf("trying sync 0x%02X  BW %ld  SF%d\n", SYNC_WORDS[s], BWS[b], sf);

        unsigned long dwell = (sf >= 10) ? 14000 : 6000;     // a packet is sent every 5 s; slow settings need longer
        unsigned long t0 = millis();
        while (millis() - t0 < dwell) {
          int n = LoRa.parsePacket();
          if (n > 0) {
            Serial.printf("\n*** HEARD A PACKET ***\nsync 0x%02X  BW %ld  SF%d  RSSI %d  SNR %.1f  %d bytes\n",
                          SYNC_WORDS[s], BWS[b], sf, LoRa.packetRssi(), LoRa.packetSnr(), n);
            Serial.println("Payload:");
            while (LoRa.available()) Serial.write(LoRa.read());
            Serial.println("\nPut these values into lora_receiver.ino (SF, BW, SYNCWORD).");
            while (true) delay(1000);
          }
        }
      }
    }
  }
  Serial.println("Nothing heard. Check antennas, distance (keep them 1-2 m apart), and FREQ.");
}

void loop() {}