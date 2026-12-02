// lora_receiver.ino
// ESP32 + Adafruit RFM9x (915 MHz) used as the ground-station radio.
//   drone  --LoRa-->  ESP32  --USB serial-->  groundstation.html   (every received packet is passed on unchanged)
//   groundstation.html  --USB serial-->  ESP32  --LoRa-->  drone   (every line the page sends is transmitted)
//
// Library: "LoRa" by Sandeep Mistry (Library Manager). Serial speed: 115200.

#include <SPI.h>
#include <LoRa.h>

// ---- Pins (ESP32 GPIO numbers) ----
#define LORA_SCK   18
#define LORA_MISO  19
#define LORA_MOSI  23
#define LORA_CS     5
#define LORA_RST   27
#define LORA_DIO0  26   // "G0" on the breakout

// ---- Radio settings: MUST be identical to the drone's LoRa module (check its datasheet / config) ----
const long FREQ     = 915E6;
const int  SF       = 7;        // spreading factor 6-12
const long BW       = 125E3;    // bandwidth
const int  CR       = 5;        // coding rate 4/5  (5 = 4/5 ... 8 = 4/8)
const int  SYNCWORD = 0x12;     // 0x12 = "private" network, 0x34 = "public" (LoRaWAN)
const int  TX_POWER = 17;       // dBm, used when sending commands to the drone

String cmdLine;                 // command being collected from the computer

void setup() {
  Serial.begin(115200);

  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_CS);
  LoRa.setPins(LORA_CS, LORA_RST, LORA_DIO0);
  if (!LoRa.begin(FREQ)) {
    Serial.println("# LoRa init failed - check wiring");
    while (true) delay(1000);
  }
  LoRa.setSpreadingFactor(SF);
  LoRa.setSignalBandwidth(BW);
  LoRa.setCodingRate4(CR);
  LoRa.setSyncWord(SYNCWORD);
  LoRa.setTxPower(TX_POWER);
  LoRa.enableCrc();

  Serial.println("# receiver ready");   // lines starting with '#' are only shown in the page's log
}

void loop() {
  // 1) radio -> computer: pass the packet through byte for byte (the drone's lines already end with '\n')
  if (LoRa.parsePacket() > 0) {
    while (LoRa.available()) Serial.write(LoRa.read());
  }

  // 2) computer -> radio: when a full line has arrived, send it to the drone
  while (Serial.available()) {
    char c = Serial.read();
    cmdLine += c;
    if (c == '\n') {
      LoRa.beginPacket();
      LoRa.print(cmdLine);
      LoRa.endPacket();               // blocks until sent; receiving continues on the next parsePacket()
      cmdLine = "";
    } else if (cmdLine.length() > 200) {
      cmdLine = "";                   // too long = garbage
    }
  }
}
