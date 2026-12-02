// lora_rssi_sweep.ino
// Run this on the RECEIVER ESP32 (RFM9x). It does NOT decode anything. It just measures raw radio energy
// at each frequency, so it finds the drone's transmitter even if the LoRa settings are unknown.
// The drone sends something every 5 s, so each frequency is watched for 5.5 s and the strongest reading is kept.
// Serial monitor: 115200 baud. Keep the drone powered, antennas attached, units 1-2 m apart.
// Library: "LoRa" by Sandeep Mistry.

#include <SPI.h>
#include <LoRa.h>

#define LORA_SCK   18
#define LORA_MISO  19
#define LORA_MOSI  23
#define LORA_CS     5
#define LORA_RST   27
#define LORA_DIO0  26

const float START_MHZ = 862.0;     // the RFM9x can listen from about 862 MHz up
const float END_MHZ   = 930.0;     // narrow to 902..928 for a quicker (~5 min) first run
const float STEP_MHZ  = 0.5;       // keep the step no bigger than the receiver bandwidth below, so there are no gaps
const long  RX_BW     = 500000;    // 500000 for the wide sweep; 62500 with STEP_MHZ 0.05 for a fine sweep
const unsigned long DWELL_MS = 5500;
const int   HIT_DBM = -90;         // anything stronger than this is reported (noise is around -105 to -115)

void setup() {
  Serial.begin(115200);
  delay(1000);
  SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_CS);
  LoRa.setPins(LORA_CS, LORA_RST, LORA_DIO0);
  if (!LoRa.begin(915E6)) {
    Serial.println("LoRa init failed - check wiring");
    while (true) delay(1000);
  }
  LoRa.setSignalBandwidth(RX_BW);
  LoRa.setSpreadingFactor(7);

  int steps = (int)((END_MHZ - START_MHZ) / STEP_MHZ) + 1;
  Serial.printf("Sweeping %.1f - %.1f MHz, %d steps, about %d minutes. Hits print immediately.\n",
                START_MHZ, END_MHZ, steps, (int)(steps * DWELL_MS / 60000UL) + 1);

  float bestMhz = 0;
  int   bestDbm = -200;

  for (int i = 0; i < steps; i++) {
    float mhz = START_MHZ + i * STEP_MHZ;
    LoRa.setFrequency((long)(mhz * 1E6));
    LoRa.receive();                              // continuous receive so the RSSI reading is live

    int peak = -200;
    unsigned long t0 = millis();
    while (millis() - t0 < DWELL_MS) {
      int r = LoRa.rssi();
      if (r > peak) peak = r;
    }

    if (peak > bestDbm) { bestDbm = peak; bestMhz = mhz; }
    if (peak > HIT_DBM)  Serial.printf("ENERGY at %.2f MHz: peak %d dBm\n", mhz, peak);
    else if (i % 10 == 0) Serial.printf("... %.2f MHz (peak %d dBm)\n", mhz, peak);
  }

  Serial.printf("\nDone. Strongest reading: %.2f MHz at %d dBm\n", bestMhz, bestDbm);
  Serial.println("If that is above about -90 dBm, the drone transmits there. If everything is near -110, no RF was heard.");
}

void loop() {}