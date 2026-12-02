#include <Wire.h>

constexpr int I2C_SDA = 41;
constexpr int I2C_SCL = 42;

void setup() {
  Serial.begin(115200);
  delay(1000);

  Wire.begin(I2C_SDA, I2C_SCL);

  Serial.println("\nStarting I2C scanner...");
}

void loop() {
  int devicesFound = 0;

  Serial.println("\nScanning...");

  for (int address = 1; address < 127; address++) {
    Wire.beginTransmission(address);
    int result = Wire.endTransmission();

    if (result == 0) {
      Serial.print("Device found at 0x");

      if (address < 16) {
        Serial.print("0");
      }

      Serial.println(address, HEX);
      devicesFound++;
    }
  }

  if (devicesFound == 0) {
    Serial.println("No I2C devices found.");
  }

  delay(3000);
}