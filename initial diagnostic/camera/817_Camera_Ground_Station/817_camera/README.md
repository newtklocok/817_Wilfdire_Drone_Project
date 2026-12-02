# AER 817 camera + serial ground station

This is a USB bench test: camera, AMG8833 and NEO-6M connect to the ESP32. The browser connects directly to the ESP32 over USB. It does not yet use either PJ26 or LoRa, record to SD, or provide fire detection validated for field use. The thermal overlay is only an approximate 8x8 placement, not calibrated/registered to the optical lens. Sensor fields of view, placement and orientation may differ. GPS marker is payload position, not a hotspot position. Image and thermal data update independently: timestamps are shown and are not synchronized.

## Upload
1. Open `Camera_Serial/Camera_Serial.ino` in Arduino IDE. Keep it in its own `Camera_Serial` folder, not with other .ino sketches.
2. Install Arduino ESP32 board package; choose ESP32S3 Dev Module and the USB TTL COM port. Set USB CDC On Boot Disabled for TTL. Set Flash Size 16MB and PSRAM OPI PSRAM; menu names vary by ESP32 package version.
3. Install `Adafruit AMG88xx Library` plus its requested dependencies, and `TinyGPSPlus`.
4. Set THERMAL_SDA and THERMAL_SCL to your working wiring, currently 41 and 42 in the sketch. GPS_RX=1 means GPS TX goes to GPIO1. GPS_TX=2 means GPS RX goes to GPIO2. Validate wiring and power with USB disconnected. Pins 4-18 assigned to camera are based on the supplied board diagram.
5. Upload. If compiling fails, send the full error and board package version. If camera initialization fails, check ribbon seating/orientation with power off, PSRAM setting, exact camera and pinout. No actual hardware test or compilation has been performed by the author.
6. The sketch sends temperature/GPS every 2 seconds, and a JPEG approximately every 15 seconds. Click Take photo for an on-demand photo. At 115200 baud a base64 JPEG can take seconds to transfer and blocks GPS parsing while being sent. This is not real-time video. GPS can need time outdoors to obtain a fix.

## Open the ground station
1. Close the Arduino Serial Monitor; one program can use the COM port at a time.
2. In Windows Explorer open the `ground_station` folder. Click the address bar, type `cmd`, press Enter. Run `python -m http.server 8000` (or `py -m http.server 8000`). Keep that window open.
3. In desktop Chrome or Edge, open `http://localhost:8000`, select Connect, and choose the ESP32 COM port. To upload new Arduino code, disconnect in the webpage first.
4. A map appears when there is a valid GPS fix and internet access. Missing readings remain placeholders. If map tiles fail, coordinates may still be available. The map provider's servers receive your IP and requested map area. No API key is required.

## How the data moves
The ESP32 captures a QVGA JPEG with esp_camera, base64 encodes it and sends a JSON line at 115200 baud. Separate JSON lines hold the thermal matrix and GPS position. The webpage reads lines using Web Serial, displays the image and values, and draws a grid on the image. 40 C is only a test threshold, not an established wildfire criterion. `thermal_ok` reflects initialization, not ongoing I2C health; readings may become stale or invalid if a sensor disconnects. There is no LoRa framing, error correction, retransmission or radio timing in this package. Never treat the overlay as calibrated or the marker as the location of a fire.
