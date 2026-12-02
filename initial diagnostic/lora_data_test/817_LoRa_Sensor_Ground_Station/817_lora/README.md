# AER 817: LoRa sensor telemetry bench test

This package sends thermal and GPS readings from the ESP32 through the already-tested PJ26 radios to a browser ground station. It is an experimental sensor-only test: no camera image, SD logging, command, acknowledgement or retry is implemented. Your previous USB-camera test is separate and can be uploaded again. A short 'hello' succeeded, but the PJ26's maximum message length, framing, buffering, timing, UART connection and reliability have not been verified for these messages. A checksum detects many errors, not all. A displayed full thermal frame is not proof of a reliable system; the thermal library does not provide per-read failure status. The 40 °C alarm is only a placeholder, not a calibrated fire detection threshold. Do not use for flight or fire safety.

## Wiring for the test
Use the ESP32 -> airborne PJ26 connection and power arrangement that the user reports successfully tested. GPS TX to GPIO1, optional GPS RX to GPIO2. AMG SDA GPIO41, SCL GPIO42, 3V3 to VIN and common ground; check actual wiring matches. ESP32 GPIO47 TX to airborne PJ26 PA10 RX, ESP32 ground to PJ26 ground. ESP32 to computer via TTL USB; airborne PJ26 powered by bank; ground PJ26 to computer via USB. Attach both LoRa antennas before powering. Verify 3.3V logic; don't connect separate 5V sources together. PA9 and GPIO21 are not required. The possibility of contention between PJ26 USB-serial output and PA10 remains unresolved: the reported end-to-end test succeeded but it does not determine its electrical cause; verify the board schematic and isolate onboard USB UART if necessary.

## Upload
1. Close the ground station/serial monitor using the ESP32 port. Open `LoRa_Telemetry/LoRa_Telemetry.ino` in Arduino IDE. This is a standalone sketch; keep it in its own folder, never next to other .ino files.
2. Select ESP32S3 Dev Module and the ESP32 COM port. Install Adafruit AMG88xx and TinyGPSPlus libraries. Ensure pin constants reflect your wiring.
3. Upload. Local debug output appears at 115200 baud on the ESP32 COM port; lines start with TX. This only confirms the ESP32 wrote to its UART, not radio delivery.
4. Connect the ground PJ26 by USB and identify its different COM port. Close any application already using that COM port.

## Ground station
1. Open a command prompt in the extracted `ground_station` folder: click the Explorer address bar, type `cmd` and press Enter.
2. Run `python -m http.server 8000` or `py -m http.server 8000`. Leave the terminal open.
3. In desktop Chrome or Edge open http://localhost:8000. Click Connect and select the *ground PJ26* COM port. It opens at 9600 baud. Watch Received messages for successful checkmarked packets; question marks mean the line did not match or checksum failed.
4. Wait. A thermal scan has 8 row messages paced 4 seconds apart, then a GPS message; a 12 second pause follows. About 48 seconds per cycle. On connecting mid-cycle the first complete frame may take roughly 90 seconds. The wait is intentionally conservative and still must be tuned for your actual firmware and air settings.
5. Until an entire frame is received, the ground station retains a previous complete frame until it expires; progress shows the new one. A missing frame times out. Data expires after 90 seconds. GPS does not need a fix for thermal data. Take it outside with a clear sky to test fix.

## Protocol and troubleshooting
Messages are newline terminated ASCII. `@T,frame,row,<eight integers>*XX` contains temperatures in tenths °C. `@G,frame,valid,lat,lon,satellites*XX` contains GPS. `@E,frame,THERMAL*XX` indicates sensor init or plausibility failure. XX is an XOR checksum of all ASCII characters before `*`. Every message is shorter than 80 bytes for normal values. If messages are prefixed, split, buffered, or altered by PJ26 firmware, the parser may reject them; inspect the browser Received messages and local ESP TX logs. Increase PACKET_GAP_MS and FRAME_TIMEOUT/DATA_TIMEOUT proportionally if frames drop. The actual frame time depends on LoRa settings and packet behavior; this code does not know when a radio transmission finishes. Do not assume unlimited payload, guaranteed delivery, or specific range.

The thermal maximum is a test indicator; screen colors scale to each frame. The GPS marker locates the payload, not the hotspot. Thermal sensor reading can freeze after a fault; test for changes and wiring integrity. Map tiles use OpenStreetMap and require internet; the map service sees the requested area and IP address. The app is intended only for a trusted local setup.

This prototype has not been compiled or tested on the actual physical hardware. Please share the full compile error or screenshots of TX messages and Received messages if it doesn't work.
