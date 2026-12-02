AER 817 | Wi-Fi ground station

The USB-connected ground ESP32 creates a private 2.4 GHz Wi-Fi network.
The onboard ESP32 joins it automatically and exchanges telemetry, thumbnails
and camera/threshold commands over UDP. Your computer talks to the ground
ESP32 over USB serial and stays on its usual internet connection for the map.

1. In Arduino IDE, install Espressif's esp32 boards package (3.x).
   For the onboard sketch, also install TinyGPSPlus and Adafruit AMG88xx
   Library with its dependencies. Choose ESP32S3 Dev Module or your
   ESP32-S3 CAM board, and enable the PSRAM type your board uses.
   The sensor and camera pin assignments are carried over from your sketch.

2. Set the same WIFI_SSID and WIFI_PASSWORD in both sketches. The Wi-Fi
   password must have 8 to 63 ASCII characters. The included values work for a
   bench test. Use your own password if others are nearby.

3. Upload drone_onboard_works/drone_onboard_works.ino to the onboard board.
   Upload ground_esp_wifi/ground_esp_wifi.ino to the ground board using its
   own board setting. For a board's native USB port, enable USB CDC On Boot
   when that option is available. Keep the ground board connected to the
   computer using a USB data cable. Neither sketch needs the LoRa module.

4. Keep groundstation.html and parser.js together. In a terminal opened
   in the extracted folder, run this command with Python 3 installed:

       python -m http.server 8000 --bind 127.0.0.1

   Use python3 or py instead of python if that is how you launch Python 3.
   Then open http://localhost:8000/groundstation.html in desktop Chrome
   or Edge. Stay connected to your normal internet for the map.

5. Close Arduino Serial Monitor, then click Connect and choose the ground
   ESP32's USB port at 115200 baud. Power the onboard ESP32. Telemetry
   arrives about every five seconds once the Wi-Fi link is up. Take Photo
   becomes available after the first telemetry. The ground ESP32 reports
   its Wi-Fi link status in Received messages.

Bench check

Look for a telemetry sequence number and hardware status.
Change the threshold and confirm that Drone uses shows the new value.
Click Take Photo and check that the camera panel shows a complete thumbnail.
A first GPS fix may require a clear view of the sky.

The page retains the original MapTiler configuration. If map tiles fail to
load, check your internet connection and your MapTiler key configuration.
