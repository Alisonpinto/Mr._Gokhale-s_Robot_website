# OmArm Zero — Wi-Fi and Bluetooth controller

This is the corrected version of the supplied HTML/CSS/JavaScript project, with
matching firmware for the original ESP32-D0WD-V3 and PCA9685. No npm install or
build step is needed.

## Wiring and bench-mode behavior

| J | Servo | PCA9685 channel |
|---|---|---|
| 1 | MG996R | 0 |
| 2 | MG995 | 1 |
| 3 | MG996R | 3 |
| 4 | SG90 | 7 |
| 5 | SG90 | 8 |
| 6 | SG90 | 15 |

ESP32 GPIO21 -> SDA, GPIO22 -> SCL, 3V3 -> VCC and GND -> GND.
Use a verified separate 5V servo supply on V+ and GND. Use a common logic
and servo ground. Do not feed servo positive power into the ESP32 3V3 or USB.
Disconnect power before rewiring; test one unloaded servo and support the arm.

All PWM outputs are OFF on boot. Type ARM in the USB Serial Monitor to permit
short tests for 5 minutes. Each slider release sends a nominal 0–180 value
mapped to a narrow 1400–1600 microsecond pulse at 50 Hz, applied for 600 ms,
then disabled. Only one channel is enabled at a time. The values are NOT
measured angles. A continuous-rotation servo will respond differently and
may creep near its neutral pulse. Identify and calibrate it before position
control. This software does not resolve missing servo power or faulty wiring.

The original saved-position and sequence UI is retained for local preview.
Physical Home, setAll, and automation are disabled until per-joint calibration
and continuous-servo identification. Local preview does not send motion commands.
The software stop disarms and turns off PWM, not the servo power supply. Use a
physical power cutoff for emergencies and do not use this bench firmware with
a load that could fall. WebSocket and Bluetooth receive commands on a trusted
local network/paired device only; no Internet access or authentication token.

## Arduino IDE

Open firmware/robot_arm_esp32/robot_arm_esp32.ino.
Install ESP32 by Espressif Systems, and these libraries:
- Adafruit PWM Servo Driver Library + Adafruit BusIO dependency
- WebSockets by Markus Sattler (arduinoWebSockets)
- ArduinoJson by Benoit Blanchon, version 7.x

Wire, WiFi and BluetoothSerial come with the ESP32 board package.
Board: ESP32 Dev Module; COM16 (or detected USB port); 115200 upload speed;
240 MHz CPU; DIO flash mode; 40 MHz flash frequency; 4 MB flash if fitted;
PSRAM disabled; Huge APP (3 MB No OTA/1 MB SPIFFS) partition if available.
The larger partition helps fit Wi-Fi and Classic Bluetooth together.
Serial Monitor: 115200 baud, Newline. Disconnect servo power while uploading.

## Run website

Windows: in the project root, run `py -m http.server 5500` and open
http://localhost:5500 on desktop Chrome or Edge. On Linux/macOS use
`python3 -m http.server 5500`.

## Wi-Fi

Default: firmware creates the protected hotspot OmArmZero (password
OmArmBench26; change AP_PASSWORD in code before actual use). Join this hotspot
from your laptop, even if it reports no Internet. Use Wi-Fi, Settings IP
192.168.4.1, port 81, Save, Connect. If you prefer an existing 2.4GHz router
or hotspot, fill WIFI_SSID and WIFI_PASSWORD before uploading, and use the
LAN IP printed in the serial monitor; the ESP32 falls back to its private
hotspot if it cannot join the router. Both devices must be on the same network.
For phone access, host this site on a reachable local computer and open its
LAN IP and port 5500 from the phone. The page must not be an HTTPS hosted site
attempting an insecure ws:// connection.

## Bluetooth Classic (Windows desktop Chrome/Edge, not Web Bluetooth BLE)

1. Pair OmArmZero in Windows Settings > Bluetooth & devices.
2. Open the site at http://localhost:5500 in desktop Chrome or compatible Edge.
3. Select Bluetooth (SPP), click Connect, and choose the OmArmZero Bluetooth
   serial/RFCOMM port from the browser chooser. Do NOT choose the USB COM16
   port being used by Arduino Serial Monitor. If Windows lists numbered
   Bluetooth COM ports, choose the outgoing SPP port for OmArmZero.
4. Wait for the firmware status to arrive. Type ARM in the USB Serial Monitor
   only after verifying stable servo power and unloading the arm.
5. Move one slider and release; it sends one brief test pulse. Disconnect
   releases the link and the firmware disarms when disconnect is detected.
   Use Wi-Fi on phone browsers; this implementation uses Web Serial and is
   not a direct phone-browser Bluetooth BLE interface.

## USB commands
HELP | STATUS | ARM | OFF | TEST 0 | TEST 1 | TEST 3 | TEST 7 | TEST 8 |
TEST 15 | TEST ALL | PULSE 7 1500
TEST ALL runs one channel at a time. Do not run it until each motor is safe.
OFF disables PWM and disarms. ARM clears the software stop latch locally.
Do not use software commands as a substitute for a hardware power switch.

## Wire protocol
Wi-Fi: JSON messages over WebSocket ws://ESP32_IP:81/.
Bluetooth SPP: exactly the same JSON objects, newline-delimited UTF-8.
- {"type":"getState"}
- {"type":"setJoint","joint":4,"channel":7,"angle":120}
- {"type":"estop"}
- {"type":"stopSequence"}
- setAll is rejected in bench mode.
State replies include angles (nominal), mode, ready, armed and stopped.
A joint reply reports joint, nominal angle and requested pulseUs.

This project was statically checked; actual Arduino compilation and physical
wireless/servo behavior still need to be verified on your board.
