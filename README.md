# ESP32 PDR + LoRa + mesh demo (ESP32-WROOM + laptop only)

What is real vs emulated
- REAL, on the ESP32: step detection, step length, heading fusion (PDR); LoRa time-on-air + duty cycle;
  mesh flooding (TTL, duplicate cache, neighbour table); Wi-Fi and Bluetooth switched off; no GPS.
- EMULATED on the laptop: IMU data (walker simulation), LoRa radio channel (path-loss model), mesh nodes 2-4.

Run on the ESP32
1. Arduino IDE: install "esp32" boards package, open esp32_node/esp32_node.ino (keep core.h beside it), board "ESP32 Dev Module", upload.
2. Close Serial Monitor, then:  pip install pyserial matplotlib
3. python host.py --port COM5          (Linux: /dev/ttyUSB0)   add --live for a live plot

Run without hardware (same firmware core compiled for PC)
  g++ -O2 -o fw_native native_main.cpp
  python host.py --native ./fw_native --no-show

Run with NO board and NO compiler (pure-Python port of the firmware logic)
  pip install matplotlib
  python host.py --python
(fw_python.py and host.py must be in the same folder.)
