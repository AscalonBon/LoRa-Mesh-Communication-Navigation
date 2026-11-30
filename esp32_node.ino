// ESP32-WROOM node: PDR + LoRa airtime + mesh logic, driven over USB serial by host.py.
// Wi-Fi and Bluetooth are switched off on purpose. No GPS is used anywhere.
#include <WiFi.h>
#include "core.h"

void emit(const char* line) { Serial.println(line); }

static char buf[256];
static size_t blen = 0;
static uint32_t cpuAcc = 0, cpuN = 0;

void setup() {
  WiFi.mode(WIFI_OFF);
  btStop();
  Serial.begin(115200);
  delay(500);
  emit("# ESP32 PDR + LoRa + mesh node ready (WiFi off, BT off, no GPS)");
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      buf[blen] = 0;
      if (blen) {
        bool isSample = (buf[0] == 'S');
        uint32_t t0 = micros();
        handleLine(buf);
        if (isSample) {
          cpuAcc += micros() - t0;
          if (++cpuN >= 100) {          // report average processing time per sensor sample
            char b[64];
            snprintf(b, sizeof b, "I,%lu,%lu", (unsigned long)(cpuAcc / cpuN), (unsigned long)ESP.getFreeHeap());
            emit(b);
            cpuAcc = 0; cpuN = 0;
          }
        }
      }
      blen = 0;
    } else if (blen < sizeof(buf) - 1) {
      buf[blen++] = c;
    }
  }
}
