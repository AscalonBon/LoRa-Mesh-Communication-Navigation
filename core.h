// core.h - the "brain" of the node. Plain C++ (no Arduino calls) so the exact
// same code runs on the ESP32 and, for testing, natively on a PC.
//
// Contains the three project pillars:
//   1. Pedestrian dead-reckoning (PDR): step detection, step length, heading
//   2. LoRa theory: time-on-air (Semtech formula) + duty-cycle bookkeeping
//   3. Mesh: managed flooding with TTL, duplicate suppression, neighbour table
//
// Serial protocol (CSV lines, laptop <-> ESP32):
//   laptop -> node : S,ms,ax,ay,az,gz,mag_hdg     sensor sample (m/s^2, deg/s, deg)
//                    R,prev,rssi,src,dst,seq,ttl,payload   a frame "heard on air"
//                    MSG,dst,text                  user wants to send a message
//                    CFG,sf                        set LoRa spreading factor
//                    N / Z                         dump neighbour table / counters
//   node -> laptop : P,ms,steps,x,y,heading,steplen   one line per detected step
//                    F,src,dst,seq,ttl,payload     frame the node wants to transmit
//                    T,toa_ms,total_airtime_ms,duty_pct   LoRa airtime of that frame
//                    D,src,seq,hops,payload        message delivered to this node
#pragma once
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>

void emit(const char* line);  // provided by the .ino (Serial) or native_main.cpp

#define MY_ID 1
#define BCAST 255
#define MAX_TTL 5
#define BEACON_EVERY_STEPS 20
#define DEG2RAD 0.017453292f

static float wrap360(float a) { while (a < 0) a += 360; while (a >= 360) a -= 360; return a; }
static float wrap180(float a) { while (a > 180) a -= 360; while (a <= -180) a += 360; return a; }

// ---------------------------------------------------------------- 1. PDR
struct PDR {
  float x, y, hdg, lp, wmax, wmin, lastLen, K;
  uint32_t lastMs, lastStepMs, steps;
  bool started, above;
};
static PDR pdr = {0, 0, 0, 9.81f, -1e9f, 1e9f, 0, 0.48f, 0, 0, 0, false, false};

// Returns true when a step was detected. x = east, y = north (metres from start).
static bool pdrUpdate(uint32_t ms, float ax, float ay, float az, float gz, float mag) {
  if (!pdr.started) { pdr.started = true; pdr.hdg = wrap360(mag); pdr.lastMs = ms; }
  float dt = (ms - pdr.lastMs) / 1000.0f;
  pdr.lastMs = ms;
  if (dt <= 0 || dt > 0.5f) dt = 0.02f;

  // Heading: integrate gyro, gently pulled toward magnetometer (complementary filter)
  pdr.hdg = wrap360(pdr.hdg + gz * dt);
  pdr.hdg = wrap360(pdr.hdg + 0.02f * wrap180(mag - pdr.hdg));

  // Step detection: low-pass the acceleration magnitude, count upward threshold crossings
  float a = sqrtf(ax * ax + ay * ay + az * az);
  pdr.lp += 0.3f * (a - pdr.lp);
  if (pdr.lp > pdr.wmax) pdr.wmax = pdr.lp;
  if (pdr.lp < pdr.wmin) pdr.wmin = pdr.lp;

  const float TH = 10.4f;
  bool step = false;
  if (!pdr.above && pdr.lp > TH) {
    pdr.above = true;
    if (ms - pdr.lastStepMs > 300) {            // debounce: max ~3.3 steps/s
      float range = pdr.wmax - pdr.wmin;
      if (range > 2.0f && range < 15.0f) {      // ignore tiny (standing) / huge (shake) motion
        pdr.lastLen = pdr.K * powf(range, 0.25f);  // Weinberg step-length model
        pdr.x += pdr.lastLen * sinf(pdr.hdg * DEG2RAD);
        pdr.y += pdr.lastLen * cosf(pdr.hdg * DEG2RAD);
        pdr.steps++;
        pdr.lastStepMs = ms;
        step = true;
      }
      pdr.wmax = pdr.wmin = pdr.lp;
    }
  } else if (pdr.above && pdr.lp < TH - 0.4f) {
    pdr.above = false;                          // hysteresis
  }
  return step;
}

// ---------------------------------------------------------------- 2. LoRa theory
static int SF = 7;
static double toaTotalMs = 0;

// Semtech SX127x time-on-air: BW 125 kHz, CR 4/5, 8-symbol preamble, explicit header, CRC on.
static double loraToaMs(int payloadBytes, int sf) {
  double tsym = pow(2.0, sf) / 125000.0 * 1000.0;
  int de = (sf >= 11) ? 1 : 0;
  double num = 8.0 * payloadBytes - 4.0 * sf + 28 + 16;
  double n = ceil(num / (4.0 * (sf - 2 * de))) * 5.0;
  if (n < 0) n = 0;
  return (12.25 + 8 + n) * tsym;
}

// ---------------------------------------------------------------- 3. Mesh
static uint32_t nowMs = 0;       // clock = timestamp of latest sensor sample
static uint16_t mySeq = 0;
static uint32_t cntTx = 0, cntRx = 0, cntDup = 0, cntDel = 0, cntRelay = 0;

struct Seen { uint8_t src; uint16_t seq; };
static Seen seen[32];
static int seenCount = 0, seenHead = 0;
static bool isSeen(uint8_t s, uint16_t q) {
  for (int i = 0; i < seenCount; i++) if (seen[i].src == s && seen[i].seq == q) return true;
  return false;
}
static void markSeen(uint8_t s, uint16_t q) {
  seen[seenHead].src = s; seen[seenHead].seq = q;
  seenHead = (seenHead + 1) % 32;
  if (seenCount < 32) seenCount++;
}

struct Nbr { uint8_t id; float rssi; uint32_t ms; };
static Nbr nbr[8];
static int nbrCount = 0;
static void updateNbr(uint8_t id, float rssi) {
  for (int i = 0; i < nbrCount; i++)
    if (nbr[i].id == id) { nbr[i].rssi = rssi; nbr[i].ms = nowMs; return; }
  if (nbrCount < 8) { nbr[nbrCount].id = id; nbr[nbrCount].rssi = rssi; nbr[nbrCount].ms = nowMs; nbrCount++; }
}

static void txFrame(uint8_t src, uint8_t dst, uint16_t seq, uint8_t ttl, const char* pay) {
  char b[200];
  snprintf(b, sizeof b, "F,%u,%u,%u,%u,%s", (unsigned)src, (unsigned)dst, (unsigned)seq, (unsigned)ttl, pay);
  emit(b);
  double toa = loraToaMs(5 + (int)strlen(pay), SF);   // 5-byte mesh header + payload
  toaTotalMs += toa;
  cntTx++;
  double duty = nowMs > 0 ? 100.0 * toaTotalMs / nowMs : 0.0;
  snprintf(b, sizeof b, "T,%.2f,%.1f,%.3f", toa, toaTotalMs, duty);
  emit(b);
}

static void originate(uint8_t dst, const char* pay) {
  uint16_t s = mySeq++;
  markSeen(MY_ID, s);                 // never re-process our own frame when it echoes back
  txFrame(MY_ID, dst, s, MAX_TTL, pay);
}

static void onReceive(uint8_t prev, float rssi, uint8_t src, uint8_t dst, uint16_t seq, uint8_t ttl, const char* pay) {
  cntRx++;
  updateNbr(prev, rssi);
  if (src == MY_ID) return;
  if (isSeen(src, seq)) { cntDup++; return; }
  markSeen(src, seq);
  if (dst == MY_ID || dst == BCAST) {
    cntDel++;
    char b[200];
    snprintf(b, sizeof b, "D,%u,%u,%d,%s", (unsigned)src, (unsigned)seq, MAX_TTL - (int)ttl + 1, pay);
    emit(b);
  }
  if (dst != MY_ID && ttl > 1) {      // flood onward
    cntRelay++;
    txFrame(src, dst, seq, ttl - 1, pay);
  }
}

// ---------------------------------------------------------------- serial glue
static int splitCsv(char* s, char** f, int maxf) {
  int n = 0;
  f[n++] = s;
  for (char* p = s; *p && n < maxf; ++p)
    if (*p == ',') { *p = 0; f[n++] = p + 1; }
  return n;
}

static void handleLine(char* line) {
  char* f[9];
  char b[200];
  if (line[0] == 'S' && line[1] == ',') {
    if (splitCsv(line, f, 7) < 7) return;
    nowMs = strtoul(f[1], 0, 10);
    if (pdrUpdate(nowMs, atof(f[2]), atof(f[3]), atof(f[4]), atof(f[5]), atof(f[6]))) {
      snprintf(b, sizeof b, "P,%lu,%lu,%.2f,%.2f,%.1f,%.2f", (unsigned long)nowMs, (unsigned long)pdr.steps,
               pdr.x, pdr.y, pdr.hdg, pdr.lastLen);
      emit(b);
      if (pdr.steps % BEACON_EVERY_STEPS == 0) {      // share our PDR position over the mesh
        snprintf(b, sizeof b, "POS %.1f %.1f", pdr.x, pdr.y);
        originate(BCAST, b);
      }
    }
  } else if (line[0] == 'R' && line[1] == ',') {
    if (splitCsv(line, f, 8) < 8) return;
    onReceive(atoi(f[1]), atof(f[2]), atoi(f[3]), atoi(f[4]), atoi(f[5]), atoi(f[6]), f[7]);
  } else if (strncmp(line, "MSG,", 4) == 0) {
    if (splitCsv(line, f, 3) < 3) return;
    originate(atoi(f[1]), f[2]);
  } else if (strncmp(line, "CFG,", 4) == 0) {
    if (splitCsv(line, f, 2) < 2) return;
    SF = atoi(f[1]);
  } else if (line[0] == 'N') {
    for (int i = 0; i < nbrCount; i++) {
      snprintf(b, sizeof b, "N,%u,%.0f,%lu", (unsigned)nbr[i].id, nbr[i].rssi, (unsigned long)(nowMs - nbr[i].ms));
      emit(b);
    }
  } else if (line[0] == 'Z') {
    snprintf(b, sizeof b, "Z,%lu,%lu,%lu,%lu,%lu", (unsigned long)cntTx, (unsigned long)cntRx,
             (unsigned long)cntDup, (unsigned long)cntDel, (unsigned long)cntRelay);
    emit(b);
  }
}
