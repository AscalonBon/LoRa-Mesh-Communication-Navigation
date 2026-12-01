"""
firmware simulation for prototyping and testing in Python.

Same algorithms and the same serial protocol, so host.py can drive it exactly as it
drives the real ESP32. Use it to run the demo with no board attached.
"""
import math

MY_ID, BCAST, MAX_TTL, BEACON_EVERY_STEPS = 1, 255, 5, 20


def wrap360(a):
    return a % 360.0


def wrap180(a):
    a = a % 360.0
    return a - 360.0 if a > 180 else a


def lora_toa_ms(payload_bytes, sf):
    tsym = 2 ** sf / 125000.0 * 1000.0
    de = 1 if sf >= 11 else 0
    n = max(math.ceil((8 * payload_bytes - 4 * sf + 28 + 16) / (4.0 * (sf - 2 * de))) * 5.0, 0)
    return (12.25 + 8 + n) * tsym


class PyNode:
    def __init__(self):
        self.out = []
        # PDR state
        self.x = self.y = self.hdg = self.last_len = 0.0
        self.lp, self.wmax, self.wmin, self.K = 9.81, -1e9, 1e9, 0.48
        self.last_ms = self.last_step_ms = self.steps = 0
        self.started = self.above = False
        # LoRa / mesh state
        self.sf, self.toa_total, self.now_ms, self.seq = 7, 0.0, 0, 0
        self.tx = self.rx = self.dup = self.deliv = self.relay = 0
        self.seen = []                 # ring buffer of (src, seq), size 32
        self.nbr = {}                  # id -> (rssi, last_ms)

    def emit(self, s):
        self.out.append(s)

    # ---------------- PDR
    def pdr_update(self, ms, ax, ay, az, gz, mag):
        if not self.started:
            self.started, self.hdg, self.last_ms = True, wrap360(mag), ms
        dt = (ms - self.last_ms) / 1000.0
        self.last_ms = ms
        if dt <= 0 or dt > 0.5:
            dt = 0.02
        self.hdg = wrap360(self.hdg + gz * dt)                       # gyro integration
        self.hdg = wrap360(self.hdg + 0.02 * wrap180(mag - self.hdg))  # pull toward magnetometer
        a = math.sqrt(ax * ax + ay * ay + az * az)
        self.lp += 0.3 * (a - self.lp)                               # low-pass
        self.wmax, self.wmin = max(self.wmax, self.lp), min(self.wmin, self.lp)
        TH, step = 10.4, False
        if not self.above and self.lp > TH:
            self.above = True
            if ms - self.last_step_ms > 300:
                rng = self.wmax - self.wmin
                if 2.0 < rng < 15.0:
                    self.last_len = self.K * rng ** 0.25             # Weinberg step length
                    self.x += self.last_len * math.sin(math.radians(self.hdg))
                    self.y += self.last_len * math.cos(math.radians(self.hdg))
                    self.steps += 1
                    self.last_step_ms = ms
                    step = True
                self.wmax = self.wmin = self.lp
        elif self.above and self.lp < TH - 0.4:
            self.above = False
        return step

    # ---------------- mesh
    def is_seen(self, s, q):
        return (s, q) in self.seen

    def mark_seen(self, s, q):
        self.seen.append((s, q))
        if len(self.seen) > 32:
            self.seen.pop(0)

    def tx_frame(self, src, dst, seq, ttl, pay):
        self.emit(f"F,{src},{dst},{seq},{ttl},{pay}")
        toa = lora_toa_ms(5 + len(pay), self.sf)
        self.toa_total += toa
        self.tx += 1
        duty = 100.0 * self.toa_total / self.now_ms if self.now_ms > 0 else 0.0
        self.emit(f"T,{toa:.2f},{self.toa_total:.1f},{duty:.3f}")

    def originate(self, dst, pay):
        s, self.seq = self.seq, self.seq + 1
        self.mark_seen(MY_ID, s)
        self.tx_frame(MY_ID, dst, s, MAX_TTL, pay)

    def on_receive(self, prev, rssi, src, dst, seq, ttl, pay):
        self.rx += 1
        self.nbr[prev] = (rssi, self.now_ms)
        if src == MY_ID:
            return
        if self.is_seen(src, seq):
            self.dup += 1
            return
        self.mark_seen(src, seq)
        if dst in (MY_ID, BCAST):
            self.deliv += 1
            self.emit(f"D,{src},{seq},{MAX_TTL - ttl + 1},{pay}")
        if dst != MY_ID and ttl > 1:
            self.relay += 1
            self.tx_frame(src, dst, seq, ttl - 1, pay)

    # ---------------- serial glue (same protocol as the ESP32)
    def handle_line(self, line):
        try:
            if line.startswith("S,"):
                f = line.split(",", 6)
                if len(f) < 7:
                    return
                self.now_ms = int(f[1])
                if self.pdr_update(self.now_ms, *[float(v) for v in f[2:7]]):
                    self.emit(f"P,{self.now_ms},{self.steps},{self.x:.2f},{self.y:.2f},{self.hdg:.1f},{self.last_len:.2f}")
                    if self.steps % BEACON_EVERY_STEPS == 0:
                        self.originate(BCAST, f"POS {self.x:.1f} {self.y:.1f}")
            elif line.startswith("R,"):
                f = line.split(",", 7)
                if len(f) < 8:
                    return
                self.on_receive(int(f[1]), float(f[2]), int(f[3]), int(f[4]), int(f[5]), int(f[6]), f[7])
            elif line.startswith("MSG,"):
                f = line.split(",", 2)
                if len(f) == 3:
                    self.originate(int(f[1]), f[2])
            elif line.startswith("CFG,"):
                self.sf = int(line.split(",")[1])
            elif line.startswith("N"):
                for i, (rssi, ms) in self.nbr.items():
                    self.emit(f"N,{i},{rssi:.0f},{self.now_ms - ms}")
            elif line.startswith("Z"):
                self.emit(f"Z,{self.tx},{self.rx},{self.dup},{self.deliv},{self.relay}")
        except ValueError:
            pass
