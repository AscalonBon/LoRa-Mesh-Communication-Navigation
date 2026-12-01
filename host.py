#!/usr/bin/env python3
"""
The ESP32 does the real computing (step detection, heading, step length, LoRa
time-on-air, mesh flooding/relay logic). This program only plays "the world":
  * a simulated walker produces IMU samples (the WROOM has no IMU)
  * a LoRa channel model decides who can hear whom (the WROOM has no LoRa radio)
  * virtual mesh nodes 2,3,4 relay and answer messages
Everything the ESP32 reports is read back over USB serial and judged against truth.

Usage:
  python host.py --port COM5            # real ESP32 (Linux: /dev/ttyUSB0)
  python host.py --native ./fw_native   # same firmware core compiled on the PC
  python host.py --python               # pure-Python port, no board and no compiler
"""
import argparse, heapq, math, queue, random, subprocess, sys, threading, time

# ------------------------------------------------------------ LoRa channel model
PTX = 14.0           # dBm transmit power
PL0 = 31.2           # dB free-space loss at 1 m, 868 MHz
N_EXP = 3.0          # path-loss exponent (built-up area)
EXTRA = 45.0         # dB extra obstruction loss (walls/foliage) -> keeps ranges "walkable"
SIGMA = 2.0          # dB shadowing per packet
SENS = {7: -123.0, 8: -126.0, 9: -129.0, 10: -132.0, 11: -134.5, 12: -137.0}  # BW125 sensitivity
MAX_TTL = 5


def path_loss(d):
    return PL0 + EXTRA + 10 * N_EXP * math.log10(max(d, 1.0))


def max_range(sf):
    return 10 ** ((PTX - SENS[sf] - PL0 - EXTRA) / (10 * N_EXP))


def toa_ms(payload_bytes, sf):
    """Semtech time-on-air, BW125, CR4/5, 8-symbol preamble, explicit header, CRC."""
    tsym = 2 ** sf / 125000.0 * 1000
    de = 1 if sf >= 11 else 0
    n = max(math.ceil((8 * payload_bytes - 4 * sf + 28 + 16) / (4 * (sf - 2 * de))) * 5, 0)
    return (12.25 + 8 + n) * tsym


# ------------------------------------------------------------ transport to the ESP32
class Link:
    def __init__(self, port=None, native=None, baud=115200):
        self.q = queue.Queue()
        self.p = None
        if native:
            self.p = subprocess.Popen([native], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                      text=True, bufsize=1)
            self._read = lambda: self.p.stdout.readline()
            self._write = lambda s: (self.p.stdin.write(s), self.p.stdin.flush())
        else:
            import serial  # pip install pyserial
            self.s = serial.Serial(port, baud, timeout=0.2)
            time.sleep(2.0)  # ESP32 resets when the port opens
            self.s.reset_input_buffer()
            self._read = lambda: self.s.readline().decode(errors="ignore")
            self._write = lambda s: self.s.write(s.encode())
        self.alive = True
        threading.Thread(target=self._reader, daemon=True).start()

    def _reader(self):
        while self.alive:
            try:
                line = self._read()
            except Exception:
                break
            if line == "" and self.p is not None:
                break
            if line.strip():
                self.q.put(line.strip())

    def send(self, line):
        self._write(line + "\n")

    def drain(self):
        out = []
        while True:
            try:
                out.append(self.q.get_nowait())
            except queue.Empty:
                return out

    def close(self):
        self.alive = False
        if self.p:
            self.p.terminate()


class PyLink:
    """Drop-in replacement for Link that runs the Python firmware port in-process."""
    def __init__(self):
        from fw_python import PyNode
        self.node = PyNode()
        self.node.emit("# Python port of the ESP32 firmware logic (no board attached)")

    def send(self, line):
        self.node.handle_line(line)

    def drain(self):
        out, self.node.out = self.node.out, []
        return out

    def close(self):
        pass


# ------------------------------------------------------------ simulated walker (truth + fake IMU)
class Walker:
    CAD, STEP, AMP = 1.8, 0.70, 2.5     # steps/s, true step length (m), accel swing (m/s^2)

    def __init__(self):
        self.segs = []
        for i, h in enumerate([0, 90, 180, 270]):   # 20 m square: N, E, S, W
            self.segs.append(("walk", h, 28))
            self.segs.append(("turn", h + 90))
        self.segs.append(("stand", 2.0))
        self.i, self.h, self.x, self.y, self.dist = 0, 0.0, 0.0, 0.0, 0.0
        self.phase, self.steps_f, self.stand_t, self.done = 0.0, 0.0, 0.0, False

    def update(self, dt):
        walking, gz = False, 0.0
        seg = self.segs[self.i] if self.i < len(self.segs) else ("end",)
        if seg[0] == "walk":
            walking = True
            self.phase += 2 * math.pi * self.CAD * dt
            v = self.STEP * self.CAD
            self.x += v * math.sin(math.radians(self.h)) * dt
            self.y += v * math.cos(math.radians(self.h)) * dt
            self.dist += v * dt
            self.steps_f += self.CAD * dt
            if self.steps_f >= seg[2]:
                self.i, self.steps_f = self.i + 1, 0.0
        elif seg[0] == "turn":
            gz = 60.0
            self.h += gz * dt
            if self.h >= seg[1]:
                self.h, self.i = float(seg[1]), self.i + 1
        elif seg[0] == "stand":
            self.stand_t += dt
            if self.stand_t >= seg[1]:
                self.i += 1
        else:
            self.done = True
        # sensor model: noise, gyro bias, magnetometer bias (what makes dead-reckoning drift)
        g = random.gauss
        az = 9.81 + (self.AMP * math.sin(self.phase) if walking else 0.0) + g(0, 0.3)
        ax, ay = g(0, 0.3), g(0, 0.3)
        gyro = gz + 0.4 + g(0, 0.5)
        mag = (self.h + 3.0 + g(0, 5.0)) % 360
        return ax, ay, az, gyro, mag


# ------------------------------------------------------------ virtual mesh nodes
class VNode:
    def __init__(self, nid, pos):
        self.id, self.pos, self.seen, self.seq = nid, pos, set(), 0

    def next_seq(self):
        self.seq += 1
        return self.seq

    def rx(self, w, prev, src, dst, seq, ttl, pay):
        if src == self.id or (src, seq) in self.seen:
            return
        self.seen.add((src, seq))
        hops = MAX_TTL - ttl + 1
        if dst in (self.id, 255):
            w.rx_log.append((w.now, self.id, src, hops, pay))
            if pay.startswith("POS") and src == 1:
                w.esp_seen[self.id] = tuple(float(v) for v in pay.split()[1:3])
            else:
                w.log(f"node {self.id} received from node {src} after {hops} hop(s): '{pay}'")
            if dst == self.id and not pay.startswith("ACK"):
                w.schedule(w.now + 0.3, self.send, src, f"ACK {seq}")
        if dst != self.id and ttl > 1:
            w.schedule(w.now + random.uniform(0.05, 0.3), w.transmit, self.id, self.pos, src, dst, seq, ttl - 1, pay)

    def send(self, dst, pay):
        w = self.w
        w.transmit(self.id, self.pos, self.id, dst, self.next_seq(), MAX_TTL, pay)

    def beacon(self):
        self.send(255, f"POS {self.pos[0]:.0f} {self.pos[1]:.0f}")
        self.w.schedule(self.w.now + 30.0, self.beacon)


class World:
    def __init__(self, link, sf, quiet=False):
        self.link, self.sf, self.now, self.cnt, self.ev = link, sf, 0.0, 0, []
        self.quiet = quiet
        self.nodes = {2: VNode(2, (70, 10)), 3: VNode(3, (140, 10)), 4: VNode(4, (210, 10))}
        for n in self.nodes.values():
            n.w = self
        self.esp_true = (0.0, 0.0)
        self.walker = None
        self.path, self.truth_path, self.pos_err, self.step_len = [], [], [], []
        self.rx_log, self.esp_rx, self.esp_seen, self.tx_log = [], [], {}, []
        self.cpu, self.heap, self.nbrs, self.counters = [], None, [], None
        self.toa_diff, self.last_len, self.duty = 0.0, 0, 0.0
        for i, n in enumerate(self.nodes.values()):
            self.schedule(2.0 + 3.0 * i, n.beacon)

    def log(self, s):
        if not self.quiet:
            print(f"[t={self.now:6.2f}s] {s}")

    def schedule(self, t, fn, *args):
        heapq.heappush(self.ev, (t, self.cnt, fn, args))
        self.cnt += 1

    def run_until(self, t):
        while self.ev and self.ev[0][0] <= t:
            tt, _, fn, args = heapq.heappop(self.ev)
            self.now = tt
            fn(*args)
        self.now = t

    def transmit(self, tx_id, tx_pos, src, dst, seq, ttl, pay):
        toa = toa_ms(5 + len(pay), self.sf) / 1000.0
        self.tx_log.append((self.now, tx_id))
        ids = [1] + list(self.nodes)
        for rid in ids:
            if rid == tx_id:
                continue
            rpos = self.esp_true if rid == 1 else self.nodes[rid].pos
            d = math.dist(tx_pos, rpos)
            rssi = PTX - path_loss(d) + random.gauss(0, SIGMA)
            if rssi >= SENS[self.sf]:
                self.schedule(self.now + toa, self.deliver, rid, tx_id, rssi, src, dst, seq, ttl, pay)

    def deliver(self, rid, prev, rssi, src, dst, seq, ttl, pay):
        if rid == 1:
            self.link.send(f"R,{prev},{rssi:.0f},{src},{dst},{seq},{ttl},{pay}")
        else:
            self.nodes[rid].rx(self, prev, src, dst, seq, ttl, pay)

    # ---- lines coming back from the ESP32
    def on_esp(self, line):
        k = line[0]
        try:
            if line.startswith("#"):
                print(line)
            elif k == "P":
                f = line.split(",")
                x, y = float(f[3]), float(f[4])
                self.path.append((x, y))
                self.truth_path.append(self.esp_true)
                self.pos_err.append(math.dist((x, y), self.esp_true))
                self.step_len.append(float(f[6]))
                if int(f[2]) % 20 == 0:
                    self.log(f"ESP32 PDR: step {f[2]:>3}  pos=({x:6.1f},{y:6.1f}) m  heading={f[5]} deg")
            elif k == "F":
                f = line.split(",", 5)
                src, dst, seq, ttl, pay = int(f[1]), int(f[2]), int(f[3]), int(f[4]), f[5]
                self.last_len = 5 + len(pay)
                if not pay.startswith("POS"):
                    what = "originates" if src == 1 else f"relays node {src}'s frame"
                    self.log(f"ESP32 {what} -> dst {dst}, ttl {ttl}: '{pay}'")
                self.transmit(1, self.esp_true, src, dst, seq, ttl, pay)
            elif k == "T":
                f = line.split(",")
                self.toa_diff = max(self.toa_diff, abs(float(f[1]) - toa_ms(self.last_len, self.sf)))
                self.duty = float(f[3])
            elif k == "D":
                f = line.split(",", 4)
                self.esp_rx.append((self.now, int(f[1]), int(f[3]), f[4]))
                if not f[4].startswith("POS"):
                    self.log(f"ESP32 received from node {f[1]} after {f[3]} hop(s): '{f[4]}'")
            elif k == "I":
                f = line.split(",")
                self.cpu.append(int(f[1]))
                self.heap = int(f[2])
            elif line.startswith("N,"):
                self.nbrs.append(line.split(",")[1:])
            elif k == "Z":
                self.counters = [int(v) for v in line.split(",")[1:]]
        except (ValueError, IndexError):
            print("(ignored malformed line)", line)


# ------------------------------------------------------------ report
def report(w, walker, out, show):
    est_dist = sum(w.step_len)
    end = w.path[-1] if w.path else (0, 0)
    closure = math.hypot(*end)
    rms = math.sqrt(sum(e * e for e in w.pos_err) / max(len(w.pos_err), 1))
    sent = [m for m in MESSAGES if m[1] != 255]
    print("\n================ RESULTS ================")
    print(f"PEDESTRIAN DEAD-RECKONING (computed by {w.who})")
    print(f"  steps detected      : {len(w.path)}  (true: 112)")
    print(f"  distance walked     : est {est_dist:.1f} m  vs true {walker.dist:.1f} m")
    print(f"  loop-closure error  : {closure:.2f} m  ({100 * closure / max(est_dist, 1e-9):.1f}% of distance)")
    print(f"  position error RMS  : {rms:.2f} m   max {max(w.pos_err, default=0):.2f} m")
    print(f"LORA (airtime computed by {w.who})")
    print(f"  SF{w.sf}: range ~{max_range(w.sf):.0f} m in this channel model, "
          f"airtime of a 20-byte frame {toa_ms(20, w.sf):.1f} ms")
    print(f"  ESP32 airtime vs reference formula: max diff {w.toa_diff:.3f} ms; duty cycle {w.duty:.2f}% (EU limit 1%)")
    print(f"MESH (routing logic runs on {w.who}, other nodes emulated)")
    if w.counters:
        tx, rx, dup, dl, rl = w.counters
        print(f"  ESP32 counters      : tx {tx}, rx {rx}, duplicates dropped {dup}, delivered {dl}, relayed {rl}")
    for t, dst, text in sent:
        got = [m for m in w.rx_log if m[1] == dst and m[2] == 1 and m[4] == text]
        ack = [m for m in w.esp_rx if m[1] == dst and m[3].startswith("ACK")]
        hop = f"{got[0][3]} hop(s)" if got else "not delivered"
        print(f"  msg to node {dst} ('{text}'): {hop}; ACK back at ESP32: {'yes' if ack else 'no'}")
    for nid, p in sorted(w.esp_seen.items()):
        print(f"  node {nid} last saw ESP32 position beacon: ({p[0]:.1f}, {p[1]:.1f}) m")
    if w.cpu:
        print("ESP32 RESOURCES")
        print(f"  avg processing per sensor sample: {sum(w.cpu) / len(w.cpu):.0f} us "
              f"(budget at 50 Hz: 20000 us), free heap {w.heap} bytes")

    import matplotlib
    if not show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, (a1, a2, a3) = plt.subplots(1, 3, figsize=(17, 5.2))
    tx = [p[0] for p in w.truth_path]; ty = [p[1] for p in w.truth_path]
    ex = [p[0] for p in w.path]; ey = [p[1] for p in w.path]
    a1.plot(tx, ty, "--", color="gray", label="true path")
    a1.plot(ex, ey, "-o", ms=2, color="tab:blue", label="ESP32 PDR estimate")
    a1.plot(0, 0, "g^", ms=10, label="start")
    a1.set_aspect("equal"); a1.grid(alpha=.3); a1.legend(loc="center")
    a1.set_title(f"PDR ({w.who}): closure error {closure:.2f} m ({100 * closure / max(est_dist, 1e-9):.1f}%)")
    a1.set_xlabel("east (m)"); a1.set_ylabel("north (m)")

    r = max_range(w.sf)
    pts = {1: (0, 0), **{i: n.pos for i, n in w.nodes.items()}}
    ids = list(pts)
    for i in ids:
        for j in ids:
            if i < j and math.dist(pts[i], pts[j]) <= r * 0.98:
                a2.plot(*zip(pts[i], pts[j]), "-", color="tab:green", alpha=.6)
    for i, p in pts.items():
        a2.plot(*p, "s" if i == 1 else "^", ms=11, color="tab:red" if i == 1 else "tab:orange")
        a2.annotate("ESP32" if i == 1 else f"node {i}", p, textcoords="offset points", xytext=(0, 12), ha="center")
    a2.plot(ex, ey, color="tab:blue")
    a2.set_title(f"Mesh topology (green = in range, SF{w.sf} ~{r:.0f} m)")
    a2.set_xlabel("east (m)"); a2.set_ylabel("north (m)"); a2.grid(alpha=.3); a2.set_ylim(-40, 60)

    if w.cpu:
        a3.bar(range(len(w.cpu)), w.cpu, color="tab:purple")
        a3.axhline(20000, color="red", ls="--", label="50 Hz budget (20 ms)")
        a3.set_yscale("log"); a3.legend()
        a3.set_xlabel("batch of 100 samples")
    else:
        a3.text(0.5, 0.5, "CPU timing is only measured\non the real ESP32 (--port)", ha="center", va="center")
        a3.set_xticks([]); a3.set_yticks([])
    a3.set_title("ESP32 time per sensor sample (us)")
    fig.tight_layout(); fig.savefig(out, dpi=130)
    print(f"\nFigure saved to {out}")
    if show:
        plt.show()


MESSAGES = [(6, 4, "hello node 4"), (20, 255, "check-in all stations"),
            (40, 3, "status?"), (55, 4, "final report")]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port"); ap.add_argument("--native")
    ap.add_argument("--python", action="store_true", help="run the pure-Python firmware port (no board)")
    ap.add_argument("--speed", type=float, default=None, help="sim speed vs real time")
    ap.add_argument("--sf", type=int, default=7, choices=sorted(SENS))
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--out", default="report.png"); ap.add_argument("--no-show", action="store_true")
    ap.add_argument("--live", action="store_true", help="live path plot while running")
    a = ap.parse_args()
    if not (a.port or a.native or a.python):
        sys.exit("give --python (no board), --port COMx (real ESP32) or --native ./fw_native")
    random.seed(a.seed)
    speed = a.speed or (25.0 if (a.native or a.python) else 1.0)

    link = PyLink() if a.python else Link(a.port, a.native)
    w = World(link, a.sf)
    w.native = bool(a.native)
    w.who = "the ESP32" if a.port else ("the firmware core (PC build)" if a.native else "the Python firmware port")
    walker = Walker(); w.walker = walker
    link.send(f"CFG,{a.sf}")

    live = None
    if a.live:
        import matplotlib.pyplot as plt
        plt.ion(); fig, ax = plt.subplots(figsize=(5, 5))
        ln_t, = ax.plot([], [], "--", color="gray"); ln_e, = ax.plot([], [], "-o", ms=2)
        ax.set_xlim(-15, 35); ax.set_ylim(-15, 35); ax.set_aspect("equal"); ax.grid(alpha=.3)
        ax.set_title("live: true (gray) vs ESP32 PDR (blue)")
        live = (plt, ln_t, ln_e)

    dt, t, wall0, tick = 0.02, 0.0, time.time(), 0
    msgs = list(MESSAGES)
    t_end = None
    while True:
        t += dt; tick += 1
        w.run_until(t)
        ax_, ay_, az_, gz_, mag_ = walker.update(dt)
        w.esp_true = (walker.x, walker.y)
        link.send(f"S,{int(round(t * 1000))},{ax_:.3f},{ay_:.3f},{az_:.3f},{gz_:.3f},{mag_:.2f}")
        while msgs and msgs[0][0] <= t:
            _, dst, text = msgs.pop(0)
            link.send(f"MSG,{dst},{text}")
        delay = wall0 + t / speed - time.time()
        if delay > 0:
            time.sleep(delay)
        elif a.native:
            time.sleep(0.0005)   # let the native process keep up
        for line in link.drain():
            w.on_esp(line)
        if live and tick % 25 == 0:
            live[1].set_data([p[0] for p in w.truth_path], [p[1] for p in w.truth_path])
            live[2].set_data([p[0] for p in w.path], [p[1] for p in w.path])
            live[0].pause(0.001)
        if walker.done and t_end is None:
            t_end = t + 4.0           # let in-flight mesh traffic finish
        if t_end and t >= t_end:
            break

    link.send("Z"); link.send("N")
    time.sleep(0.5)
    for line in link.drain():
        w.on_esp(line)
    link.close()
    report(w, walker, a.out, not a.no_show)


if __name__ == "__main__":
    main()
