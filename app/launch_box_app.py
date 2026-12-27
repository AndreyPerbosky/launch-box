#!/usr/bin/env python3
"""LAUNCH BOX, PC app: Arduino Nano (USB serial) -> vJoy joystick for Condor. Condor telemetry (UDP) -> LCD, level look, auto rudder.

  python launch_box_app.py                   fly
  python launch_box_app.py --calibrate       move everything to its limits, saves stick_config.json
  python launch_box_app.py --udp-port 55279  if another program already listens to Condor on 55278
  python launch_box_app.py --sim 10          test without the Nano: moves the controls by itself for 10 s

vJoy device 1: X roll, Y pitch, Z airbrake, Rz rudder, slider trim, buttons 1-5 = PTT, VIEW, GEAR, REL, stick click."""
import argparse, ctypes, json, math, os, socket, struct, sys, time
from look_and_rudder import RudderMixer, view_pose
from control_filters import Controls

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG = os.path.join(HERE, "stick_config.json")
AXES = ("roll", "pitch", "rudder", "brake", "trim")
VIEW_BIT, KT, FT = 2, 1.943844, 3.28084
DEFAULT = {
    "swap_stick": True,                 # the joystick board sits turned by 90 degrees: A0 is fore/aft, A1 is left/right
    "filters": True,
    "expo": {"roll": 0.35, "pitch": 0.35, "rudder": 0.25},     # 0 = straight line, higher = softer near the centre
    "trim_points": None,                # uneven trim pot: [[reading, -1], [reading, 0], [reading, 1]], readings going up
    "port": None,                       # e.g. "COM5"; None = find the Nano
    # dead = dead zone round the middle; the rudder needs more, the rubber band does not bring it back to exactly the same place
    "axes": {a: {"min": 0, "mid": 2046, "max": 4092, "invert": a in ("roll", "rudder"), "dead": {"roll": 0.03, "pitch": 0.03, "rudder": 0.12}.get(a, 0.02)} for a in AXES},
    # signs are guesses until the first flight: flip to -1 if something goes the wrong way
    "bank_sign": 1, "pitch_sign": 1, "yaw_sign": 1, "rudder_kp": 0.06, "rudder_ki": 0.05,
    "look_yaw_sign": 1, "look_pitch_sign": 1, "look_roll_sign": 1,
}


def load_config():
    cfg = json.loads(json.dumps(DEFAULT))
    if os.path.exists(CONFIG):
        with open(CONFIG, encoding="utf-8") as f:
            saved = json.load(f)
        for a, v in saved.pop("axes", {}).items():
            cfg["axes"][a].update(v)
        cfg.update(saved)
    return cfg


def parse(line):
    """'S,1,2,3,4,5,6*CS' -> ([5 axes], buttons) or None if damaged."""
    try:
        body, cs = line.strip().split("*")
        x = 0
        for ch in body:
            x ^= ord(ch)
        v = body.split(",")
        if x != int(cs, 16) or v[0] != "S" or len(v) != 7:
            return None
        return [int(q) for q in v[1:6]], int(v[6])
    except (ValueError, IndexError):
        return None


def order(raw, cfg):
    """readings in the order of AXES"""
    return [raw[1], raw[0]] + raw[2:] if cfg["swap_stick"] else raw


def scale(raw, c, centred):
    """raw 0..4092 -> -1..1 around the middle, or 0..1 for the airbrake."""
    if centred:
        span = (c["max"] - c["mid"]) if raw >= c["mid"] else (c["mid"] - c["min"])
        v = (raw - c["mid"]) / max(1, span)
        v = 0.0 if abs(v) < c["dead"] else (v - math.copysign(c["dead"], v)) / (1 - c["dead"])
        v = max(-1.0, min(1.0, v))
        return -v if c["invert"] else v
    v = max(0.0, min(1.0, (raw - c["min"]) / max(1, c["max"] - c["min"])))
    v = 1 - v if c["invert"] else v
    return 0.0 if v < c["dead"] else v


class VJoy:
    USAGE = {"x": 0x30, "y": 0x31, "z": 0x32, "rz": 0x35, "sl": 0x36}

    def __init__(self, dev=1):
        dll = os.path.join(os.environ.get("ProgramFiles", r"C:\Program Files"), "vJoy", "x64", "vJoyInterface.dll")
        try:
            self.d, self.dev = ctypes.WinDLL(dll), dev
        except OSError:
            sys.exit("vJoy not found (%s). Install vJoy 2.2.2.0, and use a 64-bit Python." % dll)
        if not self.d.vJoyEnabled() or not self.d.AcquireVJD(dev):
            sys.exit("vJoy device %d is not available. Is another copy of this app running?" % dev)
        self.failed = self.lost = False
        self.next_check = 0.0

    def axis(self, name, v):                        # v -1..1
        if not self.d.SetAxis(ctypes.c_long(int(round((v + 1) / 2 * 32767))), self.dev, self.USAGE[name]):
            self.failed = True

    def keep(self):
        """Once a second: if vJoy no longer listens to this app, take the device back. Returns True while the link is good."""
        now = time.time()
        if now < self.next_check:
            return not self.lost
        self.next_check = now + 1
        if self.d.GetVJDStatus(self.dev) != 0 or self.failed:       # 0 = owned by this app
            self.d.RelinquishVJD(self.dev)
            ok = bool(self.d.AcquireVJD(self.dev))
            if ok or not self.lost:
                print("Virtual joystick link lost: " + ("taken back." if ok else "trying again every second."), flush=True)
            self.lost, self.failed = not ok, False
        return not self.lost

    def buttons(self, bits):
        for i in range(5):
            self.d.SetBtn(int(bits >> i & 1), self.dev, ctypes.c_ubyte(i + 1))

    def close(self):
        self.d.RelinquishVJD(self.dev)


class Nano:
    def __init__(self, port):
        try:
            import serial
            from serial.tools import list_ports
        except ImportError:
            sys.exit("The pyserial package is missing. Install it with:  python -m pip install pyserial")
        if not port:
            known = [p.device for p in list_ports.comports() if p.vid in (0x1A86, 0x0403, 0x2341, 0x10C4)]   # CH340, FTDI, Arduino, CP210x
            if len(known) != 1:
                sys.exit("Expected one Nano, found %s. Give the port yourself, for example: --port COM5" % (known or "none"))
            port = known[0]
        self.s, self.buf = serial.Serial(port, 115200, timeout=0, write_timeout=0.05), b""
        print("Nano on", port)

    def lines(self):
        self.buf += self.s.read(4096)
        *done, self.buf = self.buf.split(b"\n")
        return [q.decode("ascii", "ignore") for q in done]

    def lcd(self, row, text):
        self.s.write(("%d%s\n" % (row, text[:16])).encode("ascii", "replace"))


class SimNano:
    """Moves every control so the whole chain can be tested without hardware."""
    def __init__(self, cfg=None):
        a = cfg["axes"] if cfg else {}
        self.span = [(a[k]["min"], a[k]["max"]) if a else (46, 4046) for k in ("pitch", "roll", "rudder", "brake", "trim")]
        self.t0 = self.last = time.time()
        self.screen = {}

    def lines(self):
        now = time.time()
        if now - self.last < 0.01:
            return []
        self.last, t = now, now - self.t0
        w = lambda i, f, k: int((self.span[i][0] + self.span[i][1]) / 2 + (self.span[i][1] - self.span[i][0]) * 0.49 * math.sin(t * f + k))
        body = "S,%d,%d,%d,%d,%d,%d" % (w(0, 1, 0), w(1, 1.3, 1), w(2, 0.7, 0), w(3, 0.5, 2), w(4, 0.3, 0), 2 if int(t) % 4 >= 2 else 0)
        x = 0
        for ch in body:
            x ^= ord(ch)
        return ["%s*%02X" % (body, x)]

    def lcd(self, row, text):
        self.screen[row] = text


class Telemetry:
    def __init__(self, port):
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.s.bind(("127.0.0.1", port))
        except OSError:
            sys.exit("UDP port %d is busy: another program is listening to Condor. "
                     "Let that one forward the data to another port and start this app with --udp-port." % port)
        self.s.setblocking(False)
        self.v, self.t = {}, 0.0

    def poll(self):
        while True:
            try:
                data = self.s.recv(8192)
            except (BlockingIOError, ConnectionResetError):
                break
            for ln in data.decode("ascii", "ignore").splitlines():
                k, _, val = ln.partition("=")
                try:
                    self.v[k.strip().lower()] = float(val)
                except ValueError:
                    pass
            self.t = time.time()
        return time.time() - self.t < 1.0           # fresh?

    def get(self, key):
        return self.v.get(key, 0.0)


def lcd_lines(tel, fresh):
    """ 55kt    2350ft      airspeed (Condor sends m/s), altitude
        +2.4kt  ---|o--     vario, yaw string: one step = 3 degrees"""
    if not fresh:
        return "LAUNCH BOX", "Condor: no data"
    ias = "%4d" % round(tel.get("airspeed") * KT) if "airspeed" in tel.v else "  --"
    ys = math.degrees(tel.get("yawstringangle"))
    bar = list("---|---")
    bar[max(0, min(6, int(round(3 + ys / 3))))] = "o"
    return "%skt  %6dft" % (ias, round(tel.get("altitude") * FT)), "%+5.1fkt  %s" % (tel.get("vario") * KT, "".join(bar))


def calibrate(nano, cfg):
    lo, hi, rest, end = [4092] * 5, [0] * 5, None, time.time() + 15
    print("Let go of everything for 2 s (stick and rudder centred)...")
    time.sleep(2)
    nano.lines()
    seen = []
    while len(seen) < 50 and time.time() < end:
        seen += [order(p[0], cfg) for p in map(parse, nano.lines()) if p]
        time.sleep(0.01)
    if len(seen) < 50:
        sys.exit("No clean data from the Nano.")
    rest = [sorted(q[i] for q in seen)[len(seen) // 2] for i in range(5)]
    print("Now move every control to both limits. 15 s...")
    end = time.time() + 15
    while time.time() < end:
        for p in map(parse, nano.lines()):
            if p:
                lo = [min(a, b) for a, b in zip(lo, order(p[0], cfg))]
                hi = [max(a, b) for a, b in zip(hi, order(p[0], cfg))]
        time.sleep(0.005)
    for i, a in enumerate(AXES):
        mid = (lo[i] + hi[i]) // 2 if a in ("brake", "trim") else rest[i]
        if hi[i] - lo[i] < 100 or not lo[i] < mid < hi[i]:
            print("  %-6s barely moved (%d to %d): kept the old values" % (a, lo[i], hi[i]))
            continue
        cfg["axes"][a].update(min=lo[i], mid=mid, max=hi[i])
        print("  %-6s %4d .. %4d .. %4d" % (a, lo[i], mid, hi[i]))
    with open(CONFIG, "w", encoding="utf-8") as f:
        json.dump(cfg, f, indent=2)
    print("Saved", CONFIG)


def run(nano, cfg, udp_port, seconds=None):
    joy, tel = VJoy(), Telemetry(udp_port)
    head = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    mix = RudderMixer(cfg["rudder_kp"], cfg["rudder_ki"], cfg["yaw_sign"])
    ax, shown, t0 = cfg["axes"], {}, time.time()
    last_rx = last_step = time.time()
    next_lcd, lost, bad, good = 0.0, False, 0, 0
    ctl = Controls(ax, scale, cfg["expo"], cfg["trim_points"]) if cfg["filters"] else None
    rz, said = 0.0, not ctl
    print("Running. Ctrl+C to stop.")
    try:
        while seconds is None or time.time() - t0 < seconds:
            got = None
            for ln in nano.lines():
                p = parse(ln)
                if p:
                    got, good = p, good + 1
                    if ctl:
                        v = ctl.update(order(p[0], cfg))        # every line, not only the newest
                elif ln.startswith("S"):
                    bad += 1
            now, fresh = time.time(), tel.poll()
            joy.keep()
            if got:
                last_rx, lost = now, False
                btn = got[1]
                view = bool(btn & VIEW_BIT)
                if not ctl:
                    raw = order(got[0], cfg)
                    v = {a: scale(q, ax[a], a != "brake") for a, q in zip(AXES, raw)}
                    v["look"] = v["rudder"]
                if not said and ctl.start is None:
                    said = True
                    print("Centres taken now: " + (ctl.note or "none, the saved ones are used (a control was held or moving)"), flush=True)
                joy.axis("x", v["roll"])
                joy.axis("y", v["pitch"])
                joy.axis("z", v["brake"] * 2 - 1)
                if v["trim"] is not None:
                    joy.axis("sl", v["trim"])
                ys = math.degrees(tel.get("yawstringangle")) if fresh else 0.0
                want, top = mix.update(v["rudder"], view, ys, now - last_step), 6.0 * min(0.1, now - last_step)
                rz = rz + max(-top, min(top, want - rz)) if ctl else want       # no kick when auto rudder hands back
                joy.axis("rz", rz)
                joy.buttons(btn)
                bank = math.degrees(tel.get("bank")) * cfg["bank_sign"] if fresh else 0.0
                pitch = math.degrees(tel.get("pitch")) * cfg["pitch_sign"] if fresh else 0.0
                y, p, r = view_pose(v["look"], bank, pitch) if view else (0.0, 0.0, 0.0)
                head.sendto(struct.pack("<6d", 0, 0, 0, y * cfg["look_yaw_sign"], p * cfg["look_pitch_sign"],
                                        r * cfg["look_roll_sign"]), ("127.0.0.1", 4242))
                last_step = now
                if now >= next_lcd:                 # 5 times a second, only what changed
                    next_lcd = now + 0.2
                    text = list(lcd_lines(tel, fresh))
                    text[1] = ctl and ctl.message() or text[1]
                    for i, tx in enumerate(text, 1):
                        if shown.get(i) != (tx, int(now)):          # repeat every second as a heartbeat
                            nano.lcd(i, tx)
                            shown[i] = (tx, int(now))
            elif now - last_rx > (0.5 if good else 4) and not lost:      # the Nano restarts for ~2 s when the port opens
                lost, rz = True, 0.0
                if ctl:
                    ctl.reset()
                print("Nano stopped answering: stick and rudder centred.")
                for a in ("x", "y", "rz"):
                    joy.axis(a, 0.0)
                joy.buttons(0)
            time.sleep(0.002)
    except KeyboardInterrupt:
        pass
    finally:
        for a in ("x", "y", "rz"):
            joy.axis(a, 0.0)
        joy.buttons(0)
        joy.close()
    print("Stopped. %d good lines, %d damaged." % (good, bad))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--calibrate", action="store_true")
    ap.add_argument("--udp-port", type=int, default=55278)
    ap.add_argument("--port", help="the Nano's port, for example COM5, if it is not found by itself")
    ap.add_argument("--sim", type=float, metavar="SECONDS")
    a = ap.parse_args()
    c = load_config()
    n = SimNano(c) if a.sim else Nano(a.port or c["port"])
    if a.calibrate:
        calibrate(n, c)
    else:
        run(n, c, a.udp_port, a.sim)
