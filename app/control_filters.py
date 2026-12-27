"""Control filters: make cheap pots and a short thumbstick fly nicely. Pure logic, one update per line from the Nano (about 100 a second).
Every control   single wrong readings dropped; a lost wire is noticed: the last good value is held, then the control eases to its
                safe place (stick and rudder centred, airbrake closed) and the LCD names it
Stick, rudder   steady when held still, no delay when moved fast; softer near the centre (expo); centre taken again at every start
Airbrake        locks shut near the closed end, reaches fully open a little before the end stop
Trim            jumps dropped, a big change counts once it has settled, then it glides; optional curve for an uneven pot"""
import math
from collections import deque

HZ = 100.0


class Guard:
    """raw -> raw without spikes. fault = True while the reading cannot be real."""
    def __init__(self, lo, hi, jump, safe):
        self.lo, self.hi, self.jump, self.safe = lo, hi, jump, safe
        self.reset()

    def reset(self):
        self.last3, self.good, self.fault, self.n_bad, self.n_ok, self.cand = deque(maxlen=3), None, False, 0, 0, None

    def update(self, raw):
        self.last3.append(raw)
        m = sorted(self.last3)[len(self.last3) // 2]
        rail, outside = m <= 2 or m >= 4090, not self.lo <= m <= self.hi
        if self.good is None:                                   # first reading
            self.good, self.fault = (self.safe, True) if outside else (m, False)
        elif self.fault:                                        # 0.1 s of believable readings ends the fault
            self.n_ok = 0 if outside or rail else self.n_ok + 1
            self.n_bad += 1
            if self.n_ok >= 10:
                self.good, self.fault, self.n_bad = m, False, 0
        elif outside or (abs(m - self.good) > self.jump and rail):
            self.n_bad += 1
            if self.n_bad >= 8:                                 # 0.08 s: not a spike any more
                self.fault, self.n_ok = True, 0
        elif abs(m - self.good) > self.jump:                    # a leap no hand can make: believe it only if it stays there
            self.n_bad = self.n_bad + 1 if self.cand is not None and abs(m - self.cand) <= self.jump else 1
            self.cand = m
            if self.n_bad >= 12:
                self.good, self.n_bad = m, 0
        else:
            self.good, self.n_bad = m, 0
        return self.safe if self.fault and self.n_bad > 50 else self.good       # held for half a second first


class Smooth:
    """One-euro filter: strong smoothing for slow, trembling hands, almost none in fast moves. Then a speed limit (units a second)."""
    def __init__(self, cutoff, beta, speed):
        self.cutoff, self.beta, self.speed, self.x, self.dx, self.out = cutoff, beta, speed, None, 0.0, None

    @staticmethod
    def _a(fc):
        return 1 / (1 + HZ / (2 * math.pi * fc))

    def update(self, v, speed=None):
        if self.x is None:
            self.x = self.out = v
        self.dx += self._a(5.0) * ((v - self.x) * HZ - self.dx)
        self.x += self._a(self.cutoff + self.beta * max(0.0, abs(self.dx) - 0.4)) * (v - self.x)
        top = (speed or self.speed) / HZ
        self.out += max(-top, min(top, self.x - self.out))
        return self.out


class TrimFilter:
    SHORT, LONG, END = 25, 66, 112      # samples; one in ten may be wrong, so 0.6 s and 1 s of good ones

    def __init__(self, lo=0, hi=4092):
        span = hi - lo
        self.lo, self.hi, self.agree, self.far = lo, hi, max(90, span * 0.05), max(120, span * 0.075)
        self.flicker, self.step = max(5, span * 0.0035), span / (4 * HZ)         # end to end takes at least 4 s
        self.reset()

    def reset(self):
        self.buf, self.seen, self.out = deque(maxlen=self.END), None, getattr(self, "out", None)

    def _steady(self, n):
        if len(self.buf) < n:
            return None
        v, cut = sorted(list(self.buf)[-n:]), n // 10
        return v[n // 2] if v[-1 - cut] - v[cut] <= self.agree else None

    def update(self, raw):
        """clean value, or None until the first steady reading"""
        self.buf.append(raw)
        new = self._steady(self.SHORT)
        if new is not None and self.seen is None:
            if self._steady(self.LONG) is not None:
                self.seen = new
        elif new is not None and abs(new - self.seen) > self.flicker:
            need = self.SHORT
            if abs(new - self.seen) > self.far:
                need = self.END if new < 12 or new > 4080 else self.LONG
            if need == self.SHORT or self._steady(need) is not None:
                self.seen = new
        if self.seen is not None:
            goal = float(max(self.lo, min(self.hi, self.seen)))
            self.out = goal if self.out is None else self.out + max(-self.step, min(self.step, goal - self.out))
        return self.out


def expo(v, e):
    return (1 - e) * v + e * v ** 3


def curve(raw, pts):
    """straight lines between (reading, trim) points"""
    if raw <= pts[0][0]:
        return pts[0][1]
    for (a, u), (b, w) in zip(pts, pts[1:]):
        if raw <= b:
            return u + (w - u) * (raw - a) / (b - a)
    return pts[-1][1]


class Controls:
    """The five readings (roll, pitch, rudder, brake, trim) -> clean values for the joystick. scale = the app's own scale()."""
    NAMES = {"roll": "STICK", "pitch": "STICK", "rudder": "RUDDER", "brake": "AIRBRAKE"}
    OPEN, SHUT, FULL = 0.08, 0.05, 0.93         # airbrake: opens above, locks below, fully open from

    def __init__(self, axes, scale, expos, trim_points=None):
        self.ax, self.scale, self.expos, self.pts = {k: dict(v) for k, v in axes.items()}, scale, expos, trim_points
        self.guard, self.smooth = {}, {}
        for i, a in enumerate(("roll", "pitch", "rudder", "brake")):
            c = self.ax[a]
            span = c["max"] - c["min"]
            room, safe = max(100, span * 0.15), c["mid"] if a != "brake" else c["max"] if c["invert"] else c["min"]
            self.guard[a] = Guard(c["min"] - room, c["max"] + room, span * 0.22, safe)
        c = self.ax["trim"]
        self.trim = TrimFilter(*((self.pts[0][0], self.pts[-1][0]) if self.pts else (c["min"], c["max"])))
        self.start, self.note, self.locked, self.n, self.shown, self.until = [], "", True, 0, None, 0
        self.reset()

    def reset(self):
        """after a break in the data"""
        for g in self.guard.values():
            g.reset()
        self.smooth = {"roll": Smooth(4, 6, 10), "pitch": Smooth(4, 6, 10), "rudder": Smooth(3, 6, 8), "brake": Smooth(2, 5, 2)}
        self.trim.reset()

    def _centre(self, raw):
        """first 0.6 s after the start: hands off = this is the centre today"""
        if self.start is None:
            return
        self.start.append(raw[:3])
        if len(self.start) < 60:
            return
        for i, (a, limit) in enumerate((("roll", 0.08), ("pitch", 0.08), ("rudder", 0.35))):
            v, c = sorted(q[i] for q in self.start), self.ax[a]
            m = v[30]
            if v[-4] - v[3] <= 40 and abs(m - c["mid"]) <= limit * min(c["max"] - c["mid"], c["mid"] - c["min"]):
                self.note += "%s %d (was %d)  " % (a, m, c["mid"])
                c["mid"] = m
        self.start = None

    def update(self, raw):
        """-> dict: roll, pitch, rudder, look -1..1, brake 0..1, trim -1..1 or None"""
        self.n += 1
        self._centre(raw)
        out = {}
        for i, a in enumerate(("roll", "pitch", "rudder")):
            v = self.scale(self.guard[a].update(raw[i]), self.ax[a], True)
            v = 0.0 if self.start is not None else v            # centred until today's centre is known
            v = self.smooth[a].update(v, 2.0 if self.guard[a].fault else None)
            if a == "rudder":
                out["look"] = v
            out[a] = expo(v, self.expos.get(a, 0.0))
        v = self.scale(self.guard["brake"].update(raw[3]), dict(self.ax["brake"], dead=0.0), False)
        self.locked = v < (self.OPEN if self.locked else self.SHUT)
        v = 0.0 if self.locked else max(0.0, min(1.0, (v - self.SHUT) / (self.FULL - self.SHUT)))
        out["brake"] = 0.0 if self.locked and self.smooth["brake"].out is not None and self.smooth["brake"].out < 0.01 \
            else self.smooth["brake"].update(v, 0.5 if self.guard["brake"].fault else None)
        t = self.trim.update(raw[4])
        out["trim"] = None if t is None else curve(t, self.pts) if self.pts else self.scale(t, self.ax["trim"], True)
        if t is not None:
            pc = round(out["trim"] * 100)
            if self.shown is None or abs(pc - self.shown) >= 3:         # new trim: on the LCD for 2 s, 10 s at the start if far off
                self.until = self.n + (1000 if self.shown is None and abs(pc) > 50 else 200)
                self.shown = pc
        return out

    def message(self):
        """second LCD line when there is something to say, else None"""
        for a, g in self.guard.items():
            if g.fault:
                return "CHECK " + self.NAMES[a]
        return "TRIM  %+4d %%" % self.shown if self.shown is not None and self.n < self.until else None
