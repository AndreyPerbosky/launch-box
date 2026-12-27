"""Filters for every control: made-up faults and delay, no hardware needed."""
import math, os, random, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from control_filters import Controls, TrimFilter
from launch_box_app import scale
AX = dict(roll=dict(min=0, mid=2092, max=4092, invert=True, dead=.03), pitch=dict(min=0, mid=1997, max=4092, invert=False, dead=.03),
          rudder=dict(min=1680, mid=1978, max=2310, invert=False, dead=.12), brake=dict(min=1607, mid=2163, max=2720, invert=False, dead=.02),
          trim=dict(min=5, mid=2028, max=4045, invert=False, dead=.02))
EX = dict(roll=.35, pitch=.35, rudder=.25); PTS = [[115, -1], [270, 0], [520, 1]]
REST = [2092, 1997, 1978, 1610, 270]; res = []; rnd = random.Random(2)
def new(pts=PTS): return Controls(AX, scale, EX, pts)
def play(rows, c=None): c = c or new(); return [dict(c.update(list(r)), msg=c.message()) for r in rows]
def rest(n, **k):
    b = dict(zip(("roll", "pitch", "rudder", "brake", "trim"), REST)); b.update(k)
    return [[b[a] + rnd.randint(-2, 2) for a in b] for _ in range(n)]
def check(name, ok, info=""): res.append(bool(ok)); print("%-58s %s  %s" % (name, "OK" if ok else "FAIL", info))
def big(o, a): v = [x[a] for x in o if x[a] is not None]; return max(abs(q - p) for p, q in zip(v, v[1:]))
o = play(rest(600)); check("hands off: everything exactly still", all(x["roll"] == x["pitch"] == x["rudder"] == x["brake"] == 0 for x in o))
r = rest(200, pitch=2800); q = [list(x) for x in r]; [q[i].__setitem__(1, v) for i, v in ((100, 4092), (130, 0), (160, 4092))]
o = play(q); check("stick: single wrong readings ignored", max(abs(x["pitch"] - o[90]["pitch"]) for x in o[90:]) < .01)
o = play(rest(100) + rest(300, pitch=4092) + rest(200)); check("stick wire lost: never hard over, named, comes back", max(abs(x["pitch"]) for x in o) < .05 and o[300]["msg"] == "CHECK STICK" and o[-1]["pitch"] == 0 and o[-1]["msg"] is None, o[300]["msg"])
o = play(rest(100, pitch=2900) + rest(300, pitch=0)); check("stick wire lost while pulling: eases to the centre", abs(o[-1]["pitch"]) < .01 and big(o[100:], "pitch") < .03, "%.2f -> %.2f" % (o[90]["pitch"], o[-1]["pitch"]))
s = rest(100) + [[2092, 1997 + min(2095, 370 * i), 1978, 1610, 270] for i in range(60)] + rest(100); o = play(s); check("stick pushed as fast as possible: full travel, no warning", max(x["pitch"] for x in o) > .99 and not any(x["msg"] and "CHECK" in x["msg"] for x in o))
o = play(rest(100) + rest(300, brake=4092) + rest(200)); check("airbrake ground lost: stays shut, named", max(x["brake"] for x in o) == 0 and o[250]["msg"] == "CHECK AIRBRAKE" and o[-1]["msg"] is None)
f = rest(100) + [x for _ in range(20) for x in rest(12) + rest(rnd.randint(4, 30), brake=4092)]; check("airbrake contact crackling: stays shut", max(x["brake"] for x in play(f)) == 0)
o = play([[2092, 1997, 1978, 4092, 270]] * 300); check("airbrake wire off from the start: shut and named", max(x["brake"] for x in o) == 0 and o[-1]["msg"] == "CHECK AIRBRAKE")
o = play(rest(200, brake=1654)); check("airbrake at its real resting place (1654): shut", max(x["brake"] for x in o) == 0)
o = play(rest(100) + rest(300, brake=2648)); check("airbrake at its real end (2648): fully open", o[-1]["brake"] > .99, "%.2f" % o[-1]["brake"])
o = play(rest(100) + rest(300, rudder=2900)); check("rudder wire lost: centred, named", max(abs(x["rudder"]) for x in o) < .01 and o[-1]["msg"] == "CHECK RUDDER")
o = play(rest(300, rudder=2058, pitch=2040)); check("rests somewhere else today: taken as the centre", all(x["rudder"] == x["pitch"] == 0 for x in o))
c = new(); play(rest(300, rudder=2250, pitch=3000), c); check("held over at the start: centre kept", c.ax["rudder"]["mid"] == 1978 and c.ax["pitch"]["mid"] == 1997)
def delay(a, i, lo, hi, f):                         # smooth sine: shift that fits best, in readings of 10 ms
    m, h = (lo + hi) / 2, (hi - lo) / 2; rows = rest(100)
    for n in range(600): x = list(REST); x[i] = round(m + h * math.sin(2 * math.pi * f * n / 100) * .9) + rnd.randint(-2, 2); rows.append(x)
    o = [x[a] for x in play(rows)][200:]; w = [scale(x[i], dict(AX[a], dead=.0), a != "brake") for x in rows][200:]
    return 10 * min(range(25), key=lambda k: -sum(p * q for p, q in zip(o[k:], w)) / len(w[:len(o) - k]))
d = {"stick slow 0.5 Hz": delay("pitch", 1, 0, 4092, .5), "stick fast 2 Hz": delay("pitch", 1, 0, 4092, 2), "rudder 1 Hz": delay("rudder", 2, 1680, 2310, 1)}
check("added delay under 50 ms", max(d.values()) < 50, d)
v = [x["pitch"] for x in play([[2092, 2500 + rnd.randint(-40, 40), 1978, 1610, 270] for _ in range(500)])][150:]; e = scale(2540, AX["pitch"], True) - scale(2460, AX["pitch"], True)
check("shaky hand: movement cut to less than half", max(v) - min(v) < e / 2, "%.3f instead of %.3f" % (max(v) - min(v), e))
o = play(rest(150) + rest(600, trim=520) + rest(600, trim=115)); check("trim: reaches both ends of its clean part, no kick", o[740]["trim"] > .97 and o[-1]["trim"] < -.97 and big(o, "trim") < .02, "biggest step %.3f" % big(o, "trim"))
o = play(rest(200) + [[2092, 1997, 1978, 1610, 4092]] * 60 + rest(200)); check("trim contact lost for 0.6 s: ignored", max(abs(x["trim"]) for x in o if x["trim"] is not None) < .04)
print("ALL OK" if all(res) else "NOT ALL OK"); sys.exit(not all(res))
