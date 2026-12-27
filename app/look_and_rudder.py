"""LAUNCH BOX: level look and auto rudder while VIEW is held.
Pure logic, no hardware. Run it to self-test on made-up numbers.
Axes: x forward, y right, z down. Angles in degrees: bank + right, pitch + up, look + right."""
import math

LOOK_MAX = 120.0       # look angle at full rocker travel


def _rot(yaw, pitch, roll):
    y, p, r = (math.radians(a) for a in (yaw, pitch, roll))
    cy, sy, cp, sp, cr, sr = math.cos(y), math.sin(y), math.cos(p), math.sin(p), math.cos(r), math.sin(r)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def level_look(look, bank, pitch, level_horizon=True):
    """Head yaw, pitch, roll relative to the cockpit so the eyes sweep along the real horizon.
    look = angle away from the glider's heading, measured on the horizon."""
    body, view = _rot(0, pitch, bank), _rot(look, 0, 0)
    h = [[sum(body[k][i] * view[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
    yaw = math.degrees(math.atan2(h[1][0], h[0][0]))
    pit = math.degrees(math.asin(max(-1.0, min(1.0, -h[2][0]))))
    rol = math.degrees(math.atan2(h[2][1], h[2][2])) if level_horizon else 0.0
    return yaw, pit, rol


def view_pose(rocker, bank, pitch, fade=30.0):
    """Rocker -1..1 to head pose. Straight ahead = normal cockpit view; fully levelled once you look past `fade` degrees."""
    look = rocker * LOOK_MAX
    k = min(1.0, abs(look) / fade)
    return level_look(look, bank * k, pitch * k)


class RudderMixer:
    """Rocker = rudder. While VIEW is held, the yaw string drives the rudder instead.
    After VIEW is released, auto rudder stays on until the rocker is back near the centre, so there is no kick."""
    def __init__(self, kp=0.06, ki=0.05, sign=1.0):     # gains and sign to be tuned in Condor
        self.kp, self.ki, self.sign, self.i, self.auto = kp, ki, sign, 0.0, False

    def update(self, rocker, view_held, yawstring_deg, dt):
        if view_held and not self.auto:
            self.auto, self.i = True, rocker
        elif self.auto and not view_held and abs(rocker) < 0.08:
            self.auto = False
        if not self.auto:
            return rocker
        e = self.sign * yawstring_deg
        self.i = max(-1.0, min(1.0, self.i + self.ki * e * dt))
        return max(-1.0, min(1.0, self.i + self.kp * e))


def _selftest():
    worst = 0.0
    for bank in range(-60, 61, 15):
        for pitch in (-15, 0, 10):
            for look in range(-120, 121, 10):
                h, b = _rot(*level_look(look, bank, pitch)), _rot(0, pitch, bank)
                w = [[sum(b[i][k] * h[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
                worst = max(worst, abs(w[2][0]), abs(w[2][1]))      # 0 = eyes on the horizon, head level
    print("level look: worst horizon error %.1e (0 is perfect)" % worst)
    assert worst < 1e-9
    for look in (0, 45, 90, -45, -90):
        print("  40 deg right bank, look %4d -> head yaw %6.1f pitch %6.1f roll %6.1f" % ((look,) + level_look(look, 40, 0)))

    assert all(abs(v) < 1e-9 for v in view_pose(0, 40, 5))
    path = [view_pose(i / 200.0, 40, 5) for i in range(-200, 201)]
    step = max(abs((q[n] - p[n] + 180) % 360 - 180) for p, q in zip(path, path[1:]) for n in range(3))
    print("view sweep: no jump at centre, biggest step %.1f deg for 0.5%% rocker travel" % step)
    assert step < 5

    # toy yaw model (NOT Condor): slip pulled back by the fin, pushed by a roll-in, new data every 0.1 s
    def fly(auto):
        m, slip, rate, rud, peak, t = RudderMixer(), 0.0, 0.0, 0.0, 0.0, 0.0
        while t < 12:
            if int(round(t * 100)) % 10 == 0:
                rud = m.update(0.0, auto, slip, 0.1)
            push = 25.0 if 1 < t < 4 else 3.0 if t >= 4 else 0.0
            rate += (push - 4.0 * slip - 2.0 * rate - 40.0 * rud) * 0.01
            slip += rate * 0.01
            peak, t = max(peak, abs(slip)), t + 0.01
        return peak, abs(slip)
    a, b = fly(False), fly(True)
    print("toy yaw model, slip peak / end: rudder centred %.1f / %.2f deg, auto %.1f / %.2f deg" % (a + b))
    assert b[0] < a[0] and b[1] < 0.2

    m = RudderMixer()
    m.update(0, True, 0, 0.02)
    held = m.update(0.9, True, 0, 0.02)
    after = m.update(0.9, False, 0, 0.02)
    m.update(0.0, False, 0, 0.02)
    back = m.update(0.5, False, 0, 0.02)
    print("rocker at 0.9: rudder while VIEW held %.2f, just after release %.2f; after re-centring, 0.5 gives %.2f" % (held, after, back))
    assert held == after == 0 and back == 0.5


if __name__ == "__main__":
    _selftest()
