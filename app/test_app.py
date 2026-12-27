"""End-to-end test without the Nano or Condor: simulated stick + fake telemetry -> app -> real vJoy driver, read back as Windows sees it."""
import json, math, os, socket, struct, subprocess, sys, threading, time
os.environ.update(SDL_VIDEODRIVER="dummy", SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS="1", PYGAME_HIDE_SUPPORT_PROMPT="1")
import pygame
import launch_box_app as app

# 1. unit checks
assert app.parse("S,1,2,3,4,5,6*00") is None and app.parse("rubbish") is None
sim = app.SimNano(); sim.last = 0
assert app.parse(sim.lines()[0])
c = dict(min=500, mid=2000, max=4000, invert=False, dead=0.02)
assert [round(app.scale(r, c, True), 3) for r in (0, 500, 2000, 4000, 4092)] == [-1, -1, 0, 1, 1]
assert app.scale(500, c, False) == 0 and app.scale(4000, c, False) == 1
class T:
    v = dict(airspeed=28.3, altitude=716.3, vario=1.23, yawstringangle=math.radians(-8))
    def get(self, k): return self.v.get(k, 0.0)
def show(): l = app.lcd_lines(T(), True); print("LCD |%s|\n    |%s|" % tuple(q.ljust(16) for q in l)); assert max(map(len, l)) <= 16; return l
assert show() == ("  55kt    2350ft", " +2.4kt  o--|---")
T.v.update(yawstringangle=0.0); assert show()[1].endswith("---o---")
T.v.update(yawstringangle=math.radians(3)); assert show()[1].endswith("---|o--")
T.v = dict(airspeed=90, altitude=12000, vario=-15, yawstringangle=3); show()
T.v = dict(altitude=0, vario=0); assert show()[0].startswith("  --kt")

# 2. whole chain
head = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); head.bind(("127.0.0.1", 4242)); head.setblocking(False)
tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); stop = False
def condor():
    while not stop:
        tx.sendto(("airspeed=28\naltitude=700\nvario=1.2\nbank=%f\npitch=0\nyawstringangle=0.05" % math.radians(40)).encode(), ("127.0.0.1", 55279)); time.sleep(0.05)
threading.Thread(target=condor, daemon=True).start()
p = subprocess.Popen([sys.executable, "launch_box_app.py", "--sim", "9", "--udp-port", "55279"], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
pygame.init(); pygame.joystick.init()
js = [pygame.joystick.Joystick(i) for i in range(pygame.joystick.get_count())]
print("Windows sees:", [(j.get_name(), j.get_numaxes(), j.get_numbuttons()) for j in js])
j = [q for q in js if "vjoy" in q.get_name().lower()][0]
lo, hi, view_seen, poses, gap, last, prev = [9] * j.get_numaxes(), [-9] * j.get_numaxes(), 0, [], 0, None, None
t0 = time.time()
while time.time() - t0 < 8.5:
    pygame.event.pump()
    a = [j.get_axis(i) for i in range(j.get_numaxes())]
    lo, hi = [min(x, y) for x, y in zip(lo, a)], [max(x, y) for x, y in zip(hi, a)]
    view_seen |= j.get_button(1)
    try:
        while True: poses.append(struct.unpack("<6d", head.recv(100)))
    except BlockingIOError: pass
    time.sleep(0.005)
out = p.communicate(timeout=10)[0]; stop = True
print(out.strip())
for i, (x, y) in enumerate(zip(lo, hi)): print("  axis %d  %.2f .. %.2f" % (i, x, y))
look = [q for q in poses if abs(q[3]) > 1]
print("head packets %d (%.0f a second), looking %d, max yaw %.0f, pitch %.0f" % (len(poses), len(poses) / 8.5, len(look), max(abs(q[3]) for q in look), max(abs(q[4]) for q in look)))
assert p.returncode == 0 and view_seen and sum(y - x > 1 for x, y in zip(lo, hi)) >= 5 and look
assert " 0 damaged" in out
print("ALL TESTS PASS")
