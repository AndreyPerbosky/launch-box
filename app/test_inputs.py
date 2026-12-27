"""Shows the raw readings on the LCD and in the window, then the range of every control.
usage: python test_inputs.py [seconds] [port, for example COM5]      Close launch_box_app.py first."""
import sys, time, serial
secs = float(sys.argv[1]) if len(sys.argv) > 1 else 120
port = sys.argv[2] if len(sys.argv) > 2 else None
BTN = ["PTT", "VIEW", "GEAR", "REL", "CLICK"]; NAMES = ["left/right", "fore/aft", "rudder", "brake", "trim"]
def parse(line):
    """the 5 axes and the buttons, or None for a damaged line"""
    if not line.startswith("S,") or "*" not in line: return None
    body, cs = line.rsplit("*", 1); x = 0
    for ch in body: x ^= ord(ch)
    v = body.split(",")[1:]
    if cs != "%02X" % x or len(v) != 6: return None
    return [int(i) for i in v]
def lcd(v):
    pc = [round(i / 40.92) for i in v[:5]]
    down = "".join(n[0] for i, n in enumerate(BTN) if v[5] >> i & 1)
    return ("X%3d  Y%3d" % (pc[0], pc[1]))[:16], ("R%3d  %s" % (pc[2], down))[:16]
if __name__ == "__main__":
    if not port:
        from serial.tools import list_ports
        found = [p.device for p in list_ports.comports() if p.vid in (0x1A86, 0x0403, 0x2341, 0x10C4)]
        if len(found) != 1: sys.exit("Give the port: python test_inputs.py 120 COMx. Found: %s" % (found or "none"))
        port = found[0]
    s = serial.Serial(port, 115200, timeout=0.1); time.sleep(2.5); s.reset_input_buffer()
    t0 = time.time(); shown = printed = 0; lo, hi, seen, bad, n, first, v = [9999] * 5, [-1] * 5, 0, 0, 0, None, None
    while time.time() - t0 < secs:
        l = s.readline().decode("ascii", "replace").strip()
        if not l: continue
        p = parse(l)
        if p is None: bad += 1; continue
        v = p; n += 1; seen |= v[5]; first = first or v
        lo = [min(a, b) for a, b in zip(lo, v)]; hi = [max(a, b) for a, b in zip(hi, v)]
        if time.time() - shown > 0.15:
            a, b = lcd(v); s.write(("1%s\n2%s\n" % (a, b)).encode()); shown = time.time()
        if time.time() - printed > 5: print("%4.0f s" % (time.time() - t0), v, flush=True); printed = time.time()
    s.close(); print("good", n, "damaged", bad)
    if n:
        for i, m in enumerate(NAMES): print("%-10s start %4d  min %4d  max %4d" % (m, first[i], lo[i], hi[i]))
        print("buttons seen:", [b for i, b in enumerate(BTN) if seen >> i & 1])
