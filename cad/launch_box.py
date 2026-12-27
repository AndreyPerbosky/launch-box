"""LAUNCH BOX: a small 3D-printed glider controller for Condor. The whole model as one script, in mm.
Run it in Rhino 8 (ScriptEditor, Python 3) in an EMPTY document: it clears the document it runs in.
Set CAD_DIR to the folder that holds logo.json. WRITE = True also writes the STLs (../print/stl) and the STEP file.
Change a size in the block "sizes", run, and read the checks it prints: clashes at rest, over the travel of every control and while assembling."""
# World: x right, y away from the pilot, z up. Deck coordinates (u, v, w): on the sloped top face, w = 0 outside, negative inside.
# Names ending in * are the bought parts (modelled for checking only, sizes measured, about +/-0.5).
import json, math, os, struct
import Rhino
import Rhino.Geometry as rg
from System.Drawing import Color

CAD_DIR = globals().get("CAD_DIR") or os.path.dirname(os.path.abspath(__file__))        # or write the path here
WRITE = globals().get("WRITE", False)
doc = __rhino_doc__
TOL = 0.01
V = rg.Vector3d
P = rg.Point3d

# ---------------------------------------------------------------- sizes
W, D, H_FRONT, H_REAR, R, T = 180.0, 100.0, 30.0, 42.0, 12.0, 2.4
TW = 1.8                        # side walls: 4 lines of 0.45. Deck and base plate stay T thick
STICK, RUDDER, BRAKE, LCD, TRIM = (66.0, -14.0), (-58.0, 12.0), (-20.0, -19.0), (15.0, 26.0), (30.0, -14.0)
BUTTONS = [("PTT", 0.0, -9.0), ("VIEW", 0.0, -27.0), ("GEAR", 17.0, -9.0), ("REL", 17.0, -27.0)]
NANO_U = -37.0
FIT_SHAFT, FIT_POST, FIT_BODY, FIT_PIN = 6.2, 4.2, 12.2, (3.7, 2.9)       # from a printed fit test, as drawn
M3_CORE, M3_CLEAR = 2.9, 3.5
LUG_W, LUG_0, LUG_1 = 2.8, 7.05, 8.75         # window for the pots' locating lug: width, from and to, measured from the shaft
LUG = (2.5, 7.3, 8.3, 1.5)                   # the lug itself: width, from, to, height
POT_T, POT_BUSH, POT_TIP, POT_R = 9.0, 6.8, 15.5, 8.5                     # B10K: body behind the face, thread, shaft tip, radius
JOY_BOT, JOY_BODY, JOY_PIN = -8.7, 4.8, 11.3                              # from the gimbal centre: board underside, metal top, pin top
GIMBAL = -12.0
JOY_DU, JOY_DV = -1.5, 0.8         # board and posts moved so the gimbal lands in the middle of the hole
DOME_O, DOME_I, RIM = 18.5, 16.5, 6.8                                     # stick skirt, concentric with the gimbal; flat rim above it
HOLE_R = 17.8

slope = math.atan2(H_REAR - H_FRONT, D)
deck = rg.Plane(P(0, 0, (H_FRONT + H_REAR) / 2), V.XAxis, V(0, math.cos(slope), math.sin(slope)))
DK = rg.Transform.PlaneToPlane(rg.Plane.WorldXY, deck)


# ---------------------------------------------------------------- helpers
def box(x0, x1, y0, y1, z0, z1):
    return rg.Box(rg.Plane.WorldXY, rg.Interval(x0, x1), rg.Interval(y0, y1), rg.Interval(z0, z1)).ToBrep()


def cyl(x, y, r, z0, z1):
    return rg.Cylinder(rg.Circle(rg.Plane(P(x, y, z0), V.ZAxis), r), z1 - z0).ToBrep(True, True)


def ucyl(x0, x1, y, z, r):
    return rg.Cylinder(rg.Circle(rg.Plane(P(x0, y, z), V.XAxis), r), x1 - x0).ToBrep(True, True)


def rbox(cx, cy, sx, sy, r, z0, z1):
    pl = rg.Plane(P(cx - sx / 2, cy - sy / 2, z0), V.XAxis, V.YAxis)
    c = rg.Curve.CreateFilletCornersCurve(rg.Rectangle3d(pl, sx, sy).ToNurbsCurve(), r, TOL, 0.01)
    b = rg.Extrusion.Create(c, z1 - z0, True).ToBrep()
    if abs(b.GetBoundingBox(True).Min.Z - z0) > 0.01:
        b.Translate(0, 0, z1 - z0)
    return b


def fixdir(b):
    if b.SolidOrientation == rg.BrepSolidOrientation.Inward:
        b.Flip()
    return b


def lathe(curves, x, y, z):         # closed profile given as curves in the XZ plane (x = radius)
    j = rg.Curve.JoinCurves(curves, 0.01)
    if len(j) != 1:
        raise Exception("profile not joined: %d" % len(j))
    b = rg.RevSurface.Create(j[0], rg.Line(P(0, 0, -100), P(0, 0, 200))).ToBrep()
    b = b.CapPlanarHoles(TOL) or b
    b = fixdir(b)
    b.Translate(x, y, z)
    return b


def ln(a, b):
    return rg.LineCurve(P(a[0], 0, a[1]), P(b[0], 0, b[1]))


def union(bs):
    out = bs[0]
    for b in bs[1:]:
        r = rg.Brep.CreateBooleanUnion([out, b], TOL)
        if not r or len(r) != 1:
            raise Exception("union gave %s pieces at %s" % (len(r) if r else 0, b.GetBoundingBox(True).Center))
        out = r[0]
    out.MergeCoplanarFaces(TOL)
    return out


def cut(a, bs):
    for b in bs:
        r = rg.Brep.CreateBooleanDifference(a, b, TOL)
        if not r:
            raise Exception("cut failed at %s" % b.GetBoundingBox(True).Center)
        r = sorted(r, key=lambda q: -q.GetVolume())
        if len(r) > 1 and r[1].GetVolume() > 0.05:
            raise Exception("cut left %d pieces at %s" % (len(r), b.GetBoundingBox(True).Center))
        a = r[0]
    return a


def common(a, b):
    r = rg.Brep.CreateBooleanIntersection(a, b, TOL)
    if not r or len(r) != 1:
        raise Exception("intersection failed at %s" % a.GetBoundingBox(True).Center)
    return r[0]


def dk(*bs):
    for b in bs:
        b.Transform(DK)
    return bs[0] if len(bs) == 1 else list(bs)


def islands(b):        # the loops inside a letter's cutter, as boxes in plan
    f = max((q for q in b.Faces if q.IsPlanar(0.01) and abs(q.NormalAt(q.Domain(0).Mid, q.Domain(1).Mid).Z) > 0.99), key=lambda q: q.GetBoundingBox(True).Max.Z)
    return [l.To3dCurve().GetBoundingBox(True) for l in f.Loops if l.LoopType == rg.BrepLoopType.Inner]


LETTERS = json.load(open(os.path.join(CAD_DIR, "logo.json")))      # outlines, centred, face up
LOGO_DEEP = 0.4                  # two layers of 0.2: a second colour covers well, and it still prints face down
def text(s, u, v, w=0.0, dep=LOGO_DEEP):       # cutters under the plane at height w
    res = []
    for q in LETTERS[s]:
        assert not q["in"], s
        c = rg.PolylineCurve([P(u + x, v + y, w - dep) for x, y in q["out"] + q["out"][:1]])
        res.append(fixdir(rg.Surface.CreateExtrusion(c, V(0, 0, dep + 0.6)).ToBrep().CapPlanarHoles(TOL)))
    tb = rg.BoundingBox.Empty
    for b in res:
        tb.Union(b.GetBoundingBox(True))
    print("label %-7s %.1f x %.1f, %d letters, solid %s" % (s, tb.Max.X - tb.Min.X, tb.Max.Y - tb.Min.Y, len(res), all(b.IsSolid for b in res)))
    return res


# ---------------------------------------------------------------- shell (black, prints deck-down)
def halfspace(w0, w1):
    return dk(box(-200, 200, -200, 200, w0, w1))


outer = cut(rbox(0, 0, W, D, R, 0, 80), [halfspace(0, 200)])
top = [e.EdgeIndex for e in outer.Edges if e.GetBoundingBox(True).Min.Z > 25 and abs((e.PointAtStart - deck.Origin) * deck.ZAxis) < 0.01
       and abs((e.PointAtEnd - deck.Origin) * deck.ZAxis) < 0.01]
try:
    ch = rg.Brep.CreateFilletEdges(outer, top, [1.0] * len(top), [1.0] * len(top), rg.BlendType.Chamfer, rg.RailType.DistanceFromEdge, TOL)
    if ch and len(ch) == 1 and ch[0].IsSolid:
        outer = ch[0]
    else:
        print("NOTE: deck edge chamfer skipped")
except Exception as ex:
    print("NOTE: deck edge chamfer skipped", ex)
inner = cut(rbox(0, 0, W - 2 * TW, D - 2 * TW, R - TW, -1, 80), [halfspace(-T, 200)])
shell = cut(outer, [inner])

su, sv = STICK
ru, rv = RUDDER
bu, bv = BRAKE
lu, lv = LCD
tu, tv = TRIM
PIV = -15.0
TRIM_R, TRIM_W = 16.5, -11.2
FACE_T, WALL_TR, TERM = 37.5, 3.0, -25.0        # trim pot: its face, the wall (towards the wheel), its legs point to the rear and this much down
TROT = rg.Transform.Rotation(math.radians(TERM), V.XAxis, P(0, tv, TRIM_W))
S = -T + 0.4                    # features start 0.4 inside the deck so they fuse
add = []
# base screws, in the corners
CORNERS = [(sx * 81.0, sy * 41.0) for sx in (-1, 1) for sy in (-1, 1)] + [(0.0, -41.0)]      # the last one is the front middle
for x, y in CORNERS:
    add.append(common(cyl(x, y, 5.5, 5.3, 60), cut(rbox(0, 0, W - 2, D - 2, R - 1, 0, 80), [halfspace(S, 200)])))
# LCD posts: the bezel rests under the deck, the window shows only the glass
LCD_W = -T - 5.7
SPACER = 0.6                    # ring between post and board, as checked here
LCD_P = [(lu + a * 37.5, lv + b * 15.5) for a in (-1, 1) for b in (-1, 1)]
for u, v in LCD_P:
    add.append(dk(cyl(u, v, 3.5, LCD_W, S)))
# rudder pot: pad under the deck so the thread stays below the rocker
FACE_R = -6.0
PAD_CUT = 11.5                  # the pad stops here on the Nano's side (pot body radius 8.5)
add.append(dk(cut(cyl(ru, rv, 13, FACE_R, S), [box(ru + PAD_CUT, ru + 20, rv - 20, rv + 20, FACE_R - 1, S + 1)])))
HOOKS = [(-81.0, rv - 5.5), (-81.0, rv + 5.5)]
for u, v in HOOKS:              # rubber band hooks for rudder centring: post, cone, wider end. The band goes round both and the peg
    add.append(dk(cyl(u, v, 2.4, -10.8, S)))
    add.append(dk(lathe([ln((0, 0), (2.4, 0)), ln((2.4, 0), (3.5, -1.1)), ln((3.5, -1.1), (3.5, -1.9)), ln((3.5, -1.9), (0, -1.9))], u, v, -10.6)))
# airbrake pot: wall with an open slot, the pot drops in
FACE_B, WALL_B = -29.4, 3.0
add.append(dk(box(FACE_B, FACE_B + WALL_B, bv - 11, bv + 11, PIV - 9, S)))
# trim pot: wall like the airbrake's
add.append(dk(box(FACE_T - WALL_TR, FACE_T, tv - 11, tv + 11, TRIM_W - 9, S)))
# bridges for the wires: a cable tie or string goes through, along v
TIES = [(-12.0, 3.2), (8.0, 3.2), (48.5, 1.5), (12.5, -40.0), (-47.0, -32.0)]
for u, v in TIES:
    add.append(dk(box(u - 3.6, u + 3.6, v - 2.0, v + 2.0, -6.2, S)))
# buttons: shallow frame
add.append(dk(rbox(8.5, -18, 33, 34, 2, -T - 1.5, S)))
# Nano: guides at the corners, end stop, one ledge; the rest is held by the base post
N_TOP, N_END, N_LEN = 30.5, 46.6, 43.2        # z of the board's upper face, y of its USB end, length
N0 = N_END - N_LEN
rear = cut(rbox(0, 0, W - 2, D - 2, R - 1, 0, 80), [halfspace(S, 200)])      # inside the walls and under the deck
for a in (-1, 1):
    x0, x1 = sorted((NANO_U + a * 9.3, NANO_U + a * 10.9))
    p0, p1 = sorted((NANO_U + a * 6.6, NANO_U + a * 9.6))
    add.append(common(box(x0, x1, N0 - 1.8, N0 + 6, N_TOP - 3.0, 60), rear))
    add.append(common(box(p0, p1, N0 - 0.2, N0 + 1.7, N_TOP + 0.05, 60), rear))
add.append(common(box(NANO_U - 10.9, NANO_U + 10.9, N0 - 2.0, N0 - 0.4, N_TOP - 3.0, 60), rear))
for a in (-1, 1):
    x0, x1 = sorted((NANO_U + a * 9.3, NANO_U + a * 10.9))
    p0, p1 = sorted((NANO_U + a * 7.0, NANO_U + a * 9.6))
    add.append(common(box(x0, x1, N_END - 6, 60, N_TOP - 4.1, 60), rear))
    add.append(common(box(p0, p1, N_END - 1.6, 60, N_TOP + 0.05, 60), rear))
add.append(common(box(NANO_U - 9.6, NANO_U + 9.6, N_END - 1.8, 60, N_TOP - 4.1, N_TOP - 2.0), rear))
shell = union([shell] + add)

cuts = []
for x, y in CORNERS:
    cuts.append(cyl(x, y, 1.2, 4, 19.5))        # 2.4 for the 16 mm self-threading screw (core ~2.0, thread ~2.5-2.9). NOT for M3
for u, v in LCD_P:
    cuts.append(dk(cyl(u, v, M3_CORE / 2, LCD_W - 1, -T + 1.5)))
cuts.append(dk(box(lu - 36.2, lu + 36.2, lv - 14.2, lv + 12.3, LCD_W - 1, -T + 0.4)))     # the bezel may sit 0 to 2 below the board centre
win = []                        # window, wider at the outside
for g, w in ((3.4, 0.6), (1.0, -1.8), (1.0, -4)):
    pl = rg.Plane(P(lu, lv - 0.8, w), V.XAxis, V.YAxis)        # glass 65.2 x 14.4, 0.6 below the board centre
    win.append(rg.Rectangle3d(pl, rg.Interval(-32.0 - g, 32.0 + g), rg.Interval(-6.7 - g, 6.7 + g)).ToNurbsCurve())
lo = rg.Brep.CreateFromLoft(win, P.Unset, P.Unset, rg.LoftType.Straight, False)[0].CapPlanarHoles(TOL)
cuts.append(dk(fixdir(lo)))
cuts.append(dk(cyl(su, sv, HOLE_R, -10, 5)))
cuts.append(dk(cyl(ru, rv, 3.7, -10, 5)))
cuts.append(dk(box(ru - LUG_1, ru - LUG_0, rv - LUG_W / 2, rv + LUG_W / 2, FACE_R - 1, -T)))        # locating lug of the pot
PEG = (ru - 13.0, rv)
cuts.append(dk(rbox(PEG[0] + 0.6, PEG[1], 6.6, 15.0, 2.0, -10, 5)))                 # slot for the centring peg (also the end stops)
cuts.append(dk(rbox(-18.25, bv, 8.7, 33, 2.9, -T - 1, 5)))                          # wide enough for the lever hub to go in from above
cuts.append(dk(box(FACE_B - 1, FACE_B + WALL_B + 1, bv - 3.7, bv + 3.7, PIV - 12, PIV)))
cuts.append(dk(ucyl(FACE_B - 1, FACE_B + WALL_B + 1, bv, PIV, 3.7)))
cuts.append(dk(box(FACE_B - 1, FACE_B + WALL_B + 1, bv - LUG_W / 2, bv + LUG_W / 2, PIV + LUG_0, PIV + LUG_1)))
cuts.append(dk(rbox(tu, tv, 8.6, 30, 2, -T - 1, 5)))
cuts.append(dk(box(FACE_T - WALL_TR - 1, FACE_T + 1, tv - 3.7, tv + 3.7, TRIM_W - 12, TRIM_W)))
cuts.append(dk(ucyl(FACE_T - WALL_TR - 1, FACE_T + 1, tv, TRIM_W, 3.7)))
_l = box(FACE_T - WALL_TR - 1, FACE_T + 1, tv - LUG_W / 2, tv + LUG_W / 2, TRIM_W + LUG_0, TRIM_W + LUG_1); _l.Transform(TROT)
cuts.append(dk(_l))
for u, v in TIES:
    cuts.append(dk(box(u - 1.8, u + 1.8, v - 3, v + 3, -4.6, -T)))
for n, u, v in BUTTONS:
    cuts.append(dk(cyl(u, v, 5.95, -10, 5)))
    cuts.append(dk(box(u - FIT_BODY / 2, u + FIT_BODY / 2, v - FIT_BODY / 2, v + FIT_BODY / 2, -10, -T)))
USB_A, USB_B, USB_Z, USB_R = 11.4, 8.9, N_TOP + 1.95, 1.0       # opening: width, height, height of its centre above the table, corner radius
usb_ = rg.Rectangle3d(rg.Plane(P(NANO_U, 44.5, USB_Z), V.XAxis, V.ZAxis), rg.Interval(-USB_A / 2, USB_A / 2), rg.Interval(-USB_B / 2, USB_B / 2)).ToNurbsCurve()
cuts.append(fixdir(rg.Surface.CreateExtrusion(rg.Curve.CreateFilletCornersCurve(usb_, USB_R, TOL, 0.01), V(0, 16, 0)).ToBrep().CapPlanarHoles(TOL)))
cuts.append(box(NANO_U - 7.4, NANO_U + 7.4, 44.0, 47.6, USB_Z - USB_B / 2, N_TOP - 1.9))      # shelf: lower middle, also clear of the port's solder legs
SILL = lambda y: USB_Z - USB_B / 2 + (y - D / 2) * math.tan(slope)         # through the outer edge of the sill, lower towards the inside
for hw, y0_, y1_, top_ in ((USB_A / 2, 47.4, 52.0, USB_Z), (7.4, 44.0, 47.6, N_TOP - 1.9)):
    sp = [P(NANO_U - hw, y0_, SILL(y0_)), P(NANO_U - hw, y1_, SILL(y1_)), P(NANO_U - hw, y1_, top_), P(NANO_U - hw, y0_, top_), P(NANO_U - hw, y0_, SILL(y0_))]
    cuts.append(fixdir(rg.Surface.CreateExtrusion(rg.PolylineCurve(sp), V(2 * hw, 0, 0)).ToBrep().CapPlanarHoles(TOL)))
shell = cut(shell, cuts)
LABELS = [("LAUNCH BOX", -54.5, -39.0, 6.0)]        # with the Discus 2a (50 span, tilted 12 degrees) above it
# travel cover: slips over the outside, rests on ribs on the deck, clicks into two shallow grooves
CV_C, CV_T, CV_ROOF, CV_IN, CV_SL = 0.3, 1.8, 1.7, 25.0, 8.0       # gap, wall, roof, room above the deck, how far it comes down the sides
CLICK_W = -5.0
def ridge(sy, reach, half, length):     # 45 degree ridge along x on the front (-1) or rear (+1) side, tip `reach` outside(-)/inside(+) of the shell side
    zc_ = (H_FRONT + H_REAR) / 2 + sy * (D / 2) * math.tan(slope) + CLICK_W
    y0 = sy * (D / 2 + 1.0); y1 = sy * (D / 2 - reach); h = abs(y1 - y0) + half
    pts = [P(-length / 2, y0, zc_ - h), P(-length / 2, y1, zc_ - half), P(-length / 2, y1, zc_ + half), P(-length / 2, y0, zc_ + h)]
    c = rg.PolylineCurve(pts + [pts[0]])
    b = rg.Surface.CreateExtrusion(c, V(length, 0, 0)).ToBrep().CapPlanarHoles(TOL)
    return fixdir(b)
shell = cut(shell, [ridge(-1, 0.6, 0.4, 16), ridge(1, 0.6, 0.4, 16)])
for s, u, v, h in LABELS:
    for b in text(s, u, v):
        shell = cut(shell, [dk(b)])

# ---------------------------------------------------------------- base (black): its posts hold everything up
base = [rbox(0, 0, W - 2 * TW - 0.6, D - 2 * TW - 0.6, R - TW - 0.3, 0, T)]
keep = box(-200, 200, -200, 200, 0.6, 100)
up = lambda b: common(dk(b), keep)
for x, y in CORNERS:
    base.append(cyl(x, y, 4.9, 1, 5.2))
JOY_W = GIMBAL + JOY_BOT
JOY_P = [(su + JOY_DU + a * 11.0, sv + JOY_DV + b) for a in (-1, 1) for b in (12.3, -14.3)]
for u, v in JOY_P:
    base.append(up(cyl(u, v, 3.6, -60, JOY_W)))
base.append(up(cyl(ru, rv, 5.0, -60, FACE_R - POT_T - 1.2)))                        # pack with foam tape: under the rudder pot
base.append(up(box(FACE_B - POT_T - 3.0, FACE_B - 1.2, bv - 5, bv + 5, -60, PIV - POT_R - 0.3)))      # under the airbrake pot
base.append(up(box(FACE_B - POT_T - 3.0, FACE_B - POT_T - 1.0, bv - 5, bv + 5, -60, PIV + 1)))        # behind it
base.append(up(box(FACE_T + 4.4, FACE_T + POT_T + 2.2, tv - 5, tv + 5, -60, TRIM_W - POT_R - 0.3)))      # under the trim pot
base.append(up(box(FACE_T + POT_T + 0.2, FACE_T + POT_T + 2.2, tv - 5, tv + 5, -60, TRIM_W - 3.8)))       # behind it, under the stick's skirt
_ty = tv * math.cos(slope) - (TRIM_W - 6.4) * math.sin(slope)                      # fills the wall's slot from below, right under the pot's thread; sides upright, so the case closes past it
base.append(common(box(FACE_T - WALL_TR + 0.2, FACE_T - 0.3, _ty - 3.0, _ty + 3.0, 0.6, 60), dk(box(-100, 100, -100, 100, -60, TRIM_W - 3.45 - 0.3))))
base.append(up(box(FACE_T - WALL_TR - 0.1, FACE_T + 0.9, tv - 7, tv + 7, -60, TRIM_W - 10)))               # its foot
for n, u, v in BUTTONS:
    base.append(up(rbox(u, v, 7, 7, 1, -60, -T - 3.9)))
base.append(box(NANO_U - 3.5, NANO_U + 3.5, N0 + 0.6, N0 + 4.2, 0.6, N_TOP - 1.75))
GRID_H = 3.5
GRID_X = [(-33.0, -68.0, 84.0), (-11.0, -68.0, 84.0), (11.0, -84.0, 84.0), (33.0, -84.0, 84.0)]     # y, from x, to x
GRID_Y = [-62.0, -37.0, -12.0, 13.0, 38.0, 63.0]                                                   # x of the cross ribs, clear of the front middle post
def lattice(w, z0, z1):         # all ribs, w wide, joined as one flat outline and extruded
    rc_ = [rg.Rectangle3d(rg.Plane(P(0, 0, z0), V.ZAxis), rg.Interval(x0, x1), rg.Interval(y - w / 2, y + w / 2)).ToNurbsCurve() for y, x0, x1 in GRID_X] + \
          [rg.Rectangle3d(rg.Plane(P(0, 0, z0), V.ZAxis), rg.Interval(x - w / 2, x + w / 2), rg.Interval(-44.0, 44.0)).ToNurbsCurve() for x in GRID_Y]
    fl = rg.Brep.CreatePlanarBreps(rg.Curve.CreateBooleanUnion(rc_, TOL), TOL)
    if len(fl) != 1:
        raise Exception("grid outline in %d pieces" % len(fl))
    return fixdir(fl[0].Faces[0].CreateExtrusion(rg.LineCurve(P(0, 0, z0), P(0, 0, z1)), True))
grid = union([lattice(2.4, 1.0, T + GRID_H), lattice(3.8, 1.1, T + 0.7)])       # ribs, and a wider foot where they meet the plate
base.append(grid)
base = union(base)
bc = [cyl(x, y, 1.6, -1, 7) for x, y in CORNERS] + [cyl(x, y, 2.7, -1, 1.2) for x, y in CORNERS] + \
     [rg.Cone(rg.Plane(P(x, y, 1.2 + 2.7), -V.ZAxis), 2.7, 2.7).ToBrep(True) for x, y in CORNERS]        # countersink, head 1.2 below the table side
bc += [dk(cyl(u, v, M3_CORE / 2, JOY_W - 9.0, JOY_W + 1)) for u, v in JOY_P]
base = cut(base, bc)

# ---------------------------------------------------------------- stick (white)
def polar(r, deg):
    return (r * math.sin(math.radians(deg)), r * math.cos(math.radians(deg)))


def arc(r, a0, a1):
    p, q, s_ = polar(r, a0), polar(r, (a0 + a1) / 2.0), polar(r, a1)
    return rg.ArcCurve(rg.Arc(P(p[0], 0, p[1]), P(q[0], 0, q[1]), P(s_[0], 0, s_[1])))


ao, ai = math.degrees(math.acos(RIM / DOME_O)), math.degrees(math.acos(RIM / DOME_I))
COL_R, SPLIT, TH_TOP = 8.5, 26.0, 35.0          # collar radius, joint face, top of the thread stub (from the gimbal centre; deck face is at 12)
az = math.degrees(math.asin(COL_R / DOME_O)); zcol = polar(DOME_O, az)[1]
dome = common(rg.Sphere(rg.Plane(P(0, 0, 0), V.YAxis, V.ZAxis), DOME_O).ToBrep(), box(-30, 30, -30, 30, RIM, 40))     # poles sideways, or the union with the neck fails
neck = lathe([ln((0, 16.0), (COL_R, 16.0)), ln((COL_R, 16.0), (COL_R, SPLIT - 0.6)), ln((COL_R, SPLIT - 0.6), (COL_R - 0.6, SPLIT)), ln((COL_R - 0.6, SPLIT), (6.0, SPLIT)),
              ln((6.0, SPLIT), (6.0, TH_TOP - 1.0)), ln((6.0, TH_TOP - 1.0), (5.0, TH_TOP)), ln((5.0, TH_TOP), (0, TH_TOP)), ln((0, TH_TOP), (0, 16.0))], 0, 0, 0)
neck = cut(neck, [cyl((COL_R + 0.7) * math.cos(a), (COL_R + 0.7) * math.sin(a), 1.4, 19.5, 40) for a in [2 * math.pi * k / 12 for k in range(12)]])     # finger flutes, to hold the hub while unscrewing
UPRIGHT = rg.Transform.Rotation(-slope, V.XAxis, P(0, 0, 0))       # from square to the deck to vertical, about the gimbal centre
neck.Rotate(math.radians(11), V.ZAxis, P(0, 0, 0)); neck.Transform(UPRIGHT)
hub = union([dome, neck])
BOSS = 3.2
rc = 9.68
zc = math.sqrt(DOME_I ** 2 - rc ** 2)
z1 = zc - (rc - BOSS)
ac = math.degrees(math.asin(rc / DOME_I))
pi_, pr = polar(DOME_I, ai), polar(DOME_I, ac)
hub = cut(hub, [lathe([ln((BOSS, RIM - 1), (pi_[0], RIM - 1)), ln((pi_[0], RIM - 1), pi_), arc(DOME_I, ai, ac), ln(pr, (BOSS, z1)), ln((BOSS, z1), (BOSS, RIM - 1))], 0, 0, 0)])
hub_solid = hub.DuplicateBrep()        # no pin hole yet, for the version with the real thread
hub = cut(hub, [common(cyl(0, 0, 2.25, RIM - 1, RIM + 5.0), box(-1.85, 1.85, -5, 5, RIM - 2, 40))])      # hole 4.5 x 3.7
g1 = SPLIT + 0.05
gc = rg.Curve.CreateInterpolatedCurve([P(r, 0, z) for r, z in [(COL_R, g1 + 0.6), (8.3, 33.0), (9.5, 46.0), (8.7, 58.0), (9.8, 68.0), (7.4, 73.2), (3.0, 75.0)]], 3)
grip = lathe([ln((6.3, g1), (COL_R - 0.6, g1)), ln((COL_R - 0.6, g1), (COL_R, g1 + 0.6)), gc, ln((3.0, 75.0), (0, 75.0)), ln((0, 75.0), (0, 42.1)), ln((0, 42.1), (6.3, 35.8)), ln((6.3, 35.8), (6.3, g1))], 0, 0, 0)
stored = grip.DuplicateBrep()
grip.Rotate(math.radians(40), V.ZAxis, P(0, 0, 0)); grip.Transform(UPRIGHT)
hub.Translate(su, sv, GIMBAL); grip.Translate(su, sv, GIMBAL)

# ---------------------------------------------------------------- rudder rocker + centring peg (white)
ROCK = (2.0, 11.6)
bar = rbox(ru, rv, 56, 15, 7.2, ROCK[0], ROCK[1])
bar = cut(bar, [rg.Sphere(P(ru + s * 19, rv, 20), 12.5).ToBrep() for s in (-1, 1)])
bar = cut(bar, [cyl(ru, rv, FIT_SHAFT / 2, 0, 10.4), box(PEG[0] - 2.1, PEG[0] + 2.1, rv - 2.1, rv + 2.1, 0, 7.4),
                box(PEG[0] - 2.1, PEG[0] + 3.2, rv - 3.2, rv + 3.2, 6.0, 20)])          # the peg goes in from the top and cannot fall through
peg = box(PEG[0] - 1.95, PEG[0] + 1.95, rv - 1.95, rv + 1.95, -12.4, 7.2)
peg = union([peg, box(PEG[0] - 1.95, PEG[0] + 3.0, rv - 3.0, rv + 3.0, 6.05, 7.7)])
peg = cut(peg, [box(PEG[0] + 1.15, PEG[0] + 3, rv - 3, rv + 3, -10.4, -8.0)])        # notch for the rubber band

# ---------------------------------------------------------------- airbrake lever (white): one piece, lies flat to print
U0 = -22.0
lever = union([ucyl(U0, U0 + 7.5, bv, PIV, 6.6), box(U0, U0 + 4, bv - 4.5, bv + 4.5, PIV, 17), ucyl(U0, U0 + 14, bv, 18, 5.5)])
lever = cut(lever, [ucyl(U0 - 1, U0 + 9, bv, PIV, FIT_SHAFT / 2)])
TILT = rg.Transform.Rotation(math.radians(-32), V.XAxis, P(bu, bv, PIV))
# ---------------------------------------------------------------- trim wheel and caps (white)
wheel = union([ucyl(tu - 3.5, tu + 3.5, tv, TRIM_W, TRIM_R), ucyl(22.3, tu - 3, tv, TRIM_W, 4.8)])       # disc and hub; the hub ends before GEAR's leg plug (20.8)
wheel = cut(wheel, [ucyl(tu - 5, tu + 5, tv + (TRIM_R + 0.6) * math.cos(a), TRIM_W + (TRIM_R + 0.6) * math.sin(a), 1.5)
                    for a in [2 * math.pi * k / 21 for k in range(21)]] + [ucyl(20, tu + 5, tv, TRIM_W, FIT_SHAFT / 2), ucyl(FACE_T - POT_BUSH - 0.5, tu + 5, tv, TRIM_W, 4.2)])       # shaft hole, room for the pot's thread
POST_TOP = -T + 4.0             # top of the button post when seated
caps = {}
CAP_R = 5.3                     # 0.65 gap all round, enough for a coat of paint
for n, u, v in BUTTONS:
    caps["Cap " + n] = cut(cyl(u, v, CAP_R, POST_TOP - 2.4, POST_TOP + 1.8),
                           [box(u - FIT_POST / 2, u + FIT_POST / 2, v - FIT_POST / 2, v + FIT_POST / 2, -5, POST_TOP)])

printed = {"Shell": shell, "Base": base, "Stick hub": dk(hub), "Stick grip": dk(grip), "Rudder rocker": dk(bar), "Centring peg": dk(peg)}
lever.Transform(TILT)
printed["Airbrake lever"] = dk(lever)
printed["Trim wheel"] = dk(wheel)
for n, b in caps.items():
    printed[n] = dk(b)

# ---------------------------------------------------------------- travel cover (prints roof-down, no supports)
g_ = 2 * (CV_C + CV_T)
cover = common(rbox(0, 0, W + g_, D + g_, R + CV_C + CV_T, 0, 110), halfspace(-CV_SL, CV_IN + CV_ROOF))
cover = cut(cover, [common(rbox(0, 0, W + 2 * CV_C, D + 2 * CV_C, R + CV_C, -5, 120), halfspace(-60, CV_IN))])
RIBS = [(sx * (W / 2 + 0.3 - 1.4), y, 3.4, 2.4) for sx in (-1, 1) for y in (-34, 34)] + [(x, sy * (D / 2 + 0.3 - 1.4), 2.4, 3.4) for x in (-60, 60) for sy in (-1, 1)]
cover = union([cover] + [common(rbox(x, y, a, b, 0.6, 0, 110), halfspace(0.05, CV_IN + 0.4)) for x, y, a, b in RIBS])
cover = union([cover, ridge(-1, 0.35, 0.3, 12), ridge(1, 0.35, 0.3, 12)])
# clips for the grip: it lies along u, in its two waists, so it cannot slide out sideways. Arms hang from the roof and print upwards
def grip_r(z):                  # outside radius of the grip at local height z
    q = rg.Intersect.Intersection.CurvePlane(gc, rg.Plane(P(0, 0, z), V.ZAxis), 0.001)
    return max(k.PointA.X for k in q)
GR_U0, GR_V, GR_W = -36.0, 30.0, 14.4       # local z of the grip + GR_U0 = u; axis position
AW, AT_, AR_, SNAP = 10.0, 1.8, 2.4, 0.3               # clip width, arm thickness, how much each arm must bend
WAIST = [min([z_ / 4.0 for z_ in range(a * 4, b * 4)], key=grip_r) for a, b in ((30, 38), (52, 64))]
WAIST[0] = max(WAIST[0], 32.0)      # the 10 wide clip stays on the grip, which starts at 26
clips = []
for z_ in WAIST:
    rr = max(grip_r(z_ - AW / 2), grip_r(z_), grip_r(z_ + AW / 2), *[grip_r(z_ + AW * k_ / 10.0) for k_ in range(-4, 5)]) + 0.15
    d_lip = math.sqrt(rr ** 2 - (rr - 0.15 - SNAP) ** 2)          # depth below the axis where the lip closes
    u_ = z_ + GR_U0
    for s_ in (-1, 1):
        y = lambda a: GR_V + s_ * a
        pr_ = [(rr - 1.5, CV_IN + 0.4), (rr - 1.5, CV_IN), (rr, CV_IN - 1.5), (rr, GR_W)] + [(rr * math.cos(t_), GR_W - rr * math.sin(t_)) for t_ in [math.asin(d_lip / rr) * k / 6.0 for k in range(1, 7)]] + \
              [(rr - 0.15 - SNAP, GR_W - d_lip - 0.6), (rr + 0.9, GR_W - d_lip - 2.6), (rr + AT_, GR_W - d_lip - 2.6), (rr + AR_, CV_IN - 2.2), (rr + AR_ + 2.2, CV_IN), (rr + AR_ + 2.2, CV_IN + 0.4)]
        pl_ = rg.PolylineCurve([P(u_ - AW / 2, y(a), w) for a, w in pr_ + [pr_[0]]])
        clips.append(dk(fixdir(rg.Surface.CreateExtrusion(pl_, V(AW, 0, 0)).ToBrep().CapPlanarHoles(TOL))))
    clips.append(dk(box(u_ - AW / 2, u_ + AW / 2, GR_V - 3, GR_V + 3, GR_W + rr, CV_IN + 0.4)))      # stop above it
    print("clip at local %.2f: inside radius %.2f, lip %.1f below the axis, lowest %.1f above the deck" % (z_, rr, d_lip, GR_W - d_lip - 2.6))
cover = union([cover] + clips)
# USB cable (about 50 cm): the plugs lie flat under the roof, metal ends in the sockets; the cable goes 3 times round the drum
A_V, A_W, M_V, M_W = 17.0, CV_IN - 4.5, 10.0, CV_IN - 4.3        # axis of the USB-A plug and of the mini-USB plug
DR_U, DR_V, DR_R, DR_W = 19.0, -10.0, 18.0, 8.0                   # drum: middle, outer radius, lower end
def socket(u0, u1, v, w, half_v, drop, a, b_, s_):               # block with a pocket a x b_ (0.3 more than the plug), open at u0 (s_ = 1) or u1 (s_ = -1); the mouth is 0.4 wider all round for 0.8
    m0, m1 = (u0 - 1, u1 - 1.4) if s_ > 0 else (u0 + 1.4, u1 + 1)
    l0, l1 = (u0 - 1, u0 + 0.8) if s_ > 0 else (u1 - 0.8, u1 + 1)
    return dk(cut(box(u0, u1, v - half_v, v + half_v, w - drop, CV_IN + 0.4), [box(m0, m1, v - a / 2, v + a / 2, w - b_ / 2, w + b_ / 2), box(l0, l1, v - a / 2 - 0.4, v + a / 2 + 0.4, w - b_ / 2 - 0.4, w + b_ / 2 + 0.4)]))
def turn(prof, a0, a1):
    c = rg.PolylineCurve([P(DR_U + r_, DR_V, w_) for r_, w_ in prof + [prof[0]]])
    b = rg.RevSurface.Create(c, rg.Line(P(DR_U, DR_V, 0), P(DR_U, DR_V, 1)), math.radians(a0), math.radians(a1)).ToBrep()
    return dk(fixdir(b if a1 - a0 >= 360 else b.CapPlanarHoles(TOL)))
cover = union([cover, socket(76.0, 89.0, A_V, A_W, 8.2, 4.4, 12.3, 4.8, 1), socket(-47.0, -38.5, M_V, M_W, 5.6, 3.7, 7.1, 3.4, -1),
               turn([(DR_R - 1.8, CV_IN + 0.4), (DR_R, CV_IN + 0.4), (DR_R, DR_W), (DR_R - 1.8, DR_W)], 0, 360)]
              + [turn([(DR_R - 1.0, DR_W + 6.155), (DR_R + 4.4, DR_W + 1.0), (DR_R + 4.4, DR_W + 0.2), (DR_R - 1.0, DR_W + 0.2)], a - 22, a + 22) for a in (180, 270, 0)])
for b in text("LAUNCH BOX COVER", 0, 0, CV_IN + CV_ROOF):
    cover = cut(cover, [dk(b)])
printed["Cover"] = cover

# ---------------------------------------------------------------- bought parts, for checking
e = 0.05
parts = {}
def part(name, *bs):
    for i, b in enumerate(bs):
        parts["%s%s*" % (name, "" if len(bs) == 1 else " %d" % (i + 1))] = dk(b)


part("Joystick board", cut(box(su + JOY_DU - 13, su + JOY_DU + 13, sv + JOY_DV - 16.5, sv + JOY_DV + 17.5, JOY_W + e, JOY_W + 1.5), [cyl(u, v, 1.6, -40, 0) for u, v in JOY_P]))
part("Joystick body", box(su - 8.7, su + 8.7, sv - 8.9, sv + 8.9, JOY_W + 1.6, GIMBAL + JOY_BODY),
     box(su - 5, su + 5, sv - 12.4, sv - 9, JOY_W + 1.6, GIMBAL + 4.5), box(su + 8.8, su + 13.2, sv - 5, sv + 5, JOY_W + 1.6, GIMBAL + 4.5),
     box(su - 14.4, su - 8.8, sv - 4, sv + 4, JOY_W + 1.6, GIMBAL - 0.7))
part("Joystick pin", common(cyl(su, sv, 1.75, GIMBAL + JOY_BODY + 0.1, GIMBAL + JOY_PIN), box(su - 1.35, su + 1.35, sv - 5, sv + 5, -40, 40)))
part("Joystick plugs", box(su + JOY_DU - 6.6, su + JOY_DU + 6.6, sv + JOY_DV + 17.8, sv + JOY_DV + 32, GIMBAL - 3.8, GIMBAL - 1.2))
LCD_S = LCD_W - SPACER
part("LCD spacer", *[cut(cyl(u, v, 2.5, LCD_S + 0.01, LCD_W - 0.01), [cyl(u, v, 1.65, -40, 0)]) for u, v in LCD_P])
part("LCD", box(lu - 35.7, lu + 35.7, lv - 12.9, lv + 11.7, LCD_S + 0.1, LCD_S + 6.5),
     cut(box(lu - 40, lu + 40, lv - 18, lv + 18, LCD_S - 1.6, LCD_S - e), [cyl(u, v, 1.6, -40, 0) for u, v in LCD_P]))
part("LCD plugs", box(lu - 33.5, lu + 7.2, lv + 14.5, lv + 17.1, LCD_S - 18.2, LCD_S - 1.7))
def level(name, *bs):
    for i, b in enumerate(bs):
        parts["%s %d*" % (name, i + 1)] = b
level("Nano", box(NANO_U - 9, NANO_U + 9, N0, N_END, N_TOP - 1.6, N_TOP), box(NANO_U - 3.9, NANO_U + 3.9, N_END - 7.5, N_END + 1.4, N_TOP + e, N_TOP + 4),
      box(NANO_U - 6, NANO_U + 6, N0 + 4, N_END - 9, N_TOP + e, N_TOP + 2.5))
level("Nano solder", *[rg.Cone(rg.Plane(P(NANO_U + a * 7.62, (N0 + N_END) / 2 + (k - 7) * 2.54, N_TOP + 1.2), -V.ZAxis), 1.15, 1.0).ToBrep(True) for a in (-1, 1) for k in range(15)])
level("Nano plugs", *[box(NANO_U + a * 7.62 - 1.3, NANO_U + a * 7.62 + 1.3, N0 + 2.5, N_END - 2.5, N_TOP - 18.2, N_TOP - 1.7) for a in (-1, 1)])
part("Rudder pot", cyl(ru, rv, POT_R, FACE_R - POT_T, FACE_R - e), cyl(ru, rv, 3.45, FACE_R, FACE_R + POT_BUSH), cyl(ru, rv, 2.95, FACE_R + POT_BUSH + e, FACE_R + POT_TIP),
     box(ru - 7.5, ru + 7.5, rv - 17, rv - 8.6, FACE_R - 3.4, FACE_R - 1.6), box(ru - LUG[2], ru - LUG[1], rv - LUG[0] / 2, rv + LUG[0] / 2, FACE_R, FACE_R + LUG[3]))
part("Airbrake pot", ucyl(FACE_B - POT_T, FACE_B - e, bv, PIV, POT_R), ucyl(FACE_B, FACE_B + POT_BUSH, bv, PIV, 3.45),
     ucyl(FACE_B + POT_BUSH + e, FACE_B + POT_TIP, bv, PIV, 2.95), box(FACE_B - 3.4, FACE_B - 1.6, bv - 17, bv - 8.6, PIV - 7.5, PIV + 7.5),
     box(FACE_B, FACE_B + LUG[3], bv - LUG[0] / 2, bv + LUG[0] / 2, PIV + LUG[1], PIV + LUG[2]))
_tp = [ucyl(FACE_T + e, FACE_T + POT_T, tv, TRIM_W, POT_R), ucyl(FACE_T - POT_BUSH, FACE_T, tv, TRIM_W, 3.45), ucyl(FACE_T - POT_TIP, FACE_T - POT_BUSH - e, tv, TRIM_W, 2.95),
       box(FACE_T + 1.6, FACE_T + 3.4, tv + 8.6, tv + 17, TRIM_W - 7.5, TRIM_W + 7.5), box(FACE_T - LUG[3], FACE_T, tv - LUG[0] / 2, tv + LUG[0] / 2, TRIM_W + LUG[1], TRIM_W + LUG[2]),
       box(FACE_T + 1.2, FACE_T + 3.8, tv + 10, tv + 24, TRIM_W - 6.4, TRIM_W + 6.4)]       # the last one: 5 way plug on the legs
for _b in _tp: _b.Transform(TROT)
part("Trim pot", *_tp)
for n, u, v in BUTTONS:
    part("Button " + n, box(u - 6, u + 6, v - 6, v + 6, -T - 3.3, -T - e), cyl(u, v, 3.5, -T, -T + 0.9),
         box(u - 1.95, u + 1.95, v - 1.95, v + 1.95, -T + 1.0, POST_TOP - e))
stored.Rotate(math.radians(40), V.ZAxis, P(0, 0, 0))
stored.Transform(rg.Transform.PlaneToPlane(rg.Plane.WorldXY, rg.Plane(P(GR_U0, GR_V, GR_W), V.YAxis, V.ZAxis)))
part("Stored grip", stored)
# the cable as stored (sizes assumed, not measured: USB-A body 15.8 x 8.4 x 31, mini 10.4 x 7.8 x 22, cable 3.6)
_pts = [P(36.9, A_V, A_W), P(31, A_V - 1.6, A_W + 1.2)] + [P(DR_U + (DR_R + 2) * math.cos(math.radians(90 + 15 * k)), DR_V + (DR_R + 2) * math.sin(math.radians(90 + 15 * k)), 23.15 - 3.61 * k / 24.0) for k in range(1, 73)] + [P(5, M_V + 0.6, M_W - 6.5), P(-3, M_V, M_W - 1.5), P(-7.9, M_V, M_W)]
_c = rg.Curve.CreateInterpolatedCurve(_pts, 3); print("cable between the plugs %.0f mm" % _c.GetLength())
for n_, b_ in (("USB lead 1", box(75.3, 87.2, A_V - 6, A_V + 6, A_W - 2.25, A_W + 2.25)), ("USB lead 2", box(45, 75.2, A_V - 7.9, A_V + 7.9, A_W - 4.2, A_W + 4.2)), ("USB lead 3", box(37, 44.9, A_V - 3.5, A_V + 3.5, A_W - 3.3, A_W + 3.3)),
               ("USB lead 4", box(-45.3, -38.2, M_V - 3.4, M_V + 3.4, M_W - 1.5, M_W + 1.5)), ("USB lead 5", box(-38.1, -16, M_V - 5.2, M_V + 5.2, M_W - 3.9, M_W + 3.9)), ("USB lead 6", box(-15.9, -8, M_V - 3, M_V + 3, M_W - 3, M_W + 3)),
               ("USB lead 7", rg.Brep.CreatePipe(_c, 1.8, False, rg.PipeCapMode.Flat, True, TOL, 0.1)[0])):
    part(n_, b_)
def m3(x, y, z, up, r_=1.4, n_=10, k_=2.8):        # M3x10 countersunk: z = top of the head, up = direction of the tip
    b = rg.Cylinder(rg.Circle(rg.Plane(P(0, 0, 0), V.ZAxis), r_), n_).ToBrep(True, True)
    h_ = rg.Cone(rg.Plane(P(0, 0, k_), -V.ZAxis), k_, k_).ToBrep(True)
    q = union([b, h_])
    if up < 0:
        q.Transform(rg.Transform.Rotation(math.pi, V.XAxis, P(0, 0, 0)))
    q.Translate(x, y, z)
    return q
for i, (x, y) in enumerate(CORNERS):
    parts["Base screw %d*" % (i + 1)] = m3(x, y, 1.45, 1, 1.0, 16, 2.4)      # self-threading, core only
HEAD = 1.35                      # the head sinks only a little into a 3.2 hole
part("LCD screw", *[m3(u, v, LCD_S - 1.6 - HEAD, 1) for u, v in LCD_P])
part("Joystick screw", *[m3(u, v, JOY_W + 1.5 + HEAD, -1) for u, v in JOY_P])

# ---------------------------------------------------------------- document
COL = {"black": (32, 33, 36), "white": (238, 238, 234), "bought": (90, 140, 190), "lcd": (45, 70, 190), "cover": (225, 225, 220)}
es = Rhino.DocObjects.ObjectEnumeratorSettings()
es.HiddenObjects = es.LockedObjects = True       # a plain loop over doc.Objects skips hidden parts and leaves them in the file
for o in list(doc.Objects.GetObjectList(es)):
    doc.Objects.Show(o.Id, True); doc.Objects.Delete(o.Id, True)
lay = {}
for n, c in COL.items():
    i = doc.Layers.FindByFullPath(n, -1)
    if i < 0:
        l = Rhino.DocObjects.Layer()
        l.Name = n
        i = doc.Layers.Add(l)
    doc.Layers[i].Color = Color.FromArgb(*c)
    m = Rhino.DocObjects.Material()
    m.Name, m.DiffuseColor = n, Color.FromArgb(*c)
    doc.Layers[i].RenderMaterialIndex = doc.Materials.Add(m)
    lay[n] = i
ids = {}
for d_, kind in ((printed, None), (parts, "bought")):
    for n, b in d_.items():
        if not (b.IsValid and b.IsSolid):
            raise Exception("bad solid: " + n)
        a = Rhino.DocObjects.ObjectAttributes()
        a.Name, a.WireDensity = n, -1
        a.LayerIndex = lay["lcd" if n == "LCD 1*" else kind or ("cover" if n == "Cover" else "black" if n in ("Shell", "Base") else "white")]
        ids[n] = doc.Objects.AddBrep(b, a)
print("printed parts", len(printed), "bought solids", len(parts))
for n, b in printed.items():
    bb = b.GetBoundingBox(True)
    print("  %-15s %.1f cm3" % (n, b.GetVolume() / 1000.0))


# ---------------------------------------------------------------- checks
def hit(a, b):
    ok, c, q = rg.Intersect.Intersection.BrepBrep(a, b, TOL)
    if ok and (len(c) or len(q)):
        where = (c[0].PointAtStart if len(c) else q[0])
        r = rg.Brep.CreateBooleanIntersection(a, b, TOL)
        vol = sum(abs(x.GetVolume()) for x in r) if r else 0.0
        if vol < 0.01:
            print("   touch at %.1f %.1f %.1f, %d curves, longest %.2f" % (where.X, where.Y, where.Z, len(c), max([k.GetLength() for k in c] + [0])))
        return max(vol, 0.001)
    return 0.0


allp = dict(printed)
allp.update(parts)
names = list(allp)
bad = 0
for i in range(len(names)):
    for j in range(i + 1, len(names)):
        a, b = names[i], names[j]
        if "Stick grip" in (a, b) and "Cover" in (a, b):
            continue                    # the grip is off when the cover is on
        if a.endswith("*") and b.endswith("*"):
            if a.rstrip("0123456789 *") == b.rstrip("0123456789 *"):
                continue
        bbx = rg.BoundingBox.Intersection(allp[a].GetBoundingBox(True), allp[b].GetBoundingBox(True))
        if not bbx.IsValid:
            continue
        vol = hit(allp[a], allp[b])
        if vol:
            bad += 1
            print("CLASH %s / %s  %.2f mm3" % (a, b, vol))
print("static clashes:", bad)


def dkp(u, v, w):
    q = P(u, v, w); q.Transform(DK); return q


def dkv(a):
    q = V(*a); q.Transform(DK); return q


def sweep(movers, moves, ignore):
    n = 0
    for lab, X in moves:
        for m in movers:
            g = allp[m].DuplicateBrep(); g.Transform(X)
            for o in names:
                if o in movers or any(o.startswith(k) for k in ignore):
                    continue
                if not rg.BoundingBox.Intersection(g.GetBoundingBox(True), allp[o].GetBoundingBox(True)).IsValid:
                    continue
                vol = hit(g, allp[o])
                if vol:
                    n += 1
                    print("TRAVEL %s at %s / %s  %.2f mm3" % (m, lab, o, vol))
    return n


rot = lambda a, ax, pt: rg.Transform.Rotation(math.radians(a), dkv(ax), dkp(*pt))
n1 = sweep(["Rudder rocker", "Centring peg"], [(a, rot(a, (0, 0, 1), (ru, rv, 0))) for a in (-20, -10, 10, 20)], ("Rudder pot",))
n2 = sweep(["Airbrake lever"], [(a, rot(a, (1, 0, 0), (bu, bv, PIV))) for a in (16, 32, 48, 64)], ("Airbrake pot",))
n3 = sweep(["Stick hub", "Stick grip"], [((a, d), rot(a, (math.cos(math.radians(d)), math.sin(math.radians(d)), 0), (su, sv, GIMBAL)))
                       for a in (12, 25) for d in range(0, 360, 45)], ("Joystick pin", "Cover", "Stored grip", "USB lead"))
n4 = sweep(["Trim wheel"], [(a, rot(a, (1, 0, 0), (tu, tv, TRIM_W))) for a in (4, 8, 12)], ("Trim pot",))
print("travel clashes: rudder %d, airbrake %d, stick %d, trim %d" % (n1, n2, n3, n4))
# the parts that go in from outside, straight out along the deck normal
n5 = 0
for m, step in (("Airbrake lever", [6, 12, 18, 24, 30]), ("Stick hub", [4, 8, 14, 20]), ("Centring peg", [6, 12, 20]), ("Rudder rocker", [6, 12, 20])):
    g = allp[m].DuplicateBrep()
    if m == "Airbrake lever":
        g.Transform(rot(32, (1, 0, 0), (bu, bv, PIV)))
    for k in step:
        h = g.DuplicateBrep(); h.Translate(dkv((0, 0, k)))
        for o in ("Shell", "Base"):
            vol = hit(h, allp[o])
            if vol > 0.01:
                n5 += 1
                print("REMOVE %s +%d / %s %.2f mm3" % (m, k, o, vol))
print("removal clashes:", n5)
n6 = 0
for a in range(0, 65, 8):           # any lever position under the cover
    h = allp["Airbrake lever"].DuplicateBrep(); h.Transform(rot(a, (1, 0, 0), (bu, bv, PIV)))
    n6 += hit(h, cover) > 0.01
for a in range(0, 65, 8):
    h = allp["Airbrake lever"].DuplicateBrep(); h.Transform(rot(a, (1, 0, 0), (bu, bv, PIV))); n6 += hit(h, allp["Stored grip*"]) > 0.01
for a in (-25, 25):
    h = allp["Rudder rocker"].DuplicateBrep(); h.Transform(rot(a, (0, 0, 1), (ru, rv, 0))); n6 += hit(h, cover) > 0.01
n7 = 0                          # closing the box: the base comes up from below
for k in (1, 3, 6, 10, 15, 20, 26):
    h = base.DuplicateBrep(); h.Translate(0, 0, -k)
    for o in names:
        if o in ("Base",) or o.startswith(("Base screw", "Joystick", "Stick")):
            continue
        vol = hit(h, allp[o])
        if vol > 0.01:
            n7 += 1; print("CLOSING base -%d / %s %.2f mm3" % (k, o, vol))
print("closing clashes:", n7)
PORT = N_END + 1.4              # face of the port on the Nano
for a_, b_ in ((10.0, 7.5), (10.6, 8.1), (10.8, 8.2)):      # plug body, pushed in until it is 0.1 from the port
    for du, dw in ((0, 0), (0.2, 0), (-0.2, 0), (0, 0.2), (0, -0.2)):
        pb = rbox(0, 0, a_, b_, 1.0, 0, 25)
        pb.Transform(rg.Transform.PlaneToPlane(rg.Plane.WorldXY, rg.Plane(P(NANO_U + du, PORT + 0.1, USB_Z + dw), -V.XAxis, V.ZAxis)))
        v1 = [(n_, round(hit(pb, allp[n_]), 2)) for n_ in ("Shell", "Nano 1*", "Nano 2*", "Base") if hit(pb, allp[n_]) > 0.01]
        if v1 or (du, dw) == (0, 0):
            print("USB plug body %.1f x %.1f at the port, shifted %.1f/%.1f: %s" % (a_, b_, du, dw, v1 or "clear"))
for a, d in [(a, d) for a in (12, 25) for d in range(0, 360, 45)]:
    h = allp["Stick hub"].DuplicateBrep(); h.Transform(rot(a, (math.cos(math.radians(d)), math.sin(math.radians(d)), 0), (su, sv, GIMBAL)))
    for o in ["Cover"] + [q for q in names if q.startswith("USB lead")]: n6 += hit(h, allp[o]) > 0.01
for a in range(0, 65, 8):
    h = allp["Airbrake lever"].DuplicateBrep(); h.Transform(rot(a, (1, 0, 0), (bu, bv, PIV)))
    for o in [q for q in names if q.startswith("USB lead")]: n6 += hit(h, allp[o]) > 0.01
for a in (-25, -12, 12, 25):
    h = allp["Rudder rocker"].DuplicateBrep(); h.Transform(rot(a, (0, 0, 1), (ru, rv, 0)))
    for o in ["Cover"] + [q for q in names if q.startswith("USB lead")]: n6 += hit(h, allp[o]) > 0.01
print("cover, plugs and cable against lever, rocker and hub, any position:", n6)
n9 = 0                          # the cover goes on straight down, everything stored in it
for k in (1, 2, 4, 7, 11, 16, 22, 30):
    for m in ["Cover", "Stored grip*"] + [q for q in names if q.startswith("USB lead")]:
        h = allp[m].DuplicateBrep(); h.Translate(0, 0, k)
        for o in [q for q in names if q in printed and q not in ("Cover", "Stick grip", "Base")]:
            vol = hit(h, allp[o])
            if vol > 0.01 and not (m == "Cover" and o == "Shell" and vol < 3): n9 += 1; print("COVER ON +%d %s / %s %.2f mm3" % (k, m, o, vol))
print("clashes while the cover goes on:", n9)
bb = cover.GetBoundingBox(True); print("cover on: %.1f x %.1f, %.1f high" % (bb.Max.X - bb.Min.X, bb.Max.Y - bb.Min.Y, bb.Max.Z))
def gap(a, b):
    best = 1e9
    ms = rg.Mesh.CreateFromBrep(allp[a], rg.MeshingParameters.QualityRenderMesh)
    for m in ms:
        for v in m.Vertices:
            q = P(v); best = min(best, q.DistanceTo(allp[b].ClosestPoint(q)))
    return best
for a, b in (("Base", "Shell"), ("Rudder pot 2*", "Shell"), ("Airbrake pot 2*", "Shell"), ("Stick hub", "Shell"), ("Stick hub", "Cover"), ("Airbrake lever", "Shell"), ("Trim wheel", "Shell"), ("Trim wheel", "Base"), ("Trim wheel", "Button GEAR 1*"), ("Trim wheel", "Button REL 1*"), ("Trim pot 1*", "Shell"), ("Trim pot 1*", "Base"), ("Trim pot 2*", "Shell"), ("Trim pot 2*", "Base"), ("Trim pot 2*", "Trim wheel"), ("Trim pot 5*", "Shell"), ("Trim pot 6*", "LCD 2*"), ("Trim pot 6*", "Base"), ("Trim pot 1*", "Joystick board*"), ("LCD plugs*", "Trim wheel"),
             ("Rudder rocker", "Shell"), ("Centring peg", "Shell"), ("Nano 1*", "Shell"), ("Nano plugs 1*", "Base"), ("LCD plugs*", "Shell"), ("Cap PTT", "Shell"), ("Joystick board*", "Base"), ("LCD 1*", "Shell"), ("Cover", "Shell"), ("Cover", "Trim wheel"), ("Cover", "Cap GEAR"), ("Cover", "Stick hub"), ("Cover", "Rudder rocker"), ("USB lead 7*", "Cover"), ("USB lead 7*", "Airbrake lever"), ("Base", "LCD plugs*"), ("Base screw 5*", "Button VIEW 1*"), ("Stored grip*", "Shell"), ("Stored grip*", "Cover"), ("Stored grip*", "Airbrake lever"), ("Stored grip*", "Rudder rocker"), ("Stored grip*", "Stick hub")):
    print("gap %-16s %-6s %.2f" % (a, b, gap(a, b)))
axis = dkv((0, math.sin(slope), math.cos(slope)))
print("stick axis in the world: %.4f %.4f %.4f" % (axis.X, axis.Y, axis.Z), "| stick top above the table %.1f" % printed["Stick grip"].GetBoundingBox(True).Max.Z)
GEAR_LEGS = [("u %.1f v %.1f" % (17 + a * 2.5, vv), dk(box(17 + a * 2.5 - 1.3, 17 + a * 2.5 + 1.3, vv - 1.3, vv + 1.3, -20, -4.2))) for a in (-1, 1) for vv in (-9 + 7.5, -9 - 7.5, -27 + 7.5, -27 - 7.5)]
n8 = 0                          # wheel up into its slot first, then the pot from the side through the wall
for k in (0.5, 1, 2, 4, 6, 9, 12, 16, 20, 25):
    h = allp["Trim wheel"].DuplicateBrep(); h.Translate(dkv((0, 0, -k)))
    for o in [q for q in names if not q.startswith(("Trim", "Base", "Stick", "Joystick", "Cover", "Stored", "USB"))]:
        vol = hit(h, allp[o])
        if vol > 0.01: n8 += 1; print("ASSEMBLY wheel -%.1f / %s %.2f mm3" % (k, o, vol))
for k in (0.5, 1, 2, 4, 7, 10, 13, 16.5):
    for m in [q for q in names if q.startswith("Trim pot")]:
        h = allp[m].DuplicateBrep(); h.Translate(dkv((k, 0, 0)))
        for o in [q for q in names if not q.startswith(("Trim pot", "Base", "Stick", "Joystick", "Cover", "Stored", "USB"))]:
            vol = hit(h, allp[o])
            if vol > 0.01: n8 += 1; print("ASSEMBLY %s +%.1f / %s %.2f mm3" % (m, k, o, vol))
print("assembly touches:", n8)
for nm_ in GEAR_LEGS:
    print("   to the wheel %.2f, clash %.3f" % (min(P(q).DistanceTo(printed["Trim wheel"].ClosestPoint(P(q))) for q in nm_[1].GetBoundingBox(True).GetCorners()), hit(nm_[1], printed["Trim wheel"])))
    print("GEAR / REL leg plugs", nm_[0], "gap to the lid %.2f" % min(P(q).DistanceTo(shell.ClosestPoint(P(q))) for q in nm_[1].GetBoundingBox(True).GetCorners()), "clash %.3f" % hit(nm_[1], shell))
print("USB port face %.2f inside the outer wall face" % (D / 2 - PORT))
for nm in ("Nano 1*", "Nano 2*", "Nano 3*"):
    print("room above %-8s %.2f" % (nm, min(-T - (q - deck.Origin) * deck.ZAxis for q in allp[nm].GetBoundingBox(True).GetCorners())))
print("CHECK DONE")
doc.Views.Redraw()

# ---------------------------------------------------------------- stick with its real thread (mesh)
# Right hand, pitch 3, 12.0 over the crests, 45 degree flanks, 0.3 clearance all round. The shoulders meet, so the joint has no play when tight.
PITCH, R_MAX, R_MIN, CLR, NT = 3.0, 6.0, 4.9, 0.3, 144
SIZES = {2: ((4.1, 3.3), (4.5, 3.7))}
DEPTH, NARROW, RAMP, LEAD = 5.2, 0.0, 0.2, 0.15
def dshape(rnd, flats, z):
    r, h = rnd / 2, flats / 2
    y = (r * r - h * h) ** 0.5
    return rg.Curve.JoinCurves([rg.LineCurve(P(h, -y, z), P(h, y, z)), rg.ArcCurve(rg.Arc(P(h, y, z), P(0, r, z), P(-h, y, z))),
                                rg.LineCurve(P(-h, y, z), P(-h, -y, z)), rg.ArcCurve(rg.Arc(P(-h, -y, z), P(0, -r, z), P(h, -y, z)))], 0.001)[0]
def hole(size):                                                    # one solid from below the rim to the ceiling
    (nr, nf), (wr, wf) = SIZES[size]
    zt, z2 = RIM + DEPTH, RIM + DEPTH - NARROW
    secs = [(wr + 2 * LEAD, wf + 2 * LEAD, RIM - 0.5), (wr + 2 * LEAD, wf + 2 * LEAD, RIM), (wr, wf, RIM + 0.4), (wr, wf, z2 - RAMP), (nr, nf, zt)]
    b = rg.Brep.CreateFromLoft([dshape(*s) for s in secs], rg.Point3d.Unset, rg.Point3d.Unset, rg.LoftType.Straight, False)[0].CapPlanarHoles(0.01)
    return fixdir(b)

def thread(t, z):               # outside radius of the male thread
    a = (z / PITCH - t / (2 * math.pi)) % 1.0
    d = min(a, 1 - a) * PITCH   # distance along the axis from the middle of the crest
    return max(R_MIN, min(R_MAX, R_MAX - (d - 0.2)))
def revolve(rows, first, last):     # rows: list of functions t -> (r, z); first/last: axis points
    m = rg.Mesh()
    for f in rows:
        for k in range(NT):
            t = 2 * math.pi * k / NT; r, z = f(t); m.Vertices.Add(r * math.cos(t), r * math.sin(t), z)
    a, b = m.Vertices.Add(0, 0, first), m.Vertices.Add(0, 0, last)
    for i in range(len(rows) - 1):
        for k in range(NT):
            p, q = i * NT + k, i * NT + (k + 1) % NT
            m.Faces.AddFace(p, q, q + NT); m.Faces.AddFace(p, q + NT, p + NT)
    n = (len(rows) - 1) * NT
    for k in range(NT):
        m.Faces.AddFace(a, (k + 1) % NT, k); m.Faces.AddFace(b, n + k, n + (k + 1) % NT)
    m.UnifyNormals()
    if m.Volume() < 0:
        m.Flip(True, True, True)
    m.Normals.ComputeNormals()
    return m
def mesh_of(b):
    mp_ = rg.MeshingParameters(0.0)
    mp_.Tolerance, mp_.MaximumEdgeLength, mp_.RefineAngle, mp_.MinimumEdgeLength = 0.02, 0, 0.12, 0.01
    m = rg.Mesh()
    for q in rg.Mesh.CreateFromBrep(b, mp_):
        m.Append(q)
    m.Faces.ConvertQuadsToTriangles(); m.Vertices.CombineIdentical(True, True); m.HealNakedEdges(0.02); m.Vertices.CullUnused(); m.UnifyNormals()
    if m.Volume() < 0:
        m.Flip(True, True, True)
    return m

# ---- hub: stub cut off, pin hole, threaded stub
hub_b = hub_solid.DuplicateBrep()
topcut = box(-20, 20, -20, 20, SPLIT, 60); topcut.Transform(UPRIGHT)
hub_b = cut(hub_b, [topcut, hole(2)])
zs = [22.0 + 0.15 * i for i in range(int(round((TH_TOP - 22.0) / 0.15)) + 1)]
zs[-1] = TH_TOP
stub = revolve([lambda t, z=z: (R_MIN if z < SPLIT else min(thread(t, z), R_MIN - 0.3 + (TH_TOP - z)), z) for z in zs], 22.0, TH_TOP)
stub.Transform(UPRIGHT)
hub_m = mesh_of(hub_b)
u_ = rg.Mesh.CreateBooleanUnion([hub_m, stub])
hub10 = u_[0] if u_ and len(u_) == 1 and u_[0].IsClosed else None
if hub10 is None:
    print("NOTE union of the stub failed, pieces:", len(u_) if u_ else 0)

# ---- grip, standing on its own axis
g1_ = SPLIT + 0.05
prof = []
for i in range(1, 141):
    z = g1_ + 0.6 + (75.0 - g1_ - 0.6) * i / 140.0
    if z < 73.0:
        prof.append((grip_r(z), z))
zlast = prof[-1][1]
dom = gc.Domain
ok_, t0_ = gc.ClosestPoint(P(prof[-1][0], 0, zlast))
for i in range(1, 25):
    q = gc.PointAt(t0_ + (dom.T1 - t0_) * i / 24.0); prof.append((q.X, q.Z))
def socket(t, z):
    r = thread(t, z) + CLR
    return max(r, 6.4 - max(0.0, z - 27.0)) if z < 28.5 else r
zi = [g1_ + 0.15 * i for i in range(66)]          # up to 35.8
rows = [lambda t, z=z: (socket(t, z), z) for z in reversed(zi)] + [lambda t: (COL_R - 0.6, g1_), lambda t: (COL_R, g1_ + 0.6)] + [lambda t, r=r, z=z: (r, z) for r, z in prof]
grip10 = revolve(rows, zi[-1] + R_MAX + CLR, 75.0)
print("hub closed %s, grip closed %s, %.1f and %.1f cm3" % (hub10 is not None and hub10.IsClosed, grip10.IsClosed, (hub10.Volume() if hub10 else 0) / 1000, grip10.Volume() / 1000))

# ---- does it screw on and off? Turn the grip anticlockwise and let it climb
stub_up = revolve([lambda t, z=z: (R_MIN if z < SPLIT else min(thread(t, z), R_MIN - 0.3 + (TH_TOP - z)), z) for z in zs], 22.0, TH_TOP)
def overlap(turn, lift):
    q = grip10.DuplicateMesh(); q.Rotate(turn, V.ZAxis, P(0, 0, 0)); q.Translate(0, 0, lift)
    r = rg.Mesh.CreateBooleanIntersection([q], [stub_up])
    return sum(abs(x.Volume()) for x in r) if r else 0.0
print("overlap while unscrewing, every quarter turn:", ["%.2f" % overlap(math.pi / 2 * k, PITCH * k / 4.0) for k in range(0, 13)])
print("pulled straight up 1.0 without turning (must overlap): %.1f mm3; wrong way round: %.1f mm3" % (overlap(0, 1.0), overlap(-math.pi / 2, PITCH / 4)))

# ---------------------------------------------------------------- files, every part as it lies on the bed
def spin(deg, ax):
    return rg.Transform.Rotation(math.radians(deg), ax, P(0, 0, 0))
inv = DK.TryGetInverse()[1]; untilt = TILT.TryGetInverse()[1]; flip = spin(180, V.XAxis) * inv; ID = rg.Transform.Identity
def ring(t): return cut(cyl(0, 0, 2.5, 0, t), [cyl(0, 0, 1.65, -1, 2)])
def fill(name, u, v, w):         # the logo as solids that fill the engraving, for a second colour
    out = []
    for q in LETTERS[name]:
        c = rg.PolylineCurve([P(u + x, v + y, w - LOGO_DEEP) for x, y in q["out"] + q["out"][:1]])
        out.append(dk(fixdir(rg.Surface.CreateExtrusion(c, V(0, 0, LOGO_DEEP)).ToBrep().CapPlanarHoles(TOL))))
    return out
FILES = {"lid": ([shell], flip), "lid_logo": (fill("LAUNCH BOX", *LABELS[0][1:3], 0.0), flip), "base": ([base], ID), "cover": ([cover], flip), "cover_logo": (fill("LAUNCH BOX COVER", 0, 0, CV_IN + CV_ROOF), flip),
         "rudder_rocker": ([printed["Rudder rocker"]], inv), "centring_peg": ([printed["Centring peg"]], spin(-90, V.YAxis) * inv), "airbrake_lever": ([printed["Airbrake lever"]], spin(-90, V.YAxis) * untilt * inv),
         "trim_wheel": ([printed["Trim wheel"]], spin(90, V.YAxis) * inv), "button_cap": ([printed["Cap PTT"]], flip),
         "lcd_spacer_0.4": ([ring(0.4)], ID), "lcd_spacer_0.6": ([ring(0.6)], ID), "lcd_spacer_0.8": ([ring(0.8)], ID), "stick_hub": (hub10, None), "stick_grip": (grip10, None)}
def meshes(bs, X, simple=True):
    m = rg.Mesh(); mp = rg.MeshingParameters(0.0); mp.SimplePlanes = simple; mp.Tolerance, mp.MaximumEdgeLength, mp.RefineAngle, mp.MinimumEdgeLength = 0.02, 0, math.radians(8), 0.01
    for b in bs:
        b = b.DuplicateBrep(); b.Faces.SplitKinkyFaces(math.radians(1), True); k = rg.Mesh()       # without the split every corner of the logo is refined to 0.01
        for q in rg.Mesh.CreateFromBrep(b, mp): k.Append(q)
        k.Faces.ConvertQuadsToTriangles(); k.Vertices.CombineIdentical(True, True); k.HealNakedEdges(0.02); k.Vertices.CullUnused(); k.UnifyNormals()
        k.Transform(X)
        if k.Volume() < 0: k.Flip(True, True, True)
        if not k.IsClosed:
            if simple: return meshes(bs, X, False)
            raise Exception("open mesh")
        m.Append(k)
    return m
if WRITE:
    od = os.path.join(CAD_DIR, "..", "print", "stl"); os.makedirs(od, exist_ok=True); shift = {}
    for n, (b, X) in FILES.items():
        m = b.DuplicateMesh() if X is None else meshes(b, X)
        bb = m.GetBoundingBox(True); mate = n.replace("_logo", "")
        mv = shift[mate] if n != mate else V(-bb.Center.X, -bb.Center.Y, -bb.Min.Z)       # a logo moves with its part, so the two files line up
        shift[n] = mv; m.Translate(mv); m.Faces.ConvertQuadsToTriangles(); bb = m.GetBoundingBox(True)
        with open(os.path.join(od, n + ".stl"), "wb") as f:                                  # binary STL
            f.write(b"LAUNCH BOX".ljust(80, b" ")); f.write(struct.pack("<I", m.Faces.Count))
            for q in m.Faces:
                f.write(struct.pack("<3f", 0, 0, 0))
                for i in (q.A, q.B, q.C): f.write(struct.pack("<3f", m.Vertices[i].X, m.Vertices[i].Y, m.Vertices[i].Z))
                f.write(b"\0\0")
        print("%-16s %.1f x %.1f x %.1f, closed %s, %.2f cm3" % (n, bb.Max.X - bb.Min.X, bb.Max.Y - bb.Min.Y, bb.Max.Z, m.IsClosed, m.Volume() / 1000))
    d2 = Rhino.RhinoDoc.CreateHeadless(None); d2.ModelUnitSystem = Rhino.UnitSystem.Millimeters       # STEP: the assembly without the stored grip and cable
    for n, b in allp.items():
        if not n.startswith(("Stored", "USB lead")):
            a_ = Rhino.DocObjects.ObjectAttributes(); a_.Name = n.replace("*", " (bought)"); d2.Objects.AddBrep(b, a_)
    print("STEP written:", Rhino.FileIO.FileStp.Write(os.path.join(CAD_DIR, "launch_box.step"), d2, Rhino.FileIO.FileStpWriteOptions())); d2.Dispose()
print("DONE")
