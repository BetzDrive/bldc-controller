"""Sizes, helpers and the back end of the compact joint: drive board, plugs, Ethernet port, housing and board screws.

Shared by compact_joint.py (the whole joint) and probe_fixture.py (the programming probe on its back). Crew shows a CAD
script only the shared code in subfolders of cad/, so this cannot live in compact_joint.py. Frame: see there.
"""
import math
import Part
from FreeCAD import Vector as V
import mcad

# --- numbers to change ------------------------------------------------------
GAP_TOP = 2.4        # board top to housing floor (J1 is 2.0; the three 2.5 mm capacitors stand in the floor window)
FLOOR = 1.6          # housing floor, takes the M3 countersunk heads (1.65)
GAP_BACK = 2.3       # board back to cover (J2 is 2.1 tall, the Ethernet connector 1.75)
COVER = 1.0          # aluminium, takes the heat from the transistors
POCKET, TONGUE = .6, .45            # cover: closed pocket on the inside, and how far the core tube's tongue reaches into it
PCB_T = 1.6
R_OUT, R_IN = 17.25, 15.25          # housing = motor diameter, 0.25 mm around the board
TUBE_OD, TUBE_ID = 5.5, 5.0         # turns with the output
CORE_OD, CORE_ID = 4.5, 4.0         # stands still, holds the slip ring rotor
MAG = (9.0, 6.0, 2.0)               # diametric ring, OD ID L
MAG_Z = 0.45                        # ring mid-plane, level with the encoder die
HOLES = [(0, -12.8), (12.52, 2.66), (-8.56, 9.51)]   # H1 H2 H3
DOWEL = (12.61, -2.22)                               # H4, locating pin
SR_OD, SR_L, SR_BOSS, SR_BOSS_L = 7.9, 17.6, 3.0, 2.0    # Senring M079-12, sits inside the sun gear
# Gearbox. The ratio 1 + ring / sun must stay a whole number: the encoder sits on the output, and only then does one
# output angle always mean one electrical angle of the motor.
MOD, SUN, PLANET, RING, NPL = .4, 28, 28, 84, 4
GEAR_W, PLAY = 5.0, .04             # tooth width; play per mesh along the pitch line
BRG_GAP = 1.0                       # between the two output bearings; more makes the output stiffer and the joint longer
R_CASE = 19.0                       # outside of gear case, housing foot and cover: flush from end to end
M2_LOW, M2_TOP = (28, 145, 215, 325), (45, 135, 225, 315)       # radial screws, case to housing and case to bearing cap
YE = 14.75                          # inner end of the Ethernet receptacle P_T1, behind J2; its plug ends flush with the case
OB_T, OB_FLOOR = .8, .6             # output board, and the flange floor under it
GAP_LINK = .2                       # headers J3 and J4 (2.0 tall) to the output face, where the arm's enclosure bolts on
# ----------------------------------------------------------------------------
Z_MOT = GAP_TOP + FLOOR             # motor back face
Z_ROT = Z_MOT + 15.7                # rotor front face
Z_COV = -PCB_T - GAP_BACK           # cover inner face
Z_END = Z_COV - COVER
Z_LOW = 1.6                         # height of the four screws from case to housing
Z_C0 = -.8                          # gear case starts here, on the housing foot
Z_CB = MAG_Z - MAG[2] / 2           # back end of both tubes


def cyl(d, z0, z1, x=0, y=0): return Part.makeCylinder(d / 2, z1 - z0, V(x, y, z0))
def ring(od, i, z0, z1): return cyl(od, z0, z1).cut(cyl(i, z0 - 1, z1 + 1))
def box(x0, x1, y0, y1, z0, z1): return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))
def cone(d0, d1, z0, z1, x, y, n=24):     # n flats: a true cone needs 630 triangles
    a, b_ = [[V(x + d / 2 * math.cos(t), y + d / 2 * math.sin(t), z) for t in [2 * math.pi * k / n for k in range(n)] + [0]] for d, z in ((d0, z0), (d1, z1))]
    f = [a, b_] + [[a[k], a[k + 1], b_[k + 1], b_[k], a[k]] for k in range(n)]
    return Part.makeSolid(Part.makeShell([Part.Face(Part.makePolygon(q)) for q in f]))
def straight(d, x, y, z, length):         # straight wire along +y, 12 flats
    return Part.Face(Part.makePolygon([V(x + d / 2 * math.cos(t), y, z + d / 2 * math.sin(t)) for t in [math.pi * k / 6 for k in range(12)] + [0]])).extrude(V(0, length, 0))
def fuse(a, *b): return a.fuse(list(b)).removeSplitter()
def cut(a, *b): return a.cut(Part.makeCompound(list(b)))
def moved(sh, *v): sh = sh.copy(); sh.translate(V(*v)); return sh
def polar(r, deg): return r * math.cos(math.radians(deg)), r * math.sin(math.radians(deg))
def wire(d, pts, t0, t1, n=9, ref=V(1, 0, 0), sides=12, scale=True):
    p = [V(*q) for q in pts]
    if len(p) == 2: c = Part.BezierCurve(); c.setPoles([p[0], p[0] + V(*t0) / 3, p[1] - V(*t1) / 3, p[1]])
    else: c = Part.BSplineCurve(); c.interpolate(Points=p, InitialTangent=V(*t0), FinalTangent=V(*t1), Scale=scale)
    rings, e = [], ref  # flat-sided, few sections: a true sweep needs 60 times the triangles
    for k in range(n):
        u = c.FirstParameter + (c.LastParameter - c.FirstParameter) * k / (n - 1)
        t = V(*c.tangent(u)[0]); e = (e - t * t.dot(e)).normalize(); f = t.cross(e)
        rings.append(Part.makePolygon([c.value(u) + (e * math.cos(a) + f * math.sin(a)) * (d / 2) for a in [2 * math.pi * q / sides for q in range(sides)] + [0]]))
    return Part.makeLoft(rings, True, True)


parts = {}      # name -> (shape, colour, place); place only for shapes used more than once
def add(name, shape, colour, place=None): parts[name] = (shape, colour, place)
def at(r, deg, z, turn=0):
    a, h = math.radians(deg), math.radians(turn) / 2
    return r * math.cos(a), r * math.sin(a), z, math.cos(h), 0, 0, math.sin(h)

def plain(s):
    """Board part as a block along its own sides, unless it is far from a block. Keeps the viewer's mesh small, never too small for the collision check."""
    side = max((f for f in s.Faces if isinstance(f.Surface, Part.Plane) and abs(f.normalAt(0, 0).z) < .01), key=lambda f: f.Area, default=None)
    if side is None: return s
    n = side.normalAt(0, 0); a = math.degrees(math.atan2(n.y, n.x)); o, z = V(0, 0, 0), V(0, 0, 1)
    t = s.copy(); t.rotate(o, z, -a); q = t.BoundBox
    if s.Volume < .4 * q.XLength * q.YLength * q.ZLength: return s
    t = box(q.XMin, q.XMax, q.YMin, q.YMax, q.ZMin, q.ZMax); t.rotate(o, z, a)
    return t


# board, moved from KiCad page coordinates
b = mcad.step('../hardware/mech/compact_board.step'); b.translate(V(-150, 100, -1.595))
grp = {'pcb': [], 'connectors': [], 'encoder': [], 'components': []}
big = max(b.Solids, key=lambda s: s.Volume)
for s in b.Solids:
    if s.BoundBox.ZLength < .02: continue       # printing on the packages
    c = s.BoundBox.Center
    k = 'pcb' if s is big or s.isSame(big) else \
        'connectors' if abs(c.x) < 6.8 and c.y > 5.8 and s.BoundBox.ZLength < 2.2 else \
        'encoder' if math.hypot(c.x - 7.5, c.y) < 1.7 and c.z > 0 else 'components'
    grp[k].append(plain(s) if k == 'components' else s)
grp['components'].append(box(7.05, 10.55, 4.5, 9, 1.7, 2.0))         # U4 is 2.0 tall, its library model only 1.75
for k, col in (('pcb', '#1f6b45'), ('connectors', '#f1ead8'), ('encoder', '#e4572e'), ('components', '#3b3f46')):
    add('board_' + k, Part.makeCompound(grp[k]), col)

# plugs: 12.95 x 6.4 x 2.0, 2.1 mm past the header mouth
zt, zb = 0.05, -PCB_T - 2.05
plug_in = fuse(box(-5.8, 5.8, 8.55, 14.95, zt, zt + 1.95), box(-6.475, 6.475, 12.9, 14.95, zt + .4, zt + 1.6))
plug_out = fuse(box(-5.8, 5.8, 4.05, 10.45, zb, zb + 1.95), box(-6.475, 6.475, 4.05, 6.1, zb + .35, zb + 1.55))
add('plug_J1_input', plug_in, '#d9c79a'); add('plug_J2_output', plug_out, '#d9c79a')

# Ethernet port P_T1: Hirose DF52, 0.8 mm pitch, 1.75 mm tall (J1 and J2 are 2.0). Receptacle DF52-2S-0.8H(21) sits in a pocket of the housing,
# solder side toward the board, so that its plastic back lies on the metal cover. Plug DF52-2P-0.8C is on the cable. Outside sizes are from
# Hirose's catalogue page and KiCad's footprint, the inside and the plug's width are a stand-in: measure real parts before making housings.
def df52_receptacle(): return box(-1.9, 1.9, 0, 2.77, .02, 1.72).cut(box(-1.55, 1.55, .9, 3, .3, 1.5))
def df52_plug(): return box(-1.5, 1.5, .95, 4.1, .35, 1.45)         # wires at y = 4.1
ZS = Z_COV + 1.55                   # underside of the solder tails, the leads are soldered here
add('T1_receptacle', fuse(moved(df52_receptacle(), 0, YE, Z_COV), *[box(x - .1, x + .1, YE - .35, YE + .1, ZS, ZS + .17) for x in (-.4, .4)]), '#f1ead8')
add('plug_T1_input', moved(df52_plug(), 0, YE, Z_COV), '#d9c79a')

# housing: floor + wall + three posts + a wider foot that takes the cover screws, 1 part
posts = [cyl(3.5, 0, GAP_TOP + .1, x, y) for x, y in HOLES]
h = fuse(fuse(cyl(2 * R_OUT, Z_COV, Z_MOT), cyl(2 * R_CASE, Z_COV, Z_C0)).cut(cyl(2 * R_IN, Z_COV - 1, GAP_TOP)), *posts, cyl(2.4, .05, GAP_TOP + .1, *DOWEL), cyl(1.4, -1.2, .1, *DOWEL))      # last two: locating pin for the board
COV = [polar(17.15, a) for a in (30, 150, 270)]
M3 = [polar(10, a) for a in (0, 120)]              # the motor's third hole stays empty: capacitor C32 is right behind it
h = cut(h, cyl(11, 0, Z_MOT + 1), box(-15.1, -4.6, -6.25, 5.2, GAP_TOP - .01, Z_MOT + 1),      # window: phase pads and capacitors C30 to C32
        box(-7, 7, 12, 18, -.15, GAP_TOP + .01), box(-2, 2.6, 10.3, 18, GAP_TOP - .1, Z_MOT + 1),     # J1, with room to press its latch
        box(-2, 2, 12, YE + 2.82, Z_COV - 1, Z_COV + 1.8), box(-1.65, 1.65, 12, 20, Z_COV - 1, Z_COV + 1.65),       # Ethernet: pocket in the rim, narrower outside, so that unplugging cannot pull the receptacle out
        *[cyl(1.3, Z_COV - 1, Z_C0, x, y) for x, y in COV],
        cyl(2 * R_IN + 2, Z_COV - 1, GAP_TOP).common(box(-18, -12, -6.3, 6.3, Z_COV - 1, GAP_TOP)),     # pocket: phase copper is bare at the board edge
        *[cyl(1.3, -1, 3.5, x, y) for x, y in HOLES],
        *[Part.makeCylinder(.8, 6, V(*polar(14, a), Z_LOW), V(*polar(1, a), 0)) for a in M2_LOW],
        *[cyl(3.2, 2, 6, x, y) for x, y in M3], *[cone(5.8, 3.2, Z_MOT - 1.35, Z_MOT - .05, x, y) for x, y in M3], *[cyl(5.8, GAP_TOP - .1, Z_MOT - 1.34, x, y) for x, y in M3],
        *[cyl(5.6, Z_COV - 1, GAP_TOP, x, y) for x, y in M3])      # way in for the M3 heads, 5.5 wide: takes a slice off two posts and a 0.07 mm flat off the locating pin
assert len(h.Solids) == 1, 'housing falls apart'
add('housing', h, '#c9d3dc')
for i, (x, y) in enumerate(M3):
    add('screw_M3x4_%d' % i, fuse(cyl(5.5, Z_MOT - 1.65, Z_MOT - 1.3, x, y), cone(5.5, 3, Z_MOT - 1.31, Z_MOT - .01, x, y), cyl(2.45, Z_MOT - .1, Z_MOT + 2.3, x, y)), '#c79a3a')

for i, (x, y) in enumerate(HOLES):
    add('screw_M1.6x5_%d' % (i + 1), fuse(cyl(3.2, -PCB_T - 1.3, -PCB_T, x, y), cyl(1.28, -PCB_T - .1, -PCB_T + 5, x, y)), '#5a5f66')

# wires in the core tube
bundle = [(r * math.cos(a), r * math.sin(a)) for r, n, p in ((.42, 3, .5), (1.27, 9, .2)) for a in [2 * math.pi * k / n + p for k in range(n)]]
pair = sorted(bundle, key=lambda p: -p[0])[:2]          # two neighbours on the 3 o'clock side carry 100BASE-T1
# J2 leads, 30 AWG PTFE: x at the plug, place in the bundle, bend strength at the plug and in the tube. Found by search so that none touch.
J2_LEADS = ((-4.11, 8, 11, 11), (-3.39, 7, 10, 9), (-2.61, 9, 9, 10), (-1.89, 6, 9, 9), (-1.11, 1, 9, 9), (-.39, 5, 9, 9), (.39, 2, 9, 9), (1.11, 10, 6, 11), (2.25, 0, 9, 9), (3.75, 4, 8, 10))

# phase wires, 0.5 mm solid: motor pad, down, half-hole in the board edge, folded onto the back pad and soldered there
def rod(d, pts):
    out = []
    for a_, b_ in zip([V(*p) for p in pts], [V(*p) for p in pts[1:]]):
        t = (b_ - a_).normalize(); e = V(0, 1, 0).cross(t).normalize(); f = t.cross(e); a_, n = a_ - t * (d / 4), (b_ - a_).Length + d / 2
        out.append(Part.Face(Part.makePolygon([a_ + (e * math.cos(q) + f * math.sin(q)) * (d / 2) for q in [math.pi * k / 4 for k in range(8)] + [0]])).extrude(t * n))
    return out[0].fuse(out[1:])
def phase_wires():          # soldered in; A and C use the outer half-hole of their pair, away from R71 and R73
    out = {}
    for n, y, hx, hy, ex, ey in (('C', -3.5, -14.21, -4.81, -13.4, -4.7), ('B', .4, -14.99, .56, -14.0, .56), ('A', 3.5, -14.26, 4.65, -13.4, 4.55)):
        k = 15.08 / math.hypot(hx, hy); hx, hy = hx * k, hy * k
        out[n] = rod(.5, [(-13.9, y, Z_MOT + .4), (-13.9, y, 2.2), (hx, hy, .6), (hx, hy, -PCB_T - .3), (ex, ey, -PCB_T - .3)])
    return out
