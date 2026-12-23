"""Compact joint: CubeMars GL30 motor, 4:1 planetary gearbox, drive board, magnet tube and slip ring. Shown by Crew's M-CAD viewer.

The board comes from KiCad. After a board change, from the repo root:
  kicad-cli pcb export step --subst-models -f -o hardware/mech/compact_board.step hardware/compact/compact.kicad_pcb
hardware/mech/compact_stack.step is this assembly for other CAD programs (M-CAD tool export_step_bom makes a new one).

Frame: board centre is the origin, board top face is z = 0, +z points at the motor
and the output, +y is 12 o'clock (J1, J2 and the Ethernet connector), +x is 3 o'clock (encoder).
"""
import math
import FreeCAD as App, Part
from FreeCAD import Vector as V
import mcad
import mcad_gears as G

# --- numbers to change ------------------------------------------------------
GAP_TOP = 3.0        # board top to housing floor (tallest top part is 2.5)
FLOOR = 2.0          # housing floor, takes the M3 countersunk heads
GAP_BACK = 2.5       # board back to cover (J2 is 2.0 tall)
COVER = 1.5
PCB_T = 1.6
R_OUT, R_IN = 17.25, 15.25          # housing = motor diameter, 0.25 mm around the board
TUBE_OD, TUBE_ID = 5.5, 5.0         # turns with the output
CORE_OD, CORE_ID = 4.5, 4.0         # stands still, holds the slip ring rotor
MAG = (9.0, 6.0, 2.0)               # diametric ring, OD ID L
MAG_Z = 0.45                        # ring mid-plane, level with the encoder die
HOLES = [(0, -12.8), (12.52, 2.66), (-8.56, 9.51)]   # H1 H2 H3
DOWEL = (12.61, -2.22)
SR_OD, SR_L, SR_BOSS, SR_BOSS_L = 7.9, 17.6, 3.0, 2.0    # Senring M079-12, sits inside the sun gear
# Gearbox. The ratio 1 + ring / sun must stay a whole number: the encoder sits on the output, and only then does one
# output angle always mean one electrical angle of the motor.
MOD, SUN, PLANET, RING, NPL = .4, 28, 28, 84, 4
GEAR_W, PLAY = 5.0, .04             # tooth width; play per mesh along the pitch line
BRG_GAP = 1.0                       # between the two output bearings; more makes the output stiffer and the joint longer
R_CASE = 19.0                       # gear case outside, goes around the turning motor bell
M2_LOW, M2_TOP = (28, 145, 215, 325), (45, 135, 225, 315)       # radial screws, case to housing and case to bearing cap
XE, YE, ZE = 8.0, -1.0, 2.25        # Ethernet connector P_T1: centre x, set back from J1, underside
# ----------------------------------------------------------------------------
Z_MOT = GAP_TOP + FLOOR             # motor back face
Z_ROT = Z_MOT + 15.7                # rotor front face
Z_COV = -PCB_T - GAP_BACK           # cover inner face
Z_END = Z_COV - COVER
Z_CB = MAG_Z - MAG[2] / 2           # back end of both tubes


def cyl(d, z0, z1, x=0, y=0): return Part.makeCylinder(d / 2, z1 - z0, V(x, y, z0))
def ring(od, i, z0, z1): return cyl(od, z0, z1).cut(cyl(i, z0 - 1, z1 + 1))
def box(x0, x1, y0, y1, z0, z1): return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))
def cone(d0, d1, z0, z1, x, y):     # 24 flats: a true cone needs 630 triangles
    a, b_ = [[V(x + d / 2 * math.cos(t), y + d / 2 * math.sin(t), z) for t in [math.pi * k / 12 for k in range(24)] + [0]] for d, z in ((d0, z0), (d1, z1))]
    f = [a, b_] + [[a[k], a[k + 1], b_[k + 1], b_[k], a[k]] for k in range(24)]
    return Part.makeSolid(Part.makeShell([Part.Face(Part.makePolygon(q)) for q in f]))
def fuse(a, *b): return a.fuse(list(b)).removeSplitter()
def cut(a, *b): return a.cut(Part.makeCompound(list(b)))
def polar(r, deg): return r * math.cos(math.radians(deg)), r * math.sin(math.radians(deg))
def wire(d, pts, t0, t1, n=9, ref=V(1, 0, 0), sides=12):
    p = [V(*q) for q in pts]
    if len(p) == 2: c = Part.BezierCurve(); c.setPoles([p[0], p[0] + V(*t0) / 3, p[1] - V(*t1) / 3, p[1]])
    else: c = Part.BSplineCurve(); c.interpolate(Points=p, InitialTangent=V(*t0), FinalTangent=V(*t1))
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
for k, col in (('pcb', '#1f6b45'), ('connectors', '#f1ead8'), ('encoder', '#e4572e'), ('components', '#3b3f46')):
    add('board_' + k, Part.makeCompound(grp[k]), col)

# plugs: 12.95 x 6.4 x 2.0, 2.1 mm past the header mouth
zt, zb = 0.05, -PCB_T - 2.05
plug_in = fuse(box(-5.8, 5.8, 8.55, 14.95, zt, zt + 1.95), box(-6.475, 6.475, 12.9, 14.95, zt + .4, zt + 1.6))
plug_out = fuse(box(-5.8, 5.8, 4.05, 10.45, zb, zb + 1.95), box(-6.475, 6.475, 4.05, 6.1, zb + .35, zb + 1.55))
add('plug_J1_input', plug_in, '#d9c79a'); add('plug_J2_output', plug_out, '#d9c79a')

# motor: file axis is x, back face at -11.2; turned so the phase pads face the board's phase edge
m = mcad.step('../hardware/mech/vendor/cubemars_gl30_kv290.step')
m.transformShape(App.Matrix(0, 1, 0, 0, 0, 0, 1, 0, 1, 0, 0, Z_MOT + 11.2, 0, 0, 0, 1))
m.rotate(V(0, 0, 0), V(0, 0, 1), 90)
s = sorted(m.Solids, key=lambda s: -s.Volume)
bell = s[0].defeaturing([f for f in s[0].Faces if isinstance(f.Surface, Part.Toroid)]); bell.fix(.001, .001, .01)     # its fillets take a third of the mesh
bell = cut(bell, cone(9.14, 12.16, Z_ROT - 3.81, Z_ROT - 2.29, 0, 0))     # rounded edge of the centre hole, as a chamfer
add('motor_rotor', bell, '#9aa3ad'); add('motor_stator', Part.makeCompound(s[1:]), '#6d7681')

# Ethernet port P_T1: 2-pin Pico-Lock like J1, upside down on a 0.6 mm carrier board. The carrier drops into the housing floor from
# the motor side and the motor holds it there. Size = the 6-pin parts less four pitches of 1.5 mm.
ZP0, ZP1 = ZE + 2.0, ZE + 2.6       # carrier board
plug_t1 = fuse(box(XE - 2.8, XE + 2.8, 8.55 + YE, 14.95 + YE, ZE, ZE + 1.95), box(XE - 3.475, XE + 3.475, 12.9 + YE, 14.95 + YE, ZE + .35, ZE + 1.55))
add('T1_header', cut(box(XE - 3.375, XE + 3.375, 6.71 + YE, 12.81 + YE, ZE, ZP0), plug_t1), '#f1ead8'); add('plug_T1_input', plug_t1, '#d9c79a')
add('T1_carrier', box(XE - 4.3, XE + 4.3, 3.7, 11.65, ZP0, ZP1), '#1f6b45')
YT, ZT = -.35, -3.1                 # Ethernet pair under the board
# its way from the carrier: channel in the housing floor, groove down the outside of the housing, slot under the board
T1_WAY = [(9.6, 4.5, 3.93), (11.2, 4.5, 3.93), (12.6, 4.45, 4.1), (14.3, 3.7, 4.24), (15.6, 2.2, 4.22), (16.25, .7, 3.9), (16.4, -.2, 3.0), (16.4, YT, 1.5), (16.4, YT, -.2), (16.3, YT, -1.7), (15.6, YT, -2.7), (14.6, YT, ZT), (13.6, YT, ZT)]
def channel(w, pts, z0, z1):
    q = []
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        b_ = box(0, math.hypot(x1 - x0, y1 - y0), -w / 2, w / 2, z0, z1); b_.rotate(V(0, 0, 0), V(0, 0, 1), math.degrees(math.atan2(y1 - y0, x1 - x0))); b_.translate(V(x0, y0, 0)); q += [b_, cyl(w, z0, z1, x1, y1)]
    return q

# housing: floor + wall + three posts, 1 part
posts = [cyl(3.5, 0, GAP_TOP + .1, x, y) for x, y in HOLES]
h = fuse(cyl(2 * R_OUT, Z_COV, Z_MOT).cut(cyl(2 * R_IN, Z_COV - 1, GAP_TOP)), *posts, cyl(2.4, 0.05, GAP_TOP + .1, *DOWEL), cyl(1.4, -1.2, .1, *DOWEL),
         Part.makeCompound(channel(3.4, [(12, 4.5), (14.3, 3.7), (15.6, 2.2)], 2.2, GAP_TOP + .1)).common(cyl(2 * R_IN + 1, 0, 9)))     # rib: carries the wall across the wire channel
M3 = [polar(10, a) for a in (0, 120, 240)]
h = cut(h, cyl(11, 0, Z_MOT + 1), box(-15.1, -8.8, -5.2, 5.2, GAP_TOP - .01, Z_MOT + 1),
        box(-7, 7, 12, 18, -.15, 2.55),
        box(-2, 2.6, 10.3, 18, 2.5, Z_MOT + 1),      # room to press the J1 latch
        box(XE - 4.4, XE + 4.4, 3.6, 11.75, ZP0, Z_MOT + 1), box(XE - 3.6, XE + 3.6, 5.5, 18, 1.0, Z_MOT + 1),      # carrier pocket, P_T1 opening with room for its latch below
        # wire channel, then a slot through the wall, closed by the gear case outside and the back cover below
        *channel(1.8, [(9.2, 4.5)] + [q[:2] for q in T1_WAY[2:6]] + [(16.4, YT)], 3.4, Z_MOT + 1), box(14.9, 18, YT - .95, YT + 1.7, Z_COV - 1, Z_MOT + 1),
        cyl(2 * R_IN + 2, Z_COV - 1, GAP_TOP).common(box(-18, -12, -6.3, 6.3, Z_COV - 1, GAP_TOP)),     # pocket: phase copper is bare at the board edge
        *[cyl(1.3, -1, 4.2, x, y) for x, y in HOLES],
        *[Part.makeCylinder(.8, 6, V(*polar(14, a), 1.3), V(*polar(1, a), 0)) for a in M2_LOW], *[cyl(3.2, 2, 6, x, y) for x, y in M3], *[cone(6.2, 3.2, GAP_TOP - .01, GAP_TOP + 1.5, x, y) for x, y in M3])
assert len(h.Solids) == 1, 'housing falls apart'
add('housing', h, '#c9d3dc')
for i, (x, y) in enumerate(M3):
    add('screw_M3x4_%d' % i, fuse(cone(5.9, 3, GAP_TOP + .05, GAP_TOP + 1.5, x, y), cyl(2.45, GAP_TOP + 1.4, GAP_TOP + 4.05, x, y)), '#c79a3a')

# back cover with bosses, countersinks and a half-round key stub for the core tube.
# The tube stops above J2 so the plug has its 4.3 mm of travel; the stub fills that space afterwards.
c = fuse(cyl(2 * R_OUT, Z_END, Z_COV), *[cyl(3.5, Z_COV - .1, -PCB_T - .1, x, y) for x, y in HOLES])
c = cut(c, *[cyl(1.8, -20, 0, x, y) for x, y in HOLES],
        *[cone(3.4, 1.8, Z_END - .01, Z_END + .8, x, y) for x, y in HOLES])
stub = ring(CORE_OD, CORE_ID - .6, Z_COV - .1, Z_CB - .1).common(box(-3, 3, -3, -1.3, -9, 0))
key = ring(CORE_OD, CORE_ID, Z_CB - .3, Z_CB + 1.3).common(box(-.6, .6, -3, 0, -9, 9))
c = fuse(c, stub, key)
add('back_cover', c, '#8fb3d1')
for i, (x, y) in enumerate(HOLES):
    add('screw_M1.6x8_%d' % (i + 1), fuse(cone(3.0, 1.6, Z_END + .05, Z_END + .75, x, y), cyl(1.28, Z_END + .6, Z_END + 8, x, y)), '#5a5f66')

# output tube, glued to the back of the slip-ring body, which sits in the planet carrier. It goes in from the front;
# the magnet and its holder are glued on from the back afterwards.
z0, z1 = MAG_Z - MAG[2] / 2, MAG_Z + MAG[2] / 2
Z_SR = Z_ROT + 1.1                 # back face of the slip-ring body
add('output_tube', cut(fuse(cyl(TUBE_OD, Z_CB, Z_SR), cyl(SR_OD - .1, Z_SR - .8, Z_SR)), cyl(TUBE_ID, -5, 60)), '#e8a33d')
add('magnet_holder', cut(fuse(cyl(MAG[1] - .05, z0, z1 + .1), cyl(7.4, z1 + .02, Z_MOT - .6)), cyl(TUBE_OD + .02, -5, 60)), '#d98a2b')
half = [ring(MAG[0], MAG[1], z0, z1).common(box(*q, -9, 9, -9, 9)) for q in ((-9, 0), (0, 9))]
add('magnet_N', half[1], '#c0392b'); add('magnet_S', half[0], '#2f5fa8')

# --- gearbox: sun on the rotor, ring gear in the case, planet carrier is the output ---
sun_g, planet_g = (G.Gear(MOD, n, GEAR_W, backlash=PLAY) for n in (SUN, PLANET))
ring_g = G.Gear(MOD, RING, GEAR_W + 1, internal=True, backlash=PLAY, addendum=.9)
gears = G.Planetary(sun_g, planet_g, ring_g, NPL)
RATIO, ORBIT = gears.ratio, gears.centre
Z_SUN = Z_ROT + 2.0                 # sun flange top
Z_G0 = Z_SUN + .35; Z_G1 = Z_G0 + GEAR_W         # teeth
Z_CAR = Z_G1 + .35; Z_CAR1 = Z_CAR + 2.5        # carrier plate
Z_B0 = Z_CAR1 + .5; Z_B1 = Z_B0 + 8 + BRG_GAP   # two 6705 bearings
BORE = SR_OD + .7                   # sun, clear of the slip ring that turns inside it
M3r = [polar(10, a) for a in (0, 90, 180, 270)]
def gear(g, d):
    """Gear g with bore d (ring gear: outside d). Flanks have 4 flats each, 0.005 mm off the true curve: mcad.gear needs six times the triangles."""
    half = [p for kind, pts in g.outline() for p in (pts if kind == 'arc' else pts[::(len(pts) - 1) // 4])]
    lobe = [(q, -a) for q, a in reversed(half)] + half
    pts = [V(q * math.cos(a + t), q * math.sin(a + t), 0) for t in (2 * math.pi * k / g.teeth for k in range(g.teeth)) for q, a in lobe]
    pts = [p for p, q in zip(pts, pts[1:] + pts[:1]) if (p - q).Length > 1e-6]
    body = Part.Face(Part.makePolygon(pts + pts[:1])).extrude(V(0, 0, g.width))
    return cyl(d, 0, g.width).cut(body) if g.internal else body.cut(cyl(d, -1, g.width + 1))
def lift(sh, z): sh = sh.copy(); sh.translate(V(0, 0, z)); return sh
flange = cut(fuse(cyl(27, Z_ROT, Z_SUN), cyl(10, Z_SUN - .1, Z_G0)), cyl(BORE, 0, 60), *[cyl(3.2, Z_ROT - 1, Z_SUN + 1, x, y) for x, y in M3r], *[cone(3.2, 6.2, Z_SUN - 1.5, Z_SUN + .01, x, y) for x, y in M3r])
add('gear_sun', Part.makeCompound([flange, lift(gear(sun_g, BORE), Z_G0)]), '#e0b04a')
screw3 = fuse(cone(3, 5.9, -1.5, -.05, 0, 0), cyl(2.45, -4, -1.4))
for i, (x, y) in enumerate(M3r): add('screw_sun_M3x4_%d' % i, screw3, '#5a5f66', (x, y, Z_SUN))
wheel, race = gear(planet_g, 6.0), ring(6, 3, 0, GEAR_W)
pin = fuse(cyl(3, -.2, Z_CAR1 - Z_G0 - .1), cyl(4.4, GEAR_W, Z_CAR - Z_G0))
for i, (a, t) in enumerate(zip(gears.angles, gears.phases)):
    add('gear_planet_%d' % i, wheel, '#c98b3c', at(ORBIT, a, Z_G0, t)); add('planet_bearing_%d' % i, race, '#dfe3e8', at(ORBIT, a, Z_G0)); add('planet_pin_%d' % i, pin, '#5a5f66', at(ORBIT, a, Z_G0))
# case: one tube, open at both ends so that the teeth can be wire cut
Z_C0, Z_R0 = -.5, Z_G0 - .5
Z_LOW, Z_TOP = 1.3, Z_B0 - 1.5
def radial(d0, d1, r0, r1, a, z):      # cone or hole along a radius
    q = cyl(d0, r0, r1) if d0 == d1 else cone(d0, d1, r0, r1, 0, 0)
    q.Placement = App.Placement(V(0, 0, z), App.Rotation(V(0, 0, 1), V(*polar(1, a), 0))); return q
holes = [radial(2.1, 2.1, 14, 20, a, z) for q, z in ((M2_LOW, Z_LOW), (M2_TOP, Z_TOP)) for a in q] + [radial(2.1, 4.05, R_CASE - 1.25, R_CASE + .01, a, z) for q, z in ((M2_LOW, Z_LOW), (M2_TOP, Z_TOP)) for a in q]
low = cut(cyl(2 * R_CASE, Z_C0, Z_R0), cyl(2 * R_OUT + .1, -5, Z_MOT + .3), cyl(2 * R_OUT + .7, Z_MOT + .3, 60), box(-7.5, XE + 4.2, 12, 20, -1, 4.9), *holes[:4], *holes[8:12])
high = cut(cyl(2 * R_CASE, Z_R0 + ring_g.width, Z_B1), cyl(2 * R_OUT + .7, 0, 60), *holes[4:8], *holes[12:])
teeth = gear(ring_g, 2 * R_CASE); teeth.rotate(V(0, 0, 0), V(0, 0, 1), gears.ring_phase)
add('gear_case', Part.makeCompound([low, cut(lift(teeth, Z_R0), *holes[12:]), high]), '#aeb9c4')
# bearing cap: stands on the ring gear, a rib holds the outer rings of both bearings
Z_CAP = Z_R0 + ring_g.width + .1
cap = cut(cyl(2 * R_OUT + .65, Z_CAP, Z_B1), cyl(32, Z_CAP - 1, Z_B0 + 4), cyl(29, 0, 60), cyl(32, Z_B1 - 4, 60), *[radial(1.6, 1.6, 14, 20, a, Z_TOP) for a in M2_TOP])
add('bearing_cap', cap, '#8fb3d1')
brg = fuse(ring(32, 29.6, 0, 4), ring(27.4, 25, 0, 4), ring(29.7, 27.3, .8, 3.2))      # stand-in, 25 x 32 x 4
add('bearing_6705_in', brg, '#dfe3e8', (0, 0, Z_B0)); add('bearing_6705_out', brg, '#dfe3e8', (0, 0, Z_B1 - 4))
add('bearing_spacer', ring(27.6, 25, Z_B0 + 4, Z_B1 - 4), '#77808c')
M25 = [polar(9.5, a) for a in (45, 135, 225, 315)]
car = cut(fuse(cyl(30, Z_CAR, Z_CAR1), cyl(27, Z_CAR1 - .1, Z_B0), cyl(25, Z_B0 - .1, Z_B1 - .1)), cyl(SR_OD + .02, 0, 80),
          *[cyl(3, Z_CAR - 1, Z_CAR1, *polar(ORBIT, a)) for a in gears.angles], *[cyl(2.1, Z_B1 - 6, 60, x, y) for x, y in M25])
add('carrier', car, '#b9c4a7')
Z_F0 = Z_B1 + .4; Z_F1 = Z_F0 + 2.6
out = cut(fuse(cyl(27, Z_B1, Z_F0 + .1), cyl(34, Z_F0, Z_F1)), cyl(8.6, 0, 80), *[cyl(2.7, 0, 80, x, y) for x, y in M25], *[cone(2.7, 5.2, Z_F1 - 1.3, Z_F1 + .01, x, y) for x, y in M25],
          *[cyl(2.5, 0, 80, *polar(14.5, a)) for a in (0, 90, 180, 270)])
add('output_flange', out, '#b9c4a7')
screw25, screw2 = fuse(cone(2.5, 4.9, -1.25, -.05, 0, 0), cyl(2.05, -8, -1.2)), fuse(cone(2, 3.8, -1.2, -.05, 0, 0), cyl(1.55, -3, -1.1))
for i, (x, y) in enumerate(M25): add('screw_flange_M2.5x8_%d' % i, screw25, '#5a5f66', (x, y, Z_F1))
def outward(a, z):                  # turns +z of a screw to the outward radius
    x, y = polar(R_CASE, a); h, c = math.radians(a) / 2, math.sqrt(.5); return x, y, z, c * math.cos(h), -c * math.sin(h), c * math.cos(h), c * math.sin(h)
for n, q, z in (('low', M2_LOW, Z_LOW), ('cap', M2_TOP, Z_TOP)):
    for i, a in enumerate(q): add('screw_%s_M2x3_%d' % (n, i), screw2, '#5a5f66', outward(a, z))

# slip ring: body turns with the carrier, its short stub stands still in the end of the core tube
add('slipring_body', cut(cyl(SR_OD, Z_SR, Z_SR + SR_L), cyl(SR_BOSS + .3, Z_SR - 1, Z_SR + 15)), '#5b6675')
add('slipring_stub', ring(SR_BOSS, 2.6, Z_SR - SR_BOSS_L, Z_SR + 14.8), '#77808c')
Z_CE, Z_WT = Z_SR - .2, Z_SR - SR_BOSS_L - .1           # front end of the core tube; where the leads enter the stub
add('core_tube', cut(cyl(CORE_OD, Z_CB, Z_CE), cyl(CORE_ID, -20, 60), box(-.65, .65, -3, 0, Z_CB - 1, Z_CB + 1.4)), '#7fc8a9')
add('core_coupler', ring(CORE_ID - .02, SR_BOSS + .02, Z_SR - SR_BOSS_L, Z_CE), '#4f9c7c')

# wires: 2 x RS-485, 2+2 GND, 2+2 48 V go to J2; the T1 pair joins them in the core
bundle = [(r * math.cos(a), r * math.sin(a)) for r, n, p in ((.42, 3, .5), (1.27, 9, .2)) for a in [2 * math.pi * k / n + p for k in range(n)]]
pair = sorted(bundle, key=lambda p: -p[0])[:2]          # two neighbours on the 3 o'clock side carry 100BASE-T1
zc = zb + .98
# J2 leads, 30 AWG PTFE: x at the plug, place in the bundle, bend strength at the plug and in the tube. Found by search so that none touch.
for i, (x, n, k0, k1) in enumerate(((-4.11, 8, 11, 11), (-3.39, 7, 10, 9), (-2.61, 9, 9, 10), (-1.89, 6, 9, 9), (-1.11, 1, 9, 9), (-.39, 5, 9, 9),
                                    (.39, 2, 9, 9), (1.11, 10, 6, 11), (2.25, 0, 9, 9), (3.75, 4, 8, 10))):
    tx, ty = bundle[n]; col = '#c62828' if x < -1.5 else '#4a4f57' if x < 1.5 else '#7a4fb0' if x < 3 else '#e6e6e6'
    add('wire_J2_%d' % i, fuse(wire(.6, [(x, 4.0, zc), (tx, ty, 1.5)], (0, -k0, 0), (0, 0, k1), sides=8), cyl(.6, 1.5, Z_WT, tx, ty)), col)
for i, x in enumerate((-3.75, -2.25, -.75, .75, 2.25, 3.75)):
    add('wire_J1_%d' % i, Part.makeCylinder(.55, 11, V(x, 14.95, zt + .98), V(0, 1, 0)), ('#c62828', '#c62828', '#4a4f57', '#4a4f57', '#7a4fb0', '#e6e6e6')[i])     # pin 1 is at x = +3.75 on both sides
# 100BASE-T1 pair: never touches the drive board. From P_T1 around the outside of the housing, under the board at 3 o'clock, up the
# core tube, through its own two slip-ring circuits and out with the output. Soldered to the slip-ring leads under the board.
T1 = ('#f2c230', '#2fb5c7')
YO, Z_OUT = -2.8, Z_SR + SR_L           # where the pair leaves the slip ring
OUT = 13.0                              # lead length drawn up to the next plugs
def twist(z0, z1, side, at): return [at(z0 + q, side * .32 * math.cos(q * .9), side * .32 * math.sin(q * .9)) for q in [(z1 - z0) * k / 16 for k in range(17)]]
def twisted(way, turns, n=40):          # both wires along a path; side by side in y at both ends
    c = Part.BSplineCurve(); c.interpolate(Points=[V(*q) for q in way]); e, fr = V(0, 1, 0), []
    for k in range(n + 1):
        u = c.FirstParameter + (c.LastParameter - c.FirstParameter) * k / n; t = V(*c.tangent(u)[0]); e = (e - t * t.dot(e)).normalize(); fr.append((c.value(u), e, t.cross(e)))
    total = 2 * math.pi * turns + math.atan2(fr[-1][2].y, fr[-1][1].y); out = {1: [], -1: []}
    for k, (o, e, f) in enumerate(fr):
        a, r = total * min(1, max(0, (k / n - .17) / .75)), .32 + .1 * max(0, 1 - 6 * min(k, n - k) / n)
        for side in out: out[side].append(tuple(o + (e * math.cos(a) + f * math.sin(a)) * (r * side)))
    return out
outside = twisted(T1_WAY, 3)
for side, n, (px, py) in zip((1, -1), '+-', sorted(pair, key=lambda p: -p[1])):
    run = [(x, YT + side * .42, ZT) for x in (6.4, 9, 11.5)] + outside[side][::-1]
    add('T1_in' + n, fuse(wire(.6, [(px, py, 0)] + run, (0, 0, -5), (-1, 0, 0), 70, V(0, 1, 0), 8), cyl(.6, 0, Z_WT, px, py)), T1[side < 0])
    x0 = 9.9 if side > 0 else 6.3
    add('T1_splice' + n, Part.makeCylinder(.5, 3.2, V(x0, YT + side * .42, ZT), V(1, 0, 0)).cut(Part.makeCylinder(.31, 4, V(x0 - .2, YT + side * .42, ZT), V(1, 0, 0))), '#8d939c')
    add('T1_out' + n, wire(.6, twist(Z_OUT, Z_OUT + OUT, side, lambda q, u, v: (u, YO + v, q)), (0, 0, 1), (0, 0, 1), 28, V(1, 0, 0), 8), T1[side < 0])
    add('T1_cable' + n, Part.makeCylinder(.45, 4, V(XE + side * .75, 14.95 + YE, ZE + .95), V(0, 1, 0)), T1[side < 0])
add('T1_cable_prev', Part.makeCylinder(1.5, 8, V(XE, 18.95 + YE, ZE + .95), V(0, 1, 0)), '#6b5b95')
add('T1_plug_next', fuse(box(-2.8, 2.8, YO - .98, YO + .97, Z_OUT + OUT, Z_OUT + OUT + 6.4), box(-3.475, 3.475, YO - .63, YO + .57, Z_OUT + OUT, Z_OUT + OUT + 2.05)), '#d9c79a')
# J1 plug of the next joint, Pico-Lock 504051-0601, pin 1 at x = +3.75, with the other ten slip-ring leads: 4 x 48 V, 4 x GND, RS-485
YP, ZP = 2.6, Z_OUT + OUT
add('plug_J1_next', fuse(box(-5.8, 5.8, YP - .98, YP + .97, ZP, ZP + 6.4), box(-6.475, 6.475, YP - .63, YP + .57, ZP, ZP + 2.05)), '#d9c79a')
for i, x in enumerate((-4.11, -3.39, -2.61, -1.89, -1.11, -.39, .39, 1.11, 2.25, 3.75)):
    a = 172 - i * 164 / 9        # leaves the slip ring on a circle, ends in the row of the plug
    add('wire_out_%d' % i, wire(.6, [(*polar(3, a), Z_OUT), (x, YP, ZP)], (0, 0, OUT), (0, 0, OUT), sides=8), '#c62828' if x < -1.5 else '#4a4f57' if x < 1.5 else '#7a4fb0' if x < 3 else '#e6e6e6')
# phase wires, 0.5 mm solid: motor pad, down, half-hole in the board edge, folded onto the back pad and soldered there
def rod(d, pts):
    out = []
    for a_, b_ in zip([V(*p) for p in pts], [V(*p) for p in pts[1:]]):
        t = (b_ - a_).normalize(); e = V(0, 1, 0).cross(t).normalize(); f = t.cross(e); a_, n = a_ - t * (d / 4), (b_ - a_).Length + d / 2
        out.append(Part.Face(Part.makePolygon([a_ + (e * math.cos(q) + f * math.sin(q)) * (d / 2) for q in [math.pi * k / 4 for k in range(8)] + [0]])).extrude(t * n))
    return out[0].fuse(out[1:])
# A and C use the outer half-hole of their pair, away from R71 and R73
for n, y, hx, hy, ex, ey in (('C', -3.5, -14.21, -4.81, -13.4, -4.7), ('B', .4, -14.99, .56, -14.0, .56), ('A', 3.5, -14.26, 4.65, -13.4, 4.55)):
    k = 15.08 / math.hypot(hx, hy); hx, hy = hx * k, hy * k
    add('wire_phase_' + n, rod(.5, [(-13.9, y, Z_MOT + .4), (-13.9, y, 2.6), (hx, hy, .6), (hx, hy, -PCB_T - .3), (ex, ey, -PCB_T - .3)]), '#d98032')

# --- assembly: names, groups, the turning joint -------------------------------
asm = mcad.Assembly('Compact joint: GL30 motor, 4:1 gearbox, drive board, slip ring, 100BASE-T1 pair', tolerance_mm=.05)
STILL, SPIN, PLAN, TURNS = [asm.group(n) for n in ('Stands still', 'Turns with the motor', 'Planets', 'Turns with the output')]
GR = {n: asm.group(n, STILL) for n in ('Board', 'Housing and cover', 'Gear case', 'Screws', 'Cables', '100BASE-T1 in')}
GR.update({n: asm.group(n, TURNS) for n in ('100BASE-T1 out', 'Leads to next joint')})
# part: (shown name, group, bought or stand-in)
INFO = {
    'housing': ('Housing', GR['Housing and cover'], 0), 'back_cover': ('Back cover', GR['Housing and cover'], 0),
    'board_pcb': ('Drive board', GR['Board'], 1), 'board_components': ('Board components', GR['Board'], 1),
    'board_encoder': ('Encoder MAQ600A', GR['Board'], 1), 'board_connectors': ('J1 and J2 headers', GR['Board'], 1),
    'plug_J1_input': ('J1 plug', GR['Cables'], 1), 'plug_J2_output': ('J2 plug', GR['Cables'], 1),
    'motor_stator': ('GL30 stator', STILL, 1), 'motor_rotor': ('GL30 rotor', SPIN, 1), 'gear_sun': ('Sun gear, 28 teeth', SPIN, 0),
    'gear_case': ('Gear case with ring gear, 84 teeth', GR['Gear case'], 0), 'bearing_cap': ('Bearing cap', GR['Gear case'], 0),
    'bearing_6705_in': ('Bearing 6705, inner', GR['Gear case'], 1), 'bearing_6705_out': ('Bearing 6705, outer', GR['Gear case'], 1),
    'bearing_spacer': ('Bearing spacer', TURNS, 0), 'carrier': ('Planet carrier', TURNS, 0),
    'core_tube': ('Core tube 4.5/4.0', STILL, 0), 'core_coupler': ('Core coupler', STILL, 0), 'slipring_stub': ('Slip ring, still end', STILL, 1),
    'output_tube': ('Output tube 5.5/5.0', TURNS, 0), 'magnet_holder': ('Magnet holder', TURNS, 0), 'magnet_N': ('Ring magnet, north half', TURNS, 1), 'magnet_S': ('Ring magnet, south half', TURNS, 1),
    'T1_header': ('P_T1 header, 504050-0291', GR['100BASE-T1 in'], 1), 'T1_carrier': ('P_T1 carrier board, 0.6 mm', GR['100BASE-T1 in'], 0),
    'plug_T1_input': ('P_T1 plug, 504051-0201', GR['Cables'], 1), 'T1_cable_prev': ('Shielded pair from previous joint', GR['Cables'], 1),
    'T1_splice+': ('T1 splice +', GR['100BASE-T1 in'], 1), 'T1_splice-': ('T1 splice -', GR['100BASE-T1 in'], 1),
    'T1_plug_next': ('P_T1 plug for next joint, 504051-0201', GR['100BASE-T1 out'], 1),
    'plug_J1_next': ('J1 plug for next joint, 504051-0601', GR['Leads to next joint'], 1),
    'output_flange': ('Output flange', TURNS, 0), 'slipring_body': ('Slip ring M079-12, body', TURNS, 1)}
NET = {'#e6e6e6': 'RS485 B', '#7a4fb0': 'RS485 A', '#4a4f57': 'GND', '#c62828': '48 V'}
ID, moves = {}, {}
for k, (shape, colour, place) in parts.items():
    if k in INFO: name, group, ref = INFO[k]
    elif k.startswith('screw_'):
        with_ = SPIN if '_sun_' in k else TURNS if '_flange_' in k else GR['Screws']
        name, group, ref = k.replace('_', ' '), with_, 1
    elif k.startswith('gear_planet'): name, group, ref = 'Planet gear, 28 teeth', PLAN, 0
    elif k.startswith('planet_'): name, group, ref = ('Planet bearings, 2 x MR63' if 'bearing' in k else 'Planet pin'), TURNS, 'bearing' in k
    elif k.startswith('wire_J1'): name, group, ref = 'J1 wire ' + NET[colour], GR['Cables'], 1
    elif k.startswith('T1_cable'): name, group, ref = 'Cable pair ' + k[-1], GR['Cables'], 1
    elif k.startswith('T1_'): name, group, ref = 'T1 ' + k[-1], GR['100BASE-T1 in' if k.startswith('T1_in') else '100BASE-T1 out'], 1
    elif k.startswith('wire_out'): name, group, ref = 'Lead ' + NET[colour], GR['Leads to next joint'], 1
    elif k.startswith('wire_J2'): name, group, ref = 'J2 lead ' + NET[colour], GR['Cables'], 1
    else: name, group, ref = 'Phase wire ' + k[-1], GR['Cables'], 1
    ID[k] = asm.part(name, shape, color=colour, group=group, reference=bool(ref), place=place)
    moves[k] = 'motor_rotor' if group == SPIN else 'planet' if group == PLAN else 'carrier' if group in (TURNS, GR['100BASE-T1 out'], GR['Leads to next joint']) else 'housing'

asm.ground(ID['housing'])
asm.revolute('Motor', ID['motor_stator'], ID['motor_rotor'])
asm.revolute('Output', ID['gear_case'], ID['carrier'])
for k, base in moves.items():
    if base != 'planet' and k not in ('housing', 'motor_rotor', 'carrier'): asm.fixed(ID[base], ID[k])
asm.couple('Output', {'Motor': 1 / RATIO}, efficiency=.9, name='Planetary stage')          # 0.9 is an estimate
for i, a in enumerate(gears.angles):
    asm.revolute('Planet %d' % (i + 1), ID['carrier'], ID['gear_planet_%d' % i], origin=(*polar(ORBIT, a), Z_G0))
    asm.couple('Planet %d' % (i + 1), {'Motor': -SUN / PLANET, 'Output': SUN / PLANET}, name='Planet %d rolls' % (i + 1))

# --- checks -------------------------------------------------------------------
for k in ('plug_J1_input', 'plug_J2_output'):
    asm.allow_overlap(ID['board_connectors'], ID[k], 'plugged in; the plug is drawn as a plain block')
for a, b_, gap in (('magnet_N', 'board_pcb', .4), ('magnet_N', 'board_encoder', 1.4), ('output_tube', 'motor_rotor', .2), ('magnet_holder', 'motor_rotor', .4), ('output_tube', 'core_tube', .2),
                   ('back_cover', 'plug_J2_output', .4), ('housing', 'board_components', .4), ('housing', 'board_pcb', .05)):       # last one: locating pin in its hole, the wall is 0.25 away
    asm.clearance(ID[a], ID[b_], gap)
for n in 'ABC':
    for b_, gap in (('housing', .5), ('board_components', .4), ('back_cover', .5)): asm.clearance(ID['wire_phase_' + n], ID[b_], gap)
for n in '+-':
    for b_, gap in (('board_components', .2), ('housing', .1), ('back_cover', .2), ('gear_case', .2), ('motor_stator', .1)): asm.clearance(ID['T1_in' + n], ID[b_], gap)
    asm.clearance(ID['T1_splice' + n], ID['board_components'], .2)
for a, b_, gap in (('T1_header', 'board_connectors', .2), ('T1_header', 'board_components', .3), ('T1_carrier', 'motor_stator', .1), ('plug_T1_input', 'plug_J1_input', .15), ('plug_T1_input', 'gear_case', .2), ('T1_header', 'housing', .15)):
    asm.clearance(ID[a], ID[b_], gap)
# J2 plug pulled 4.3 mm toward the centre, cover off
sweep = fuse(box(-5.8, 5.8, 4.05 - 4.3, 6.1, zb, zb + 1.95), box(-6.475, 6.475, 4.05 - 4.3, 6.1, zb + .35, zb + 1.55))
for k in ('board_components', 'board_pcb', 'output_tube', 'magnet_holder', 'core_tube', 'magnet_N', 'magnet_S'):
    v = parts[k][0].common(sweep).Volume
    if v > .003: asm.check([ID['plug_J2_output'], ID[k]], 'J2 plug brushes %s while sliding out' % ('R4' if k == 'board_components' else k), round(v, 3), 'mm3', v < .05)
# gears, all steel. Limits are usual handbook values for plain C45: 140 MPa at the tooth root (load reverses), 530 MPa on the flank.
PEAK, STEEL = .28, (206e3, .3)      # motor peak torque, N m
force = PEAK * 1e3 / NPL * 1.3 / sun_g.rb           # 1.3: planets never share evenly
rim = (sun_g.root - BORE / 2) / (2.25 * MOD)         # sun wall in tooth heights; below 1.2 the tooth root sees more (AGMA rim factor)
root = max(G.root_stress(g, force)['local'] * (max(1, 1.6 * math.log(2.242 / rim)) if g is sun_g else 1) for g in (sun_g, planet_g, ring_g))
flank = gears.sun_mesh.contact_stress(force, *STEEL)['pitch']
asm.check([ID['gear_sun'], ID['gear_planet_0']], 'Tooth root at motor peak 0.28 N m (limit 140 MPa)', round(root, 1), 'MPa', root < 140)
asm.check([ID['gear_sun'], ID['gear_planet_0']], 'Tooth flank at motor peak 0.28 N m (limit 530 MPa)', round(flank), 'MPa', flank < 530)
poles, lost = 7, math.degrees((gears.sun_mesh.backlash + gears.ring_mesh.backlash) / sun_g.r)
asm.check([ID['carrier'], ID['board_encoder']], 'Ratio x 7 pole pairs, whole number so the output encoder can run the motor', RATIO * poles, '', RATIO * poles == int(RATIO * poles))
asm.check([ID['carrier'], ID['board_encoder']], 'Motor angle error from gear play, electrical (limit 15)', round(lost * poles, 1), 'deg', lost * poles < 15)
for a, b_, gap in (('motor_rotor', 'gear_case', .25), ('gear_sun', 'output_tube', .3), ('gear_sun', 'slipring_body', .3), ('carrier', 'gear_case', .3), ('gear_sun', 'carrier', .25), ('output_flange', 'bearing_cap', .3), ('carrier', 'bearing_cap', .3), ('gear_case', 'plug_J1_input', .2)):
    asm.clearance(ID[a], ID[b_], gap)
asm.note('Slider Motor turns rotor and sun; planets and output follow at 4:1. Speed limit is the slip ring: 150 rpm out, 600 rpm at the motor.')
asm.note('Small board parts are drawn as plain blocks. Gears, case, housing, cover and tubes are own shapes, no supplier chosen.')
