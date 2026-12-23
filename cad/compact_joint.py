"""Compact joint: CubeMars GL30 motor, drive board, magnet tube and slip ring. Shown by Crew's M-CAD viewer.

The board comes from KiCad. After a board change, from the repo root:
  kicad-cli pcb export step --subst-models -f -o hardware/mech/compact_board.step hardware/compact/compact.kicad_pcb
hardware/mech/compact_stack.step is this assembly for other CAD programs (M-CAD tool export_step_bom makes a new one).

Frame: board centre is the origin, board top face is z = 0, +z points at the motor
and the output, +y is 12 o'clock (J1/J2), +x is 3 o'clock (encoder).
"""
import math
import FreeCAD as App, Part
from FreeCAD import Vector as V
import mcad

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
SR_OD, SR_L, SR_BOSS, SR_BOSS_L = 12.5, 18.2, 5.0, 4.0   # Senring M125-12
# ----------------------------------------------------------------------------
Z_MOT = GAP_TOP + FLOOR             # motor back face
Z_ROT = Z_MOT + 15.7                # rotor front face
Z_COV = -PCB_T - GAP_BACK           # cover inner face
Z_END = Z_COV - COVER
Z_CB = MAG_Z - MAG[2] / 2           # back end of both tubes


def cyl(d, z0, z1, x=0, y=0): return Part.makeCylinder(d / 2, z1 - z0, V(x, y, z0))
def ring(od, i, z0, z1): return cyl(od, z0, z1).cut(cyl(i, z0 - 1, z1 + 1))
def box(x0, x1, y0, y1, z0, z1): return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))
def cone(d0, d1, z0, z1, x, y): return Part.makeCone(d0 / 2, d1 / 2, z1 - z0, V(x, y, z0))
def fuse(a, *b): return a.fuse(list(b)).removeSplitter()
def cut(a, *b): return a.cut(Part.makeCompound(list(b)))
def polar(r, deg): return r * math.cos(math.radians(deg)), r * math.sin(math.radians(deg))
def wire(d, pts, t0, t1, n=9, ref=V(1, 0, 0), sides=12):
    p = [V(*q) for q in pts]
    if len(p) == 2: c = Part.BezierCurve(); c.setPoles([p[0], p[0] + V(*t0) / 3, p[1] - V(*t1) / 3, p[1]])
    else: c = Part.BSplineCurve(); c.interpolate(Points=p, InitialTangent=V(*t0), FinalTangent=V(*t1))
    rings = []          # flat-sided, few sections: a true sweep needs 60 times the triangles
    for k in range(n):
        u = c.FirstParameter + (c.LastParameter - c.FirstParameter) * k / (n - 1)
        t = V(*c.tangent(u)[0]); e = (ref - t * t.dot(ref)).normalize(); f = t.cross(e)
        rings.append(Part.makePolygon([c.value(u) + (e * math.cos(a) + f * math.sin(a)) * (d / 2) for a in [2 * math.pi * q / sides for q in range(sides)] + [0]]))
    return Part.makeLoft(rings, True, True)


parts = {}      # name -> (shape, colour)
def add(name, shape, colour): parts[name] = (shape, colour)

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
add('motor_rotor', s[0], '#9aa3ad'); add('motor_stator', Part.makeCompound(s[1:]), '#6d7681')

# housing: floor + wall + three posts, 1 part
posts = [cyl(3.5, 0, GAP_TOP + .1, x, y) for x, y in HOLES]
h = fuse(cyl(2 * R_OUT, Z_COV, Z_MOT).cut(cyl(2 * R_IN, Z_COV - 1, GAP_TOP)), *posts, cyl(2.4, 0.05, GAP_TOP + .1, *DOWEL), cyl(1.4, -1.2, .1, *DOWEL))
M3 = [polar(10, a) for a in (0, 120, 240)]
h = cut(h, cyl(11, 0, Z_MOT + 1), box(-15.1, -8.8, -5.2, 5.2, GAP_TOP - .01, Z_MOT + 1),
        box(-7, 7, 12, 18, -.15, 2.55),
        box(14, 18, -1.3, .6, Z_COV - 1, -2.25),     # 100BASE-T1 pair, laid in from the back before the cover closes
        cyl(2 * R_IN + 2, Z_COV - 1, GAP_TOP).common(box(-18, -12, -6.3, 6.3, Z_COV - 1, GAP_TOP)),     # pocket: phase copper is bare at the board edge
        *[cyl(1.3, -1, 4.2, x, y) for x, y in HOLES],
        *[cyl(3.2, 2, 6, x, y) for x, y in M3], *[cone(6.2, 3.2, GAP_TOP - .01, GAP_TOP + 1.5, x, y) for x, y in M3])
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

# output tube + magnet, turn with the output
z0, z1 = MAG_Z - MAG[2] / 2, MAG_Z + MAG[2] / 2
Z_TE = Z_ROT + 2.0
tube = cut(fuse(cyl(MAG[1] - .05, z0, z1 + .1), cyl(7.4, z1 + .02, z1 + 1.0), cyl(TUBE_OD, z1, Z_TE)), cyl(TUBE_ID, -5, 60))
add('output_tube', tube, '#e8a33d')
half = [ring(MAG[0], MAG[1], z0, z1).common(box(*q, -9, 9, -9, 9)) for q in ((-9, 0), (0, 9))]
add('magnet_N', half[1], '#c0392b'); add('magnet_S', half[0], '#2f5fa8')

# output hub (stand-in for your next link)
Z_SR = Z_TE + 1.8 + SR_BOSS_L
M3o = [polar(10, a) for a in (0, 90, 180, 270)]
hub = fuse(cyl(34, Z_ROT, Z_ROT + 3), cyl(16.6, Z_ROT + 2.9, Z_SR + 12))
hub = cut(hub, cyl(TUBE_OD + .02, 0, 60), cyl(7, Z_TE, 60), cyl(SR_OD + .1, Z_SR - .2, 80),
          *[cyl(3.2, Z_ROT - 1, Z_ROT + 4, x, y) for x, y in M3o], *[cone(3.2, 6.2, Z_ROT + 1.5, Z_ROT + 3.01, x, y) for x, y in M3o],
          *[cyl(6.4, Z_ROT + 3, 60, x, y) for x, y in M3o])
add('output_hub', hub, '#b9c4a7')

# slip ring: body turns with the hub, rotor stub stands still on the core tube
add('slipring_body', cut(cyl(SR_OD, Z_SR, Z_SR + SR_L), cyl(SR_BOSS + .3, Z_SR - 1, Z_SR + 15)), '#5b6675')
add('slipring_stub', ring(SR_BOSS, 3.6, Z_SR - SR_BOSS_L, Z_SR + 14.8), '#77808c')
Z_CE = Z_SR - SR_BOSS_L - .2
core = cut(cyl(CORE_OD, Z_CB, Z_CE), cyl(CORE_ID, -20, 60), box(-.65, .65, -3, 0, Z_CB - 1, Z_CB + 1.4))
add('core_tube', core, '#7fc8a9')
add('core_coupler', cut(cyl(6.2, Z_TE + .3, Z_SR - 1.6), cyl(CORE_OD + .02, 0, Z_CE + .1), cyl(SR_BOSS + .02, Z_CE + .1, 60)), '#4f9c7c')

# wires: 2 x RS-485, 2+2 GND, 2+2 48 V go to J2; the T1 pair joins them in the core
bundle = [(r * math.cos(a), r * math.sin(a)) for r, n, p in ((.42, 3, .5), (1.27, 9, .2)) for a in [2 * math.pi * k / n + p for k in range(n)]]
pair = sorted(bundle, key=lambda p: -p[0])[:2]          # two neighbours on the 3 o'clock side carry 100BASE-T1
zc = zb + .98
# J2 leads, 30 AWG PTFE: x at the plug, place in the bundle, bend strength at the plug and in the tube. Found by search so that none touch.
for i, (x, n, k0, k1) in enumerate(((-4.11, 8, 11, 11), (-3.39, 7, 10, 9), (-2.61, 9, 9, 10), (-1.89, 6, 9, 9), (-1.11, 1, 9, 9), (-.39, 5, 9, 9),
                                    (.39, 2, 9, 9), (1.11, 10, 6, 11), (2.25, 0, 9, 9), (3.75, 4, 8, 10))):
    tx, ty = bundle[n]; col = '#c62828' if x < -1.5 else '#4a4f57' if x < 1.5 else '#7a4fb0' if x < 3 else '#e6e6e6'
    add('wire_J2_%d' % i, fuse(wire(.6, [(x, 4.0, zc), (tx, ty, 1.5)], (0, -k0, 0), (0, 0, k1), sides=8), cyl(.6, 1.5, Z_SR - 1, tx, ty)), col)
for i, x in enumerate((-3.75, -2.25, -.75, .75, 2.25, 3.75)):
    add('wire_J1_%d' % i, Part.makeCylinder(.55, 11, V(x, 14.95, zt + .98), V(0, 1, 0)), ('#c62828', '#c62828', '#4a4f57', '#4a4f57', '#7a4fb0', '#e6e6e6')[i])     # pin 1 is at x = +3.75 on both sides
# 100BASE-T1 pair: never touches the board. In at 3 o'clock under the board, away from the phases, up the core tube,
# through its own two slip-ring circuits and out with the output. Inline connector P_T1 sits outside the housing.
T1 = ('#f2c230', '#2fb5c7')
YT, ZT, XC = -.35, -3.1, 19.0          # pair centre line under the board, start of the connector
def twist(z0, z1, side, at): return [at(z0 + q, side * .32 * math.cos(q * .9), side * .32 * math.sin(q * .9)) for q in [(z1 - z0) * k / 12 for k in range(13)]]
for side, n, (px, py) in zip((1, -1), '+-', sorted(pair, key=lambda p: -p[1])):
    run = twist(6.6, XC, side, lambda q, u, v: (q, YT + u, ZT + v))
    add('T1_in' + n, fuse(wire(.6, [(px, py, 0)] + run, (0, 0, -5), (1, 0, 0), 34, V(0, 1, 0), 8), cyl(.6, 0, Z_SR - 1, px, py)), T1[side < 0])
    add('T1_out' + n, wire(.6, twist(Z_SR + SR_L, Z_SR + SR_L + 9, side, lambda q, u, v: (u, v, q)), (0, 0, 1), (0, 0, 1), 20, V(1, 0, 0), 8), T1[side < 0])
def conn(x0, x1): return box(x0, x1, YT - 2.4, YT + 2.4, ZT - 1.8, ZT + 1.8)          # stand-in, 2-pin inline
add('T1_socket_in', conn(XC, XC + 4), '#3b3f46'); add('T1_plug_prev', conn(XC + 4, XC + 8), '#d9c79a')
add('T1_cable_prev', Part.makeCylinder(1.5, 5, V(XC + 8, YT, ZT), V(1, 0, 0)), '#6b5b95')
add('T1_plug_next', box(-2.4, 2.4, -1.8, 1.8, Z_SR + SR_L + 9, Z_SR + SR_L + 13), '#d9c79a')
# the other ten leads to the next joint, cut short here: 4 x 48 V, 4 x GND, RS-485 A and B
for i, col in enumerate(['#c62828'] * 4 + ['#4a4f57'] * 4 + ['#7a4fb0', '#e6e6e6']):
    x, y = polar(3.2, 36 * i); add('wire_out_%d' % i, cyl(.6, Z_SR + SR_L, Z_SR + SR_L + 6, x, y), col)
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
asm = mcad.Assembly('Compact joint: GL30 motor, drive board, magnet tube, slip ring, 100BASE-T1 pair', tolerance_mm=.05)
STILL, TURNS = [asm.group(n) for n in ('Stands still', 'Turns with the output')]
G = {n: asm.group(n, STILL) for n in ('Board', 'Housing and cover', 'Screws', 'Cables', '100BASE-T1 in')}
G.update({n: asm.group(n, TURNS) for n in ('100BASE-T1 out', 'Leads to next joint')})
# part: (shown name, group, bought or stand-in)
INFO = {
    'housing': ('Housing', G['Housing and cover'], 0), 'back_cover': ('Back cover', G['Housing and cover'], 0),
    'board_pcb': ('Drive board', G['Board'], 1), 'board_components': ('Board components', G['Board'], 1),
    'board_encoder': ('Encoder MAQ600A', G['Board'], 1), 'board_connectors': ('J1 and J2 headers', G['Board'], 1),
    'plug_J1_input': ('J1 plug', G['Cables'], 1), 'plug_J2_output': ('J2 plug', G['Cables'], 1),
    'motor_stator': ('GL30 stator', STILL, 1), 'motor_rotor': ('GL30 rotor', TURNS, 1),
    'core_tube': ('Core tube 4.5/4.0', STILL, 0), 'core_coupler': ('Core coupler', STILL, 0), 'slipring_stub': ('Slip ring, still end', STILL, 1),
    'output_tube': ('Output tube 5.5/5.0', TURNS, 0), 'magnet_N': ('Ring magnet, north half', TURNS, 1), 'magnet_S': ('Ring magnet, south half', TURNS, 1),
    'T1_socket_in': ('P_T1 socket (stand-in)', G['100BASE-T1 in'], 1), 'T1_plug_prev': ('P_T1 plug from previous joint (stand-in)', G['100BASE-T1 in'], 1),
    'T1_cable_prev': ('Shielded pair from previous joint', G['100BASE-T1 in'], 1), 'T1_plug_next': ('P_T1 plug to next joint (stand-in)', G['100BASE-T1 out'], 1),
    'output_hub': ('Output hub (stand-in for next link)', TURNS, 0), 'slipring_body': ('Slip ring M125-12, body', TURNS, 1)}
NET = {'#e6e6e6': 'RS485 B', '#7a4fb0': 'RS485 A', '#4a4f57': 'GND', '#c62828': '48 V'}
ID, turning = {}, []
for k, (shape, colour) in parts.items():
    if k in INFO: name, group, ref = INFO[k]
    elif k.startswith('screw_'): name, group, ref = k.replace('_', ' '), G['Screws'], 1
    elif k.startswith('wire_J1'): name, group, ref = 'J1 wire ' + NET[colour], G['Cables'], 1
    elif k.startswith('T1_'): name, group, ref = 'T1 ' + k[-1], G['100BASE-T1 in' if k.startswith('T1_in') else '100BASE-T1 out'], 1
    elif k.startswith('wire_out'): name, group, ref = 'Lead ' + NET[colour], G['Leads to next joint'], 1
    elif k.startswith('wire_J2'): name, group, ref = 'J2 lead ' + NET[colour], G['Cables'], 1
    else: name, group, ref = 'Phase wire ' + k[-1], G['Cables'], 1
    ID[k] = asm.part(name, shape, color=colour, group=group, reference=bool(ref))
    if group in (TURNS, G['100BASE-T1 out'], G['Leads to next joint']): turning.append(k)

asm.ground(ID['housing'])
asm.revolute('Output', ID['motor_stator'], ID['motor_rotor'])
for k in parts:
    if k not in ('housing', 'motor_rotor'): asm.fixed(ID['motor_rotor' if k in turning else 'housing'], ID[k])

# --- checks -------------------------------------------------------------------
for k in ('plug_J1_input', 'plug_J2_output'):
    asm.allow_overlap(ID['board_connectors'], ID[k], 'plugged in; the plug is drawn as a plain block')
for a, b_, gap in (('magnet_N', 'board_pcb', .4), ('magnet_N', 'board_encoder', 1.4), ('output_tube', 'motor_stator', .2), ('output_tube', 'core_tube', .2),
                   ('back_cover', 'plug_J2_output', .4), ('housing', 'board_components', .4), ('housing', 'board_pcb', .05)):       # last one: locating pin in its hole, the wall is 0.25 away
    asm.clearance(ID[a], ID[b_], gap)
for n in 'ABC':
    for b_, gap in (('housing', .5), ('board_components', .4), ('back_cover', .5)): asm.clearance(ID['wire_phase_' + n], ID[b_], gap)
for n in '+-':
    for b_, gap in (('board_components', .2), ('housing', .2), ('back_cover', .2)): asm.clearance(ID['T1_in' + n], ID[b_], gap)
# J2 plug pulled 4.3 mm toward the centre, cover off
sweep = fuse(box(-5.8, 5.8, 4.05 - 4.3, 6.1, zb, zb + 1.95), box(-6.475, 6.475, 4.05 - 4.3, 6.1, zb + .35, zb + 1.55))
for k in ('board_components', 'board_pcb', 'output_tube', 'core_tube', 'magnet_N', 'magnet_S'):
    v = parts[k][0].common(sweep).Volume
    if v > .003: asm.check([ID['plug_J2_output'], ID[k]], 'J2 plug brushes %s while sliding out' % ('R4' if k == 'board_components' else k), round(v, 3), 'mm3', v < .05)
asm.note('Slider Output turns rotor, output tube, magnet, hub and slip-ring body together. Speed limit is the slip ring, 250 rpm.')
asm.note('Small board parts are drawn as plain blocks. Hub, housing, cover and tubes are own shapes, no supplier chosen.')
