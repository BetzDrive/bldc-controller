"""Joint stack for hardware/compact: CubeMars GL30 + board + magnet tube + slip ring.

Run from the repo root:
  kicad-cli pcb export step --subst-models -f -o /tmp/compact_board.step hardware/compact/compact.kicad_pcb
  xvfb-run -a freecad hardware/mech/stack.py      (freecadcmd works too, without colours)
Makes OUT/compact_stack.step, one STL per part and report.json (collisions, gaps).
Exit code is 1 if parts collide.

Frame: board centre is the origin, board top face is z = 0, +z points at the motor
and the output, +y is 12 o'clock (J1/J2), +x is 3 o'clock (encoder).
"""
import os, math, json
import FreeCAD as App, Part, Import, MeshPart
from FreeCAD import Vector as V

HERE = os.path.dirname(os.path.abspath(__file__))
BOARD = os.environ.get('BOARD_STEP', '/tmp/compact_board.step')
OUT = os.environ.get('OUT', '/tmp/compact_stack')
os.makedirs(OUT, exist_ok=True)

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
def wire(d, pts, t0, t1):
    c = Part.BSplineCurve(); c.interpolate(Points=[V(*p) for p in pts], InitialTangent=V(*t0), FinalTangent=V(*t1))
    return Part.Wire([c.toShape()]).makePipeShell([Part.Wire([Part.makeCircle(d / 2, V(*pts[0]), V(*t0))])], True, True)


parts = {}      # name -> (shape, colour)
def add(name, shape, colour): parts[name] = (shape, colour)

# board, moved from KiCad page coordinates
b = Part.read(BOARD); b.translate(V(-150, 100, -1.595))
grp = {'pcb': [], 'connectors': [], 'encoder': [], 'components': []}
big = max(b.Solids, key=lambda s: s.Volume)
for s in b.Solids:
    c = s.BoundBox.Center
    k = 'pcb' if s is big or s.isSame(big) else \
        'connectors' if abs(c.x) < 6.8 and c.y > 5.8 and s.BoundBox.ZLength < 2.2 else \
        'encoder' if math.hypot(c.x - 7.5, c.y) < 1.7 and c.z > 0 else 'components'
    grp[k].append(s)
for k, col in (('pcb', '#1f6b45'), ('connectors', '#f1ead8'), ('encoder', '#e4572e'), ('components', '#3b3f46')):
    add('board_' + k, Part.makeCompound(grp[k]), col)

# plugs: 12.95 x 6.4 x 2.0, 2.1 mm past the header mouth
zt, zb = 0.05, -PCB_T - 2.05
plug_in = fuse(box(-5.8, 5.8, 8.55, 14.95, zt, zt + 1.95), box(-6.475, 6.475, 12.9, 14.95, zt + .4, zt + 1.6))
plug_out = fuse(box(-5.8, 5.8, 4.05, 10.45, zb, zb + 1.95), box(-6.475, 6.475, 4.05, 6.1, zb + .35, zb + 1.55))
add('plug_J1_input', plug_in, '#d9c79a'); add('plug_J2_output', plug_out, '#d9c79a')

# motor: file axis is x, back face at -11.2; turned so the phase pads face the board's phase edge
m = Part.read(os.path.join(HERE, 'vendor', 'cubemars_gl30_kv290.step'))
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
src = [(x + dx, col) for x, col, two in ((3.75, '#e6e6e6', 0), (2.25, '#7a4fb0', 0), (.75, '#4a4f57', 1), (-.75, '#4a4f57', 1), (-2.25, '#c62828', 1), (-3.75, '#c62828', 1)) for dx in ((-.36, .36) if two else (0,))]
free = sorted(bundle, key=lambda p: -p[1])
zc = zb + .98
for i, (x, col) in enumerate(sorted(src, key=lambda q: abs(q[0]))):
    tx, ty = min(free[:4], key=lambda p: abs(p[0] - x * .4)); free.remove((tx, ty))
    add('wire_J2_%d' % i, fuse(wire(.68, [(x, 4.0, zc), (tx, ty, 1.5)], (0, -6, 0), (0, 0, 6)), cyl(.68, 1.5, Z_SR - 1, tx, ty)), col)
for i, x in enumerate((-3.75, -2.25, -.75, .75, 2.25, 3.75)):
    add('wire_J1_%d' % i, Part.makeCylinder(.55, 11, V(x, 14.95, zt + .98), V(0, 1, 0)), ('#e6e6e6', '#7a4fb0', '#4a4f57', '#4a4f57', '#c62828', '#c62828')[i])
for i, y in enumerate((-3, 0, 3)):
    add('wire_phase_%d' % i, wire(1.1, [(-13.6, y, Z_MOT + .45), (-13.9 - .5 * (y == 0), y * 1.6, .1)], (0, 0, -4), (0, 0, -4)), '#d98032')

# --- collision check --------------------------------------------------------
OK = [('screw_', 'motor'), ('screw_', 'housing'), ('screw_', 'back_cover'), ('screw_', 'output_hub'), ('plug_', 'board_connectors'),
      ('wire_', 'wire_'), ('wire_phase', 'motor'), ('wire_phase', 'board'), ('wire_J2', 'slipring_stub'), ('wire_J2', 'core_coupler'), ('board_', 'board_'),
      ('motor_', 'motor_'), ('magnet_', 'magnet_')]
def allowed(a, b): return any((a.startswith(p) and b.startswith(q)) or (b.startswith(p) and a.startswith(q)) for p, q in OK)
hits, n = [], sorted(parts)
for i, a in enumerate(n):
    for b_ in n[i + 1:]:
        A, B = parts[a][0], parts[b_][0]
        if allowed(a, b_) or not A.BoundBox.intersect(B.BoundBox): continue
        for sa in A.Solids:
            for sb in B.Solids:
                if sa.BoundBox.intersect(sb.BoundBox):
                    v = sa.common(sb).Volume
                    if v > .003: hits.append((a, b_, round(v, 3), [round(q, 1) for q in sa.common(sb).BoundBox.Center]))
gap = lambda a, b_: round(parts[a][0].distToShape(parts[b_][0])[0], 2)
rep = {'z': dict(end=Z_END, cover=Z_COV, motor=Z_MOT, rotor=Z_ROT, tube_end=Z_TE, sr0=Z_SR, sr1=Z_SR + SR_L), 'hits': hits,
       'gaps': {'%s | %s' % p: gap(*p) for p in [('magnet_N', 'board_pcb'), ('magnet_N', 'board_encoder'), ('magnet_S', 'board_components'), ('magnet_N', 'plug_J2_output'),
                ('output_tube', 'core_tube'), ('output_tube', 'motor_rotor'), ('output_tube', 'motor_stator'), ('housing', 'board_components'), ('housing', 'board_pcb'),
                ('back_cover', 'board_components'), ('back_cover', 'plug_J2_output'), ('housing', 'plug_J1_input'), ('screw_M3x4_0', 'board_encoder'), ('core_tube', 'plug_J2_output')]}}
# J2 plug pulled 4.3 mm toward the centre, cover off: only the wires may be in the way
sweep = fuse(box(-5.8, 5.8, 4.05 - 4.3, 6.1, zb, zb + 1.95), box(-6.475, 6.475, 4.05 - 4.3, 6.1, zb + .35, zb + 1.55))
rep['plug_travel'] = {k: (round(sh.common(sweep).Volume, 3), str(sh.common(sweep).BoundBox)) for k, (sh, c_) in parts.items()
                      if not k.startswith(('plug_J2', 'wire_J2', 'back_cover', 'screw_M1', 'board_connectors')) and sh.BoundBox.intersect(sweep.BoundBox) and sh.common(sweep).Volume > .003}
json.dump(rep, open(os.path.join(OUT, 'report.json'), 'w'), indent=1)

doc = App.newDocument('stack'); objs = []
for k, (sh, col) in parts.items():
    o = doc.addObject('Part::Feature', k.replace('.', '_')); o.Label = k; o.Shape = sh; objs.append(o)
    MeshPart.meshFromShape(Shape=sh, LinearDeflection=.03, AngularDeflection=.35).write(os.path.join(OUT, k + '.stl'))
if App.GuiUp:      # colours only survive with the GUI module: xvfb-run -a freecad stack.py
    import ImportGui
    for o in objs: o.ViewObject.ShapeColor = tuple(int(parts[o.Label][1][i:i + 2], 16) / 255 for i in (1, 3, 5))
    ImportGui.export(objs, os.path.join(OUT, 'compact_stack.step'))
else: Import.export(objs, os.path.join(OUT, 'compact_stack.step'))
# half models for the section pictures: x keeps x >= 0, y keeps y >= 0
for ax, keep in (('x', box(0, 40, -40, 40, -40, 80)), ('y', box(-40, 40, 0, 40, -40, 80))):
    os.makedirs(os.path.join(OUT, 'sec_' + ax), exist_ok=True)
    for k, (sh, col) in parts.items():
        out = []
        for q in sh.Solids:
            bb = q.BoundBox; lo, hi = (bb.XMin, bb.XMax) if ax == 'x' else (bb.YMin, bb.YMax)
            if lo >= 0 or k.startswith('wire_J2'): out.append(q)
            elif hi > 0: out += q.common(keep).Solids
        if out: MeshPart.meshFromShape(Shape=Part.makeCompound(out), LinearDeflection=.03, AngularDeflection=.35).write(os.path.join(OUT, 'sec_' + ax, k + '.stl'))
json.dump({k: c for k, (s_, c) in parts.items()}, open(os.path.join(OUT, 'colours.json'), 'w'))
print('DONE', len(parts), 'parts; collisions:', len(hits), flush=True)
os._exit(bool(hits))
