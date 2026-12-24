"""Programming probe on the back of the compact joint: pogo-pin board, printed body and lid, two dowels, one O-ring. Shown by Crew's M-CAD viewer.

The joint is shown as in step 13 of docs/assembly.html: board screwed in, cover off, phase wires not soldered, slip-ring leads hanging out.
Housing, drive board, screws and J2 plug come from compact_joint.py, so a change there shows up here. After a change to the probe board,
from the repo root:
  kicad-cli pcb export step --subst-models -f -o hardware/mech/probe_board.step hardware/probe_board/probe_board.kicad_pcb

Frame as in compact_joint.py: drive board centre is the origin, its top is z = 0, +z points at the motor, +y is 12 o'clock.
The probe comes from -z. Its board uses the same x and y as the drive board, KiCad page = (150 + x, 100 - y).

Print both parts in PETG, 0.4 mm nozzle, 0.2 mm layers, 4 walls, no supports. Body: flat board face on the bed. Lid: flat outside on the bed.
"""
import ast, math, os, re
import FreeCAD as App, Part
import mcad

# the parts of compact_joint.py that are needed here, without motor and gears
SRC = open(os.path.join(mcad.context['dir'], 'compact_joint.py')).read()
def piece(a, b): i = SRC.index(a) if a else 0; return SRC[i:SRC.index(b, i)]
J = {'__name__': 'joint'}
for a, b in ((None, '# motor: file axis'), ('# Ethernet port P_T1', '# back cover'), ("for i, (x, y) in enumerate(HOLES):\n    add('screw_M1.6x5", 'for i, (x, y) in enumerate(COV)')):
    exec(compile(piece(a, b), 'compact_joint.py', 'exec'), J)
cyl, ring, box, cone, fuse, cut, moved, polar = (J[k] for k in ('cyl', 'ring', 'box', 'cone', 'fuse', 'cut', 'moved', 'polar'))
Z_BACK, Z_RIM, R_CASE, COV = -J['PCB_T'], J['Z_COV'], J['R_CASE'], J['COV']

# --- numbers to change ------------------------------------------------------
# Pin: Mill-Max 0985-0-15-20-71-14-11-0, from its data sheet
FREE, RATED, FULL = 6.274, .711, 1.397      # height above the probe board, rated and full travel
BARREL, BARREL_L, FLANGE, TIP = .94, 4.089, 1.092, .483
AIM = .2                    # SWCLK and SWDIO pins aim this much outward of the pad centre, away from the pins of U3
# signal: (reference on the probe board, drive-board pad or None for bare copper, pad centre, pad diameter, aim offset)
def outward(x, y, d): r = math.hypot(x, y); return x * d / r, y * d / r
PADS = {'USB_DP': ('P1', 'J14', (5.35, 3.1), 1.0, (0, 0)), 'USB_DM': ('P2', 'J15', (6.1, -.3), 1.0, (0, 0)), 'USB_BOOT': ('P3', 'J8', (10.35, -1.72), 1.0, (0, -.1)),
        'SWCLK': ('P4', 'J6', (10.34, -9.79), .9, outward(10.34, -9.79, AIM)), 'SWDIO': ('P5', 'J7', (9.2, -10.88), .9, outward(9.2, -10.88, AIM)),
        'GNDD': ('P6', 'J10', (13.0, -5.65), 1.0, (0, -.15)), 'GND': ('P7', None, (-5.75, 3.1), 1.2, (0, 0)), 'VBUS': ('P8', None, (7.32, 9.1), 1.2, (0, 0))}
PCB_R, PCB_T, PCB_HOLE = 22.0, 1.6, 4.8     # probe board
WIN = (-17.5, -13.0, -6.5, 6.5)             # window in it for the phase wires, which still stand up
DOWEL, DOWEL_L, DOWEL_IN = 1.2, 8.0, 2.4    # ISO 2338, h8; how deep it stands in the cover-screw holes
R_BODY, R_LID, GAP = 23.2, 23.5, .2         # GAP: skirt to gear case, all round
SKIRT = 4.0                                 # top of the skirt
ORING, SQUEEZE = 2.0, .3                    # O-ring 38 x 2, 50 Shore; how much thinner it gets on the joint
Z_OR = -1.9                                 # its height: on the housing foot, below the J1 opening
KEY = (2.9, 1.3)                            # tab for the Ethernet notch in the rim: width, height
TUBE = (3.8, 4.6)                           # tube in the lid that keeps the leads away from the probe board, inner and outer radius
FLOOR, ROOM = 1.6, 3.6                      # lid floor; space behind the probe board, USB-C is 3.3 tall
# ----------------------------------------------------------------------------
Z_PF = Z_BACK - FREE + RATED                # front face of the probe board when the body stands on the housing rim: the hard stop
Z_PR = Z_PF - PCB_T
Z_LI = Z_PR - ROOM; Z_LO = Z_LI - FLOOR
PIN = {k: (v[2][0] + v[4][0], v[2][1] + v[4][1]) for k, v in PADS.items()}
DOW = [COV[0], COV[1]]                      # the holes at 30 and 150 degrees
SCREW = [polar(20, a) for a in (90, 205, 335)]
USB, SWD, BOOT, LED = (0, -19.0), (13.19, -13.19), (16.2, .5), (-8.5, 13.0)

# --- the joint ---------------------------------------------------------------
P = J['parts']
case = cut(ring(2 * R_CASE, 2 * J['R_OUT'] + .1, J['Z_C0'], 14), box(-7.5, 7.5, 12, 20, -1, J['Z_MOT'] + .2))       # lower end of the gear case
phase = [cyl(.5, -9.6, .6, *(q * 15.08 / math.hypot(*p) for q in p)) for p in ((-14.21, -4.81), (-14.99, .56), (-14.26, 4.65))]        # 14 mm long, not folded yet
b_ = [(r * math.cos(a), r * math.sin(a)) for r, n, p in ((.42, 3, .5), (1.27, 9, .2)) for a in [2 * math.pi * k / n + p for k in range(n)]]
pair = sorted(b_, key=lambda p: -p[0])[:2]
table = ast.literal_eval(re.search(r'enumerate\((\(\(-4\.11.*?\)\))\):', SRC, re.S).group(1))         # J2 leads: x at the plug, place in the bundle, two bend strengths
LEADS = [b_[q[1]] for q in table]
loose = [cyl(.6, -10.4, 1.5, x, y) for x, y in LEADS]
ends = [LEADS[0:2], LEADS[2:4], LEADS[4:6], LEADS[6:8], LEADS[8:9], LEADS[9:]]
crimps = []
for i, g in enumerate(ends):                # six crimped contacts, spread a little, at two heights
    x, y = (1.35 * sum(p[k] for p in g) / len(g) for k in (0, 1)); z = -10.4 - .4 * (i % 2)
    crimps.append(box(x - .525, x + .525, y - .5, y + .5, z - 4, z))
t1 = [cyl(.54, -20, 1.5, x + .9, y) for x, y in pair]; t1_plug = box(.2, 4.0, -.85, .85, -22.8, -20)
tongue = cut(cyl(4.5, J['Z_END'] + .05, J['Z_CB']), cyl(4.0, -9, 9), box(-3, 3, -1.3, 3, -9, J['Z_CB']))

# --- the probe ---------------------------------------------------------------
pcb = mcad.step('../hardware/mech/probe_board.step')
big = max(pcb.Solids, key=lambda s: s.Volume)
pcb.translate(App.Vector(-150, 100, Z_PF - big.BoundBox.ZMax)); big = max(pcb.Solids, key=lambda s: s.Volume)
others = [s for s in pcb.Solids if not s.isSame(big) and s.BoundBox.ZLength > .05]
pins = {k: fuse(cyl(FLANGE, Z_PF, Z_PF + .305, x, y), cyl(BARREL, Z_PF, Z_PF + BARREL_L, x, y), cyl(TIP, Z_PF + BARREL_L - .1, Z_BACK, x, y)) for k, (x, y) in PIN.items()}
tails = [cyl(.406, Z_PF - 2.616, Z_PF, x, y) for x, y in PIN.values()]
dowels = [cyl(DOWEL, Z_RIM + DOWEL_IN - DOWEL_L, Z_RIM + DOWEL_IN, x, y) for x, y in DOW]
r_in = R_CASE + GAP; r_gr = R_CASE + ORING - SQUEEZE        # skirt inside, bottom of the O-ring groove
gr0, gr1 = Z_OR - 1.35, Z_OR + 1.35
# turned profile: board face, outside, lead-in, 45 degree roof of the groove (prints without support), groove, rim face
turned = [(16.2, Z_PF), (R_BODY, Z_PF), (R_BODY, SKIRT), (r_in + .6, SKIRT), (r_in, SKIRT - .6), (r_in, gr1 + r_gr - r_in), (r_gr, gr1), (r_gr, gr0), (r_in, gr0), (r_in, Z_RIM), (16.2, Z_RIM)]
body = Part.Face(Part.makePolygon([App.Vector(r, 0, z) for r, z in turned + turned[:1]])).revolve(App.Vector(0, 0, 0), App.Vector(0, 0, 1), 360)
body = cut(body.fuse(box(-KEY[0] / 2, KEY[0] / 2, 16.5, R_CASE - .05, Z_RIM - 1, Z_RIM + KEY[1])),      # the key goes on before the cuts, else FreeCAD makes a broken solid
           cyl(35.2, -20, Z_RIM + .5).common(box(-20, -10, -7, 7, -20, 0)),      # room for the phase wires
           box(-8.2, 8.2, 12, 30, -.9, 20),                                             # J1 with its cable
           *[cyl(2.2, -20, 0, x, y) for x, y in DOW], *[cyl(1.6, -20, Z_PF + 3.3, x, y) for x, y in SCREW])
oring = Part.makeTorus(R_CASE + (ORING - SQUEEZE) / 2, (ORING - SQUEEZE) / 2, App.Vector(0, 0, Z_OR))       # drawn round, at its squeezed height
lid = fuse(cyl(2 * R_LID, Z_LO, Z_PF).cut(cyl(2 * PCB_R + .6, Z_LI, 0)), cyl(2 * TUBE[1], Z_LO, Z_RIM - 1.0), *[cyl(5, Z_LI - .1, Z_PR, x, y) for x, y in SCREW])
jst = box(-4.2, 4.2, -30, -16, Z_LI + .1, Z_PF + 1); jst.rotate(App.Vector(0, 0, 0), App.Vector(0, 0, 1), 45)
lid = cut(lid, cyl(2 * TUBE[0], -40, 20), box(-6.5, 6.5, -30, -20.6, -40, Z_PF + 1), jst, cyl(11, -40, Z_LI + .1, *BOOT), cyl(2, -40, Z_LI + .1, *LED),
          *[cyl(2.3, -40, 0, x, y) for x, y in SCREW], *[cyl(4.4, -40, Z_LO + 1.6, x, y) for x, y in SCREW])
screws = [fuse(cyl(3.8, Z_LO + .1, Z_LO + 1.6, x, y), cyl(1.6, Z_LO + 1.5, Z_LO + 9.6, x, y)) for x, y in SCREW]     # M2 x 8, core diameter
for n, s in (('body', body), ('lid', lid)): assert len(s.Solids) == 1, n + ' falls apart'

# --- assembly ----------------------------------------------------------------
asm = mcad.Assembly('Programming probe on the back of the joint', tolerance_mm=.05)
STILL = asm.group('Joint, cover off'); PROBE = asm.group('Programming probe'); PINS = asm.group('Spring pins', PROBE); WIRES = asm.group('Loose leads', STILL)
ID, JOINT, TOOL = {}, {}, {}
def show(k, name, shape, colour, group, ref, which=None):
    ID[k] = asm.part(name, shape, color=colour, group=group, reference=ref)
    if which is not None: which[k] = shape
show('housing', 'Housing', P['housing'][0], '#c9d3dc', STILL, True, JOINT); show('case', 'Gear case, lower end', case, '#aeb9c4', STILL, True, JOINT)
for k, n in (('board_pcb', 'Drive board'), ('board_components', 'Board components'), ('board_connectors', 'J1 and J2 headers'), ('plug_J1_input', 'J1 plug')): show(k, n, P[k][0], P[k][1], STILL, True, JOINT)
for i in (1, 2, 3): show('F%d' % i, 'Screw F %d' % i, P['screw_M1.6x5_%d' % i][0], '#5a5f66', STILL, True, JOINT)
for i, s in enumerate(phase): show('phase%d' % i, 'Phase wire, not soldered yet', s, '#d98032', WIRES, True, JOINT)
show('tongue', 'Core tube, end', tongue, '#7fc8a9', STILL, True, JOINT)
show('loose', 'Ten slip-ring leads', Part.makeCompound(loose), '#8f959c', WIRES, True, JOINT); show('crimps', 'Crimped contacts', Part.makeCompound(crimps), '#d9b45a', WIRES, True, JOINT)
show('t1', 'Ethernet pair', Part.makeCompound(t1), '#f29ac0', WIRES, True, JOINT); show('t1_plug', 'P_T1', t1_plug, '#f1ead8', WIRES, True)
show('body', 'Body, printed', body, '#e8a33d', PROBE, False, TOOL); show('lid', 'Lid, printed', lid, '#d98a2b', PROBE, False, TOOL); show('pcb', 'Probe board', big, '#2f5fa8', PROBE, False, TOOL)
if others: show('parts', 'Parts on the probe board', Part.makeCompound(others), '#3b3f46', PROBE, True, TOOL)
show('tails', 'Pin tails', Part.makeCompound(tails), '#d9b45a', PINS, True); show('oring', 'O-ring 38 x 2', oring, '#2b2e33', PROBE, True)
for k, s in pins.items(): show('pin_' + k, 'Pin ' + k, s, '#d9b45a', PINS, True, TOOL)
for i, s in enumerate(dowels): show('dowel%d' % i, 'Dowel 1.2 x 8', s, '#dfe3e8', PROBE, True, TOOL)
for i, s in enumerate(screws): show('screw%d' % i, 'Screw M2 x 8', s, '#5a5f66', PROBE, True, TOOL)
asm.ground(ID['housing'])
for k in ID:
    if k != 'housing': asm.fixed(ID['body' if k in TOOL and k != 'body' else 'housing'], ID[k])
for i in range(len(SCREW)): asm.allow_overlap(ID['body'], ID['screw%d' % i], 'self-tapping thread')
asm.allow_overlap(ID['tails'], ID['pcb'], 'soldered in')
for k in PADS: asm.allow_overlap(ID['tails'], ID['pin_' + k], 'one part')
if others: asm.allow_overlap(ID['tails'], ID['parts'], 'soldered in')
asm.allow_overlap(ID['board_connectors'], ID['plug_J1_input'], 'plugged in; the plug is drawn as a plain block')

# --- checks ------------------------------------------------------------------
def kicad(path):                # pads of a board: reference -> (x, y, diameter, layer) of its first pad
    t = open(os.path.join(mcad.context['dir'], path)).read(); res = {}
    for q in t.split('\n\t(footprint ')[1:]:
        ref = re.search(r'\(property "Reference" "([^"]+)"', q); at = re.search(r'\n\t\t\(at ([-\d.]+) ([-\d.]+)', q); pad = re.search(r'\n\t\t\(pad .*?\(size ([\d.]+)', q, re.S); lay = re.search(r'\n\t\t\(layer "([^"]+)"', q)
        if ref and at and pad: res[ref.group(1)] = (float(at.group(1)) - 150, 100 - float(at.group(2)), float(pad.group(1)), lay.group(1))
    return res
drive, probe = kicad('../hardware/compact/compact.kicad_pcb'), kicad('../hardware/probe_board/probe_board.kicad_pcb')
off = max(math.dist(drive[p][:2], c) for _, p, c, _, _ in PADS.values() if p); asm.check([ID['board_pcb']], 'Pad centres here and on the drive board differ by', round(off, 3), 'mm', off < .005 and all(drive[p][3] == 'B.Cu' for _, p, *_ in PADS.values() if p))
off = max(math.dist(probe[v[0]][:2], PIN[k]) for k, v in PADS.items()); asm.check([ID['pcb']], 'Pin centres here and on the probe board differ by', round(off, 3), 'mm', off < .005)
# Where a tip can end up, each entry the largest sideways error in mm
STACK = {'pin tail in its hole': (.55 - .406) / 2, 'drilled pin position': .05, 'pin tilt 1 degree, plunger play .03': math.sin(math.radians(1)) * (FREE - RATED) + .03, 'dowel glued in the probe board': .05,
         'dowel in the cover-screw thread, core 1.32 at most': (1.321 - 1.186) / 2, 'housing: cover holes to locating pin': .05, 'board in the housing: hole 1.55 on pin 1.4, screw holes 1.8 on 1.6': .10, 'board turned in its screw holes': .05, 'copper to holes on the drive board': .075}
WORST, RSS = sum(STACK.values()), math.sqrt(sum(v * v for v in STACK.values()))
# pad centre to the nearest bare copper of another net, measured in KiCad, and what the aim offset adds to it
NEAR = {'USB_DP': (1.55, 0), 'USB_DM': (1.41, 0), 'USB_BOOT': (.86, .1), 'SWCLK': (.72, AIM * .99), 'SWDIO': (.69, AIM * .99), 'GNDD': (.78, .15), 'GND': (1.62, 0), 'VBUS': (1.22, 0)}
for k, (ref, _, _, d, aim) in PADS.items():
    room = NEAR[k][0] + NEAR[k][1] - TIP / 2
    asm.check([ID['pin_' + k]], '%s: tip to foreign copper %.2f mm, all errors added up' % (k, room), round(WORST, 2), 'mm', room >= WORST)
    asm.check([ID['pin_' + k]], '%s: middle of the tip stays on the pad, likely error %.2f mm, room' % (k, RSS), round(d / 2 - math.hypot(*aim), 2), 'mm', d / 2 - math.hypot(*aim) >= RSS)
DZ = .15 + .1 + .1 + .16        # pin height, printed body, housing depth, board thickness
asm.check([ID['body']], 'Pin travel, least (must stay above 0.1)', round(RATED - DZ, 2), 'mm', RATED - DZ > .1); asm.check([ID['body']], 'Pin travel, most (full travel 1.397)', round(RATED + DZ, 2), 'mm', RATED + DZ < FULL)
asm.check([ID['dowel0']], 'Dowels are in their holes this long before a pin touches', round(DOWEL_IN - RATED, 2), 'mm', DOWEL_IN - RATED > 1)
asm.check([ID['body']], 'Turned to a wrong angle the key stands on the rim, pins stay clear by', round(KEY[1] - RATED, 2), 'mm', KEY[1] - RATED > .3)
tilt = 2 * GAP / (SKIRT - Z_RIM - RATED)            # most the skirt can lean when the first pin touches
asm.check([ID['body']], 'Put on leaning %.1f degrees: sideways error at the tips' % math.degrees(tilt), round((Z_BACK - Z_RIM) * tilt + .07, 2), 'mm', (Z_BACK - Z_RIM) * tilt + .07 < .35)
force = .6 * math.pi * 2 * R_CASE * .3; spring = len(PADS) * .6
asm.check([ID['oring']], 'O-ring grip %.0f N, estimated with 0.6 N/mm and friction 0.3, against %.1f N of springs' % (force, spring), round(force / spring, 1), 'times', force > 3 * spring)
# on and off along a straight line, first with loose leads, then with the J2 plug and its leads in place
def hits(d, things):
    v = 0
    for k, s in TOOL.items():
        m = moved(s, 0, 0, -d)
        for q in things:
            if m.BoundBox.intersect(q.BoundBox): v += m.common(q).Volume
    return v
steps = (0, .4, .8, 1.5, 2.5, 4, 6, 9, 12)
solid = [JOINT[k] for k in JOINT if k not in ('loose', 'crimps', 't1')]
v = sum(hits(d, solid + [JOINT[k] for k in ('loose', 'crimps', 't1')]) for d in steps); asm.check([ID['body'], ID['housing']], 'Goes on and off in a straight line, leads hanging out: overlap', round(v, 3), 'mm3', v < .005)
bent = [J['wire'](.6, [(x, 4.0, J['zb'] + .98), (*b_[n], 1.5)], (0, -k0, 0), (0, 0, k1), sides=8) for x, n, k0, k1 in table]
plugged = [P['plug_J2_output'][0], Part.makeCompound(bent)]
v = sum(hits(d, plugged) for d in steps); asm.check([ID['body'], ID['board_connectors']], 'The same with the J2 plug and its leads in place: overlap', round(v, 3), 'mm3', v < .005)
near = min(s.distToShape(plugged[0])[0] for k, s in pins.items()); asm.check([ID['pin_USB_DP']], 'Smallest gap between a pin and the J2 plug', round(near, 2), 'mm', near > .3)
for a, c, gap in (('lid', 'crimps', .3), ('lid', 't1', .5), ('pcb', 'phase0', .4), ('pcb', 'phase1', .4), ('pcb', 'phase2', .4), ('body', 'phase1', .5), ('pin_VBUS', 'board_components', .25), ('body', 'case', .15), ('body', 'plug_J1_input', .5), ('lid', 'pin_USB_DM', .5)): asm.clearance(ID[a], ID[c], gap)
asm.note('Hard stop: the body stands on the housing rim, the pins are then at their rated travel. The O-ring holds the probe, nothing has to be pressed or screwed.')
asm.note('O-ring grip and thread fit are calculated, not tried on a real joint. Pins, dowels, O-ring and screws are bought parts.')
