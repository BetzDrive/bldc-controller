"""Puts the animated 3D build steps into docs/assembly.html.

Run from the repository root after a change to cad/compact_joint.py, cad/probe_fixture.py or cad/lib:
    freecadcmd util/assembly_player/make_film.py
The document is new only if the output ends with a PLAYER line: freecadcmd hides errors and still returns 0.
Shapes come from the model, the moves of each step are written below, player.js draws them.
"""
import base64, json, math, os, re, sys, zlib
import numpy as np
import FreeCAD, MeshPart, Part
from FreeCAD import Vector as V

ROOT = os.getcwd() + '/'
HERE = ROOT + 'util/assembly_player/'
for q in ('/engine', ''): sys.path.insert(0, os.path.expanduser('~/projects/crew/plugins/mcad') + q)
import mcad
mcad.context.update(root=ROOT[:-1], dir=ROOT + 'cad'); sys.path.insert(0, ROOT + 'cad')        # for cad/lib
g = {'__name__': 'x'}
exec(compile(open(ROOT + 'cad/compact_joint.py').read(), 'compact_joint.py', 'exec'), g)
PF = {'__name__': 'x'}; src = open(ROOT + 'cad/probe_fixture.py').read()
exec(compile(src[:src.index('# --- assembly')], 'probe_fixture.py', 'exec'), PF)       # the programming probe, shapes only

# --- solid parts ------------------------------------------------------------
LIVE = ('wire_J2', 'T1_in', 'wire_phase', 'wire_out')      # these bend, so the player draws them itself
STEP_UNIT = .0025                                          # mm per count in the packed meshes
parts, blob = {}, []
def add(name, shape, colour):
    m = MeshPart.meshFromShape(Shape=shape, LinearDeflection=.04, AngularDeflection=.35)
    p, f = m.Topology; p = np.round(np.array(p) / STEP_UNIT).astype(np.int32); f = np.array(f, np.int32)
    assert len(p) < 65536 and abs(p).max() < 32768, name
    lo, hi = p.min(0) * STEP_UNIT, p.max(0) * STEP_UNIT
    parts[name] = {'c': colour, 'n': [len(p), len(f)], 'p': [round(float(v), 2) for v in (lo + hi) / 2], 'x': [0, 0, 1]}
    blob.append(np.diff(p, axis=0, prepend=0).T.astype('<i2').tobytes() + np.diff(f.ravel(), prepend=0).astype('<i4').astype('<i2').tobytes())
for k, (s, c, pl) in g['parts'].items():
    if k.startswith(LIVE): continue
    if pl: s = s.copy(); s.Placement = mcad.placement(pl if len(pl) == 7 else tuple(pl) + (1, 0, 0, 0))
    add(k, s, c)
many = Part.makeCompound; ZU = PF['Z_PR'] - 1.63         # height of the USB plug
for k, s, c in (('board_pads', many([Part.makeCylinder(d / 2, .03, V(x, y, PF['Z_BACK'] - .03)) for _, _, (x, y), d, _ in PF['PADS'].values()]), '#f0c040'), ('probe_body', PF['body'], '#e8a33d'), ('probe_lid', PF['lid'], '#d98a2b'), ('probe_pcb', PF['big'], '#2f5fa8'),
                ('probe_parts', many(PF['others']), '#3b3f46'), ('probe_pins', many(list(PF['pins'].values()) + PF['tails'] + PF['dowels']), '#d9b45a'), ('probe_oring', PF['oring'], '#2b2e33'), ('probe_screws', many(PF['screws']), '#5a5f66'),
                ('probe_usb', many([Part.makeBox(11, 14, 5.6, V(-5.5, -36.8, ZU - 2.8)), Part.makeCylinder(1.8, 26, V(0, -36.7, ZU), V(0, -1, 0))]), '#8a94a0')): add(k, s, c)
YR, ZT = g['YE'] - .7, g['ZS'] - .17        # where the Ethernet pair ends at P_T1
for i in range(6): add('contact_%d' % i, Part.makeBox(1.05, 1.0, 4, V(-.525, -.5, -.4)), '#d9b45a')
for k in parts:
    if k.startswith(('screw_low', 'screw_cap')): x, y, _ = parts[k]['p']; r = math.hypot(x, y); parts[k]['x'] = [round(x / r, 4), round(y / r, 4), 0]
parts['plug_J2_output'].update(p=[0, 4.05, -2.68], x=[1, 0, 0])
parts['T1_receptacle']['p'] = [0, round(YR, 3), round(ZT, 3)]

# --- wires: centre lines in several shapes ----------------------------------
RC = ['#3a3a40', '#8a5a30', '#d02828', '#ef8a1d', '#f0d020', '#2f9e44', '#2a5fd0', '#8a4fc0', '#8f959c', '#f4f4f4', '#f29ac0', '#8fd0f0']   # slip-ring lead colours, circuits 1 to 12
ZW, ZOUT, ZPB, ZPT = g['Z_WT'], g['Z_OUT'], g['Z_PB'], g['Z_PT']
wires = {}
def rs(pts, n):         # n points at equal steps along a line
    P = np.array(pts, float); s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]; t = np.linspace(0, s[-1], n)
    return np.c_[[np.interp(t, s, P[:, k]) for k in range(3)]].T
def bez(a, b, c, d, n=60): t = np.linspace(0, 1, n)[:, None]; a, b, c, d = (np.array(q, float) for q in (a, b, c, d)); return (1 - t)**3 * a + 3 * (1 - t)**2 * t * b + 3 * (1 - t) * t * t * c + t**3 * d
def spline(pts, n=200):
    c = Part.BSplineCurve(); c.interpolate(Points=[V(*q) for q in pts]); return np.array([c.value(c.FirstParameter + (c.LastParameter - c.FirstParameter) * k / (n - 1)) for k in range(n)])
def wire(name, colour, r, keys, **kw): wires[name] = {'c': colour, 'r': r, 'k': {k: [round(float(x), 2) for x in np.asarray(v).ravel()] for k, v in keys.items()}, **kw}
bundle, pair = g['bundle'], sorted(g['pair'], key=lambda p: -p[1])
CIRC = [0, 1, 2, 3, 4, 5, 6, 9, 8, 7]           # slip-ring circuit of J2 lead 0 to 9
J2 = [(-4.11, 8, 11, 11), (-3.39, 7, 10, 9), (-2.61, 9, 9, 10), (-1.89, 6, 9, 9), (-1.11, 1, 9, 9), (-.39, 5, 9, 9), (.39, 2, 9, 9), (1.11, 10, 6, 11), (2.25, 0, 9, 9), (3.75, 4, 8, 10)]
GROUP = [(0, 1), (2, 3), (4, 5), (6, 7), (8,), (9,)]         # leads that share a contact, pin 6 to pin 1
for i, (x, n, k0, k1) in enumerate(J2):
    tx, ty = bundle[n]; grp = next(q for q in GROUP if i in q); gi = GROUP.index(grp); cx, cy = np.mean([bundle[J2[j][1]] for j in grp], 0); ex, ey = cx * 1.35 + (tx - cx) * .6, cy * 1.35 + (ty - cy) * .6
    tube = [(tx, ty, ZW), (tx, ty, 1.5)]; line = lambda q: rs(np.vstack([tube, q]), 30); px = np.mean([J2[j][0] for j in grp]) + (x - np.mean([J2[j][0] for j in grp])) * .8
    wire('lead_%d' % CIRC[i], RC[CIRC[i]], .3, {
        'long': line([(tx, ty, -46 - (CIRC[i] % 3) * 1.5)]),
        'cut': line([(tx, ty, -5), (ex, ey, -8.4), (ex, ey, -10.2 - (gi % 2) * .4)]),
        'dry': line(bez((tx, ty, 1.5), (tx, ty, -4), (x, 3.6, -1.2), (x * 1.1, 4.1, -17))),
        'wait': line(bez((tx, ty, 1.5), (tx, ty, -5), (x * 1.5, -3.2, -2.4), (x * 1.9, -5.4, -5.6))),
        'pre': line(bez((tx, ty, 1.5), (tx, ty, -3.4), (x * 1.05, -2.6, -1.2), (x, -.2, -4.6)))}, plug=[x, k0, k1, tx, ty])
# the Ethernet pair, 110 points each
def twist(path, turns, n=110, r=.31):
    c = rs(path, n); t = np.gradient(c, axis=0); t /= np.linalg.norm(t, axis=1)[:, None]; e = np.array((1., 0, 0)); out = [[], []]
    for k in range(n):
        e = e - t[k] * (t[k] @ e); e /= np.linalg.norm(e); f = np.cross(t[k], e); a = 2 * math.pi * turns * k / (n - 1) + math.pi / 2
        for s in (0, 1): out[s].append(c[k] + (e * math.cos(a) + f * math.sin(a)) * r * (1 - 2 * s))
    return [np.array(q) for q in out]
A = (1.15, .05); top = [(*A, ZW), (*A, .5)]
lane = g['twisted'](g['T1_WAY']); final = []
for side, (px, py) in zip((1, -1), pair):
    c = Part.BSplineCurve(); c.interpolate(Points=[V(px, py, .6), V(px + .35, py, -.5)] + [V(*q) for q in lane[side]] + [V(-.4 * side, YR, ZT)], InitialTangent=V(0, 0, -1), FinalTangent=V(0, 1, 0), Scale=False)
    final.append(rs(np.vstack([[(px, py, ZW)], [tuple(c.value(c.FirstParameter + (c.LastParameter - c.FirstParameter) * k / 400)) for k in range(401)]]), 110))
lift = lambda P, h, y0: P - np.c_[np.zeros((len(P), 2)), h * np.clip((P[:, 1] - y0) / (YR - y0), 0, 1)**2 * (np.arange(len(P)) > 45)]
KP = {'flat': [rs([(px, py, ZW), (px, py, -47)], 110) for px, py in pair], 'long': twist([(*A, ZW), (*A, -47)], 9), 'cut': twist([(*A, ZW), (*A, -33)], 7),
      'dry': twist(np.vstack([top, spline([(*A, .5), (3.6, -1.2, -3.2), (8.3, .7, -3.6), (7.2, 7, -3.6), (6, 13, -4.4), (1.6, 14.4, -8), (0, 14.6, -20)])]), 9),
      'hang': twist(np.vstack([top, spline([(*A, .5), (1.4, -.4, -1.4), (4.4, -3.6, -3.8), (9, -6.6, -6.6), (15, -8, -8.4)])]), 7),
      'over': [lift(P, 7, 6) for P in final], 'final': final}
for s in (0, 1): wire('pair_%d' % s, RC[10 + s], .27, {k: v[s] for k, v in KP.items()})
UP = {'flat': (0, 1, 0), 'long': (0, 1, 0), 'cut': (0, 1, 0), 'dry': (0, 1, 0), 'hang': (.5, .1, .85), 'over': (0, .4, 1), 'final': (0, 0, 1)}
for i in range(12):         # front leads
    a = math.radians(90 - 30 * (i + 7)); u, v, x, y = 2.9 * math.cos(a), 2.9 * math.sin(a), 3.5 * math.cos(a), 3.5 * math.sin(a); z = ZOUT + 26 + (i % 3) * 1.2; b = [(u, v, ZOUT - .5), (u, v, ZOUT + .3), (x, y, ZPB)]
    wire('front_%d' % i, RC[i], .28, {'long': rs([(u, v, ZOUT - .5), (u, v, z)], 14), 'through': rs(b + [(x, y, z)], 14), 'trim': rs(b + [(x, y, ZPT + .45)], 14)})
for n, y, hx, hy, ex, ey in (('C', -3.5, -14.21, -4.81, -13.4, -4.7), ('B', .4, -14.99, .56, -14.0, .56), ('A', 3.5, -14.26, 4.65, -13.4, 4.55)):       # phase wires
    k = 15.08 / math.hypot(hx, hy); hx, hy = hx * k, hy * k; z = g['Z_MOT'] + .4; b = [(-13.9, y, z), (-13.9, y, 2.2), (hx, hy, .6)]
    wire('phase_' + n, '#d98032', .25, {'straight': rs([(-13.9, y, z), (-13.9, y, z - 14)], 24), 'bent': rs(b + [(hx, hy, z - 14)], 24), 'fold': rs(b + [(hx, hy, -1.9), (ex, ey, -1.9)], 24)})
parts_all = list(parts) + list(wires)
def ids(*pre):
    out = [k for p in pre for k in parts_all if k.startswith(p)]; assert all(any(k.startswith(p) for k in parts_all) for p in pre), pre; return list(dict.fromkeys(out))

# --- who belongs together ---------------------------------------------------
MOTOR = ids('motor_'); HOUSING = ids('housing', 'screw_M3'); SUN = ids('gear_sun', 'screw_sun'); CASE = ids('gear_case', 'screw_low')
BASE = MOTOR + ids('phase_') + HOUSING + SUN + CASE
GEARS = ids('planet_', 'gear_planet', 'carrier'); UNIT = GEARS + ids('bearing_', 'output_flange', 'screw_flange'); JOINT = BASE + UNIT + ids('screw_cap')
FRONT, REAR, PAIR, CONT = ids('front_'), ids('lead_'), ids('pair_'), ids('contact_')
OB, OS = ids('outboard_', 'solder'), ids('screw_outboard')
RING = ids('slipring_', 'core_', 'output_tube') + FRONT + REAR + PAIR + OB; RINGF = RING + CONT + ['T1_receptacle']          # the slip-ring unit, with the output board on it. Contacts and P_T1 follow their leads, so move RING only
MAG = ids('magnet_'); BOARD = ids('board_'); F_SCREWS = ids('screw_M1.6')
SPIN = ids('motor_rotor', 'gear_sun', 'screw_sun')
TURN = GEARS + ids('bearing_6705_in', 'bearing_6705_out', 'bearing_spacer', 'output_flange', 'screw_flange', 'slipring_body', 'slipring_collar', 'output_tube', 'magnet_') + FRONT
OUTPUT = OB + OS; NEXT = ids('plug_J3', 'wire_J3', 'plug_J4', 'T1_next', 'T1_cable_next')
TURN_ALL = TURN + OUTPUT + NEXT
SHELL = ids('housing', 'gear_case', 'bearing_cap', 'bearing_6705', 'output_flange', 'back_cover', 'screw_low', 'screw_cap', 'screw_flange', 'screw_cover'); TUBE = SHELL + ids('carrier', 'bearing_spacer', 'motor_', 'gear_sun', 'heat_pad', 'screw_sun', 'screw_M3')

# --- the film ---------------------------------------------------------------
now, steps, beats, track, cur, seen = 0., [], [], {}, {}, set()
START = {'o': (0, 0, 0), 'r': 0, 'a': 0}
def put(k, ch, t0, t1, to):
    d = cur.setdefault(k, {}); old = d.get(ch, START.get(ch, 0 if ch == 'v' else None))
    if old == to: return
    if old is None: old = to
    seg = track.setdefault(k, {}).setdefault(ch, [])
    seg.append([round(t0, 2), round(t1, 2), old, to]); d[ch] = to
def pose(names, at=None, **kw):         # jump, used while a part is out of sight
    for k in names:
        for ch, to in kw.items():
            if ch == 'k' and k not in wires: continue
            put(k, ch, now if at is None else at, (now if at is None else at) + .01, to)
def scene(names, cut=False):          # show exactly these parts; cut: the others are gone at once
    for k in parts_all:
        want = 1 if k in names else 0
        if want != (k in seen): put(k, 'v', now, now + (.01 if cut and not want else .35), want); (seen.add if want else seen.discard)(k)
def show(names): scene(seen | set(names))
def hide(names): scene(seen - set(names))
def move(names, t0, t1, **kw):          # seconds from the start of the beat
    for k in names:
        for ch, to in kw.items():
            if ch == 'k' and k not in wires: continue
            put(k, ch, now + t0, now + t1, to)
def one_by_one(names, t0, dt, order=None, lag=.6, **kw):
    for i, j in enumerate(order or range(len(names))): move([names[j]], t0 + i * dt * lag, t0 + i * dt * lag + dt, **kw)
def cam(az, el, side, z=0., half=30., wide=30., lie=False, jump=False):      # half height and half width to show, in mm
    a, e = math.radians(az), math.radians(el); d = np.array((math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), side * math.sin(e))); u = np.array((0, 0, side), float)
    if lie: u = np.cross((0, 0, 1.), -d)
    r = np.cross(u, d); r /= np.linalg.norm(r); u = np.cross(d, r); return [[round(float(q), 4) for q in w] for w in (r, u, d)] + [[0, 0, z], half, wide, int(lie), int(jump)]
def step(n, cut=0): steps.append({'n': n, 't': round(now, 2), 'cs': cut or 1}); step.lab = steps[-1].setdefault('l', [])
def label(to, title, sub='', a=0, b=99): step.lab.append([to if isinstance(to, str) else [to[0], [round(q, 2) for q in to[1]]], title, sub, a, b])
def beat(d, li, cm=None, cut=0, hi=()):
    global now
    beats.append({'t': round(now, 2), 's': len(steps) - 1, 'li': li, 'cut': cut, **({'cam': cm} if cm else {}), **({'hi': ids(*hi)} if hi else {})}); now += d
UPS, DN, up, dn = 1, -1, lambda z: (0, 0, z), lambda z: (0, 0, -z)
def screws(names, d, t0, dt=.9, order=None, lag=.6):
    one_by_one(names, t0, dt, order, lag, o=(0, 0, 0), a=0)
def ready(names, o): pose(names, o=o, a=-1080)
def out(names, d):          # radial screws, d mm away from the case
    for k in names: ready([k], tuple(round(d * q, 2) for q in parts[k]['x']))
def turning(t0, t1, turns, names=TURN_ALL):     # the joint turns: sun 4 times as fast, planets roll in the ring
    move(names, t0, t1, r=360 * turns); move(SPIN, t0, t1, r=1440 * turns)
    for i in range(4): move(['gear_planet_%d' % i], t0, t1, a=-1080 * turns)
def upright(at):            # whole turns are over: count from zero again
    pose(TURN_ALL + SPIN, at=at, r=0); pose(ids('gear_planet'), at=at, a=0)

step(1); scene(BOARD); pose(ids('plug_J1', 'wire_J1'), o=(0, 14, 0)); show(ids('plug_J1', 'wire_J1')); top_ = cam(-90, 58, UPS, 0, 19, 24)
label('plug_J1', 'J1', 'power and RS-485', 0, 1); label('board_encoder', 'Encoder', 'faces the motor', 0, 1); label('board_pads', 'Pads for the probe', 'on the back', 2, 2)
move(ids('plug_J1', 'wire_J1'), .8, 2, o=(0, 0, 0)); beat(3, 0, top_); beat(2.4, 1); beat(3.2, 2, cam(-90, 62, DN, 0, 19, 24), hi=['board_pads'])

step(2); w_ = cam(130, 38, DN, 0, 22, 26, jump=True); scene(MOTOR, True); pose(ids('phase_'), k='straight', o=dn(9)); show(ids('phase_'))
label('phase_B', 'Phase wires', '0.5 mm, 14 mm long'); label('motor_stator', 'GL30 motor', 'back side up')
beat(2.2, 0, w_); one_by_one(ids('phase_'), .1, 1, o=(0, 0, 0)); beat(3, 1)

step(3); pose(['housing'], o=dn(20)); ready(ids('screw_M3'), dn(32)); show(['housing'])
label('housing', 'Housing'); label('screw_M3x4_0', 'Screw A', 'with threadlocker', 2); label('phase_B', 'Phase wires', 'through the window')
beat(2.4, 0, cam(130, 38, DN, -9, 30, 30), hi=['housing']); move(['housing'], .1, 2.2, o=(0, 0, 0)); beat(2.8, 1); show(ids('screw_M3')); screws(ids('screw_M3'), 0, .3, 1.3); beat(2.8, 2)

step(4); pose(['gear_sun'], o=up(14)); ready(ids('screw_sun'), up(24)); show(SUN)
label('gear_sun', 'Sun gear', '28 teeth'); label('screw_sun', 'Screw B', 'four times'); label('motor_rotor', 'Motor', 'this half turns')
move(['gear_sun'], 1.4, 2.8, o=(0, 0, 0)); beat(3.2, 0, cam(50, 34, UPS, 22, 30, 30)); screws(ids('screw_sun'), 0, .1, 1.1, (0, 2, 1, 3)); beat(3.4, 1)

step(5); pose(['gear_case'], o=up(46)); out(ids('screw_low'), 10); show(['gear_case'])
label('gear_case', 'Gear case', 'ring gear inside'); label('screw_low', 'Screw D', 'four times, from outside', 1); label('gear_sun', 'Sun gear', '', 0, 0)
move(['gear_case'], .8, 3, o=(0, 0, 0)); beat(3.4, 0, cam(50, 26, UPS, 36, 52, 34)); show(ids('screw_low')); screws(ids('screw_low'), 0, .3, 1); beat(3, 1, cam(50, 26, UPS, 20, 34, 34))

step(6); c6 = cam(50, 34, DN, 16, 28, 28, jump=True); PINS, PLN, PBR = ids('planet_pin'), ids('gear_planet'), ids('planet_bearing'); scene(['carrier'], True); pose(PINS, o=dn(10)); pose(PLN, o=dn(15)); pose(PBR, o=dn(25)); show(PINS)
label('carrier', 'Planet carrier'); label('planet_pin', 'Pin', 'collar goes on the carrier', 0, 1); label('gear_planet', 'Planet gear', '28 teeth', 1); label('planet_bearing', 'Two MR63ZZ bearings', 'in each planet', 1, 1)
one_by_one(PINS, .7, .8, o=(0, 0, 0)); beat(3, 0, c6); show(PLN + PBR); one_by_one(PBR, .7, .9, o=dn(15)); beat(3.2, 1); 
for i in range(4): move([PLN[i], PBR[i]], .1 + i * .5, 1.2 + i * .5, o=(0, 0, 0))
beat(3.2, 2)

step(7); B1, CAP, SPA, B2, FL, FS = ids('bearing_6705_in'), ids('bearing_cap'), ids('bearing_spacer'), ids('bearing_6705_out'), ids('output_flange'), ids('screw_flange')
for q, h in ((B1, 14), (CAP, 16), (SPA, 14), (B2, 16), (FL, 16)): pose(q, o=up(h))
ready(FS, up(24)); label('bearing_6705_in', 'Bearing 6705', 'first one', 1, 1); label('bearing_cap', 'Bearing cap', 'small holes toward the gears', 2, 3); label('bearing_spacer', 'Spacer', 'between the inner rings', 3, 3); label('bearing_6705_out', 'Bearing 6705', 'second one', 3, 3); label('output_flange', 'Output flange', '', 4); label('screw_flange', 'Screw C', 'four times', 4); label('gear_planet', 'Planet gears', 'hang free'); label('carrier', 'Planet carrier', '', 0, 1)
beat(2.4, 0, cam(50, 30, UPS, 38, 29, 30)); show(B1); move(B1, .3, 1.6, o=(0, 0, 0)); beat(2, 1); show(CAP); move(CAP, .3, 1.6, o=(0, 0, 0)); beat(2, 2)
show(SPA + B2); move(SPA, .3, 1.3, o=(0, 0, 0)); move(B2, 1.2, 2.5, o=(0, 0, 0)); beat(2.9, 3)
show(FL); move(FL, .3, 1.5, o=(0, 0, 0)); beat(1.7, 4); show(FS); screws(FS, 0, .3, 1, (0, 2, 1, 3)); beat(3.2, 4)

step(8); pose(BASE, o=dn(30)); out(ids('screw_cap'), 10); show(BASE); pose(CAP, r=0); c8 = cam(-75, 20, DN, 2, 47, 34)
label('gear_case', 'Gear case', 'drawn cut open', 0, 2); label('gear_case', 'Gear case', '', 3, 3); [label(q, w, '', a, b) for q, w in (('gear_sun', 'Sun gear'), ('gear_planet', 'Planet gears')) for a, b in ((0, 2), (4, 4))]; label('output_flange', 'Output flange', 'stands on the table'); label('bearing_cap', 'Bearing cap', '', 1, 1); label('screw_cap', 'Screw D', 'four times, from outside', 3, 3)
beat(2.6, 0, c8, 1, hi=['gear_sun', 'gear_planet']); move(CAP, .1, .8, r=-24); move(CAP, .9, 2, r=0); beat(2.3, 1, None, 1, hi=['bearing_cap'])
move(BASE, .1, 2.6, o=(0, 0, 0)); [move(ids('motor_', 'phase_', 'housing', 'screw_M3', 'gear_case', 'screw_low'), t, t + .3, r=a) for t, a in ((1.2, 3), (1.5, -3), (1.8, 2), (2.1, 0))]; beat(3, 2, None, 1)
show(ids('screw_cap')); screws(ids('screw_cap'), 0, .3, 1); beat(3, 3, cam(-75, 20, DN, 18, 32, 32)); turning(.2, 6.2, 1, TURN); beat(6.5, -1, None, 1); upright(now - .1)

step(9); STUB, TUBE1, COUP, TUBE2, COLL = ['slipring_body', 'slipring_stub'], ['core_tube'], ['core_coupler'], ['output_tube'], ['slipring_collar']; scene(STUB + FRONT + REAR + PAIR, True); pose(REAR, k='long'); pose(PAIR, k='flat'); pose(FRONT, k='long'); pose(TUBE1, o=dn(82)); pose(COUP, o=dn(80)); pose(TUBE2, o=dn(80)); pose(COLL, o=up(34)); c9 = cam(50, 14, UPS, 6, 14, 64, True, True)
label('slipring_body', 'Slip ring', 'this part turns'); label('pair_0', 'Ethernet pair', 'pink and light blue', 0, 0); label('core_tube', 'Core tube', '4.5 / 4.0 mm', 1, 2); label('core_coupler', 'Coupler', '', 1, 2); label('output_tube', 'Output tube', '5.5 / 5.0 mm', 3); label('slipring_collar', 'Collar', 'ear at the orange lead', 4); label('front_', 'Front leads', 'leave them long'); label('lead_', 'Rear leads', 'all twelve', 0, 0)
move(PAIR, .8, 2.6, k='long'); beat(3, 0, c9, hi=['pair_']); show(TUBE1 + COUP); move(TUBE1, .3, 3, o=dn(16)); move(COUP, .1, 2.8, o=dn(7)); beat(3.4, 1); move(COUP, .1, 1.2, o=(0, 0, 0)); move(TUBE1, .9, 2.2, o=(0, 0, 0)); beat(2.6, 2); show(TUBE2); move(TUBE2, .3, 3, o=(0, 0, 0)); beat(3.4, 3)
show(COLL); move(COLL, .3, 2, o=(0, 0, 0)); beat(3, 4, cam(140, 24, UPS, 30, 22, 28))

step(10); PCB = ids('outboard_'); CL = ['screw_outboard_M2x5_0']; pose(PCB, o=up(34)); ready(CL, up(22)); c10 = cam(140, 32, UPS, 42, 22, 24)
label('front_', 'Front leads', 'one per hole', 0, 2); label('outboard_pcb', 'Output board', '', 1); label('slipring_collar', 'Collar', 'its ear carries the board', 1); label('screw_outboard', 'Screw E', 'only as a clamp', 2, 2); label('outboard_connectors', 'J3 and J4', '', 1); label('solder', 'Solder joints', 'trimmed to 0.5 mm', 3)
beat(2.4, 0, c10, hi=['front_']); show(PCB); move(FRONT, .1, 1, k='through'); move(PCB, 1, 3.4, o=up(12)); beat(3.7, 1); move(PCB, .1, 1.3, o=(0, 0, 0)); beat(1.4, 2); show(CL); screws(CL, 0, .2, 1.1); beat(2, 2)
show(['solder']); move(FRONT, .8, 1.8, k='trim'); beat(2.8, 3, cam(140, 50, UPS, 41, 16, 20), hi=['solder']); move(CL, .1, 1, o=up(22), a=-1080); beat(1.1, 3); hide(CL); beat(.5, 3)

step(11, 2); scene(JOINT, True); pose(RING, o=up(80)); ready(OS, up(100)); pose(BOARD + ids('plug_J2'), o=dn(36)); c11 = cam(130, 40, DN, -8, 27, 30, jump=True)
label('phase_B', 'Phase wires', 'bend outward a little', 0, 0); label('board_pcb', 'Drive board', '', 1, 4); label('plug_J2', 'Empty J2 plug', '', 1, 3); label('lead_5', 'J2 leads', 'mark at the plug edge', 2, 2); label('pair_1', 'Ethernet pair', 'mark at the pocket', 3, 3)
move(ids('phase_'), 1, 2, k='bent'); beat(2.6, 0, c11, hi=['phase_']); show(RING + OS); move(RING, .3, 2.2, o=(0, 0, 0)); move(OS, .5, 2.6, o=(0, 0, 0), a=0); show(BOARD + ids('plug_J2')); move(BOARD + ids('plug_J2'), 2.2, 4, o=(0, 0, 0)); beat(4.4, 1, cam(130, 40, DN, -14, 34, 30))
move(REAR, .2, 1.8, k='dry'); beat(2.6, 2, cam(118, 48, DN, -8, 23, 26)); move(PAIR, .2, 2, k='dry'); beat(2.8, 3); move(REAR, 0, .9, k='long'); move(PAIR, 0, .9, k='long'); move(BOARD + ids('plug_J2'), .9, 1.9, o=dn(44)); move(OS, 1, 2, o=up(100), a=-1080); move(RING, 1.3, 2.5, o=up(80)); beat(2.7, 4, cam(130, 40, DN, -14, 34, 30))
pose(RING, o=(0, 0, 0)); scene(RING, True); pose(CONT, o=dn(9)); pose(['T1_receptacle'], o=dn(9)); cl = cam(-25, 14, UPS, -13, 9, 27, True, True)
label('contact_', 'Six contacts', 'drawn as plain blocks', 6); label('T1_receptacle', 'P_T1', 'soldered to the pair', 7); label('core_tube', 'Core tube', '', 5); label('output_tube', 'Output tube', '', 5); label('pair_0', 'Ethernet pair', '', 5, 6)
move(REAR, 1.2, 2.6, k='cut'); beat(3, 5, cl); show(CONT); one_by_one(CONT, .3, .8, o=(0, 0, 0)); beat(3.4, 6); move(PAIR, .1, 1.1, k='cut'); show(CONT + ['T1_receptacle']); move(['T1_receptacle'], 1.2, 2.4, o=(0, 0, 0)); beat(3.2, 7)

step(12, 2); scene(JOINT + RINGF, True); pose(RING, o=up(66)); ready(OS, up(26)); c12 = cam(50, 24, UPS, 56, 72, 44, jump=True)
label('slipring_body', 'Slip ring'); label('T1_receptacle', 'P_T1', 'goes first', 0, 2); label('contact_', 'Contacts', 'follow', 1, 2); label('output_flange', 'Output flange', '', 0, 1); label('output_tube', 'Output tube', '', 0, 1); label('outboard_pcb', 'Output board', 'comes with it', 0, 1); label('slipring_collar', 'Collar', 'sets the depth', 1, 3); label('screw_outboard', 'Screw E', 'twice', 3)
beat(2.4, 0, c12, 2); move(RING, .1, 4, o=up(10)); beat(4.2, 1, None, 2); move(RING, .1, 2, o=(0, 0, 0)); beat(2.6, 2, cam(50, 30, UPS, 36, 30, 30), 2); show(OS); screws(OS, 0, .3, 1.1); beat(2.4, 3, cam(140, 48, UPS, 41, 22, 26))

step(13, 2); HOLD, RM = ['magnet_holder'], ids('magnet_N', 'magnet_S'); pose(HOLD, o=dn(43)); pose(RM, o=dn(54)); show(MAG); c13 = cam(130, 34, DN, -17, 40, 32)
label('magnet_N', 'Ring magnet', '9 × 6 × 2 mm'); label('magnet_holder', 'Magnet holder', '', 0, 1); label('T1_receptacle', 'P_T1', 'goes through first', 0, 1); label('contact_', 'Contacts', 'follow one after another', 0, 1); label('output_tube', 'Output tube', '', 1)
move(RM, 1.4, 2.6, o=dn(43)); beat(3, 0, c13); move(MAG, .1, 3.2, o=(0, 0, 0)); beat(3.6, 1); beat(2, 2, cam(130, 40, DN, -11, 29, 28), hi=['magnet_'])

step(14, 2); pose(BOARD, o=dn(50)); ready(F_SCREWS, dn(26)); label('phase_B', 'Phase wires', '', 0, 3); label('phase_B', 'Phase wires', 'solder them now', 4, 4); label('board_pcb', 'Drive board', 'top side down', 1, 3); label('T1_receptacle', 'P_T1', 'goes through first', 0, 2); label('contact_', 'Contacts', 'follow', 1, 2); label(['housing', (12.61, -2.22, -1)], 'Locating pin', 'goes into hole H4', 0, 2); label('screw_M1.6', 'Screw F', 'three times', 3, 3)
beat(2, 0, cam(130, 40, DN, -12, 30, 28), hi=['phase_']); show(BOARD); move(BOARD, .3, 2.8, o=dn(16)); beat(3, 1, cam(130, 38, DN, -16, 38, 32)); move(BOARD, .1, 1.7, o=(0, 0, 0)); beat(2.2, 2); show(F_SCREWS); screws(F_SCREWS, 0, .3, 1.1); beat(2.9, 3, cam(130, 42, DN, -8, 25, 26)); move(ids('phase_'), .8, 2.2, k='fold'); beat(3, 4, cam(175, 50, DN, -3, 18, 22), hi=['phase_'])
PROBE = [k for k in ids('probe_') if k != 'probe_usb']; USB = ['probe_usb']; pose(PROBE, o=dn(50)); pose(USB, o=(0, -18, 0))
label('probe_body', 'Probe', 'pins toward the joint', 5, 9); label('T1_receptacle', 'P_T1', 'through the tube in the lid', 5, 5); label('probe_usb', 'USB-C', 'power and data', 7, 8); label(['probe_parts', (16.2, .5, PF['Z_PR'] - 4.3)], 'BOOT', 'hold while plugging in', 7, 7); label('output_flange', 'Output flange', 'turn it by hand', 8, 8); label('plug_J1', 'J1', '12 V from the bench supply', 9, 9); label('output_flange', 'Output flange', 'turns once each way', 10, 10)
show(PROBE); move(PROBE, .3, 2.8, o=dn(18)); beat(3.2, 5, cam(130, 34, DN, -18, 44, 34)); move(PROBE, .2, 1.8, o=(0, 0, 0)); beat(2.6, 6, cam(130, 36, DN, -10, 34, 32))
show(USB); move(USB, 1.2, 2.4, o=(0, 0, 0)); beat(3.4, 7, cam(-60, 42, DN, -8, 34, 38)); turning(.6, 5.6, 1, TURN + OUTPUT); beat(6, 8, cam(-60, 14, UPS, 14, 40, 44), 2); upright(now - .1)
IN1 = ids('plug_J1', 'wire_J1'); pose(IN1, o=(0, 16, 0)); show(IN1); move(IN1, 1, 2.2, o=(0, 0, 0)); beat(3, 9, cam(60, 30, DN, -4, 34, 38))
turning(.6, 3.6, 1, TURN + OUTPUT); turning(4, 7, 0, TURN + OUTPUT); beat(7.4, 10, cam(50, 14, UPS, 14, 40, 44), 2)
move(USB, .1, 1, o=(0, -18, 0)); move(IN1, .1, 1, o=(0, 16, 0)); beat(1.1, 11, cam(130, 34, DN, -18, 44, 34)); hide(USB + IN1); move(PROBE, .1, 2, o=dn(50)); beat(2.2, 11); pose(PROBE + USB, at=now + .5, o=(0, 0, 0)); hide(PROBE); beat(1.2, 11, cam(130, 42, DN, -8, 25, 26))

step(15, 2); PL = ids('plug_J2'); pose(PL, o=(0, -4.05, -20), a=-90); c15 = cam(128, 44, DN, -6, 19, 24)
label('T1_receptacle', 'P_T1', 'hangs out of the way', 0, 4); label('T1_receptacle', 'P_T1', '', 5); label('plug_J2', 'J2 plug', 'upright, opening up', 1, 2); label('plug_J2', 'J2 plug', '', 3); label('board_connectors', 'J2 on the board', '', 0, 2); label('contact_5', 'Last contact', 'purple lead, pin 1', 2, 2); label('lead_0', 'Black lead', '48 V, pin 6', 1, 7); label('pair_1', 'Ethernet pair', 'at 3 o\'clock, past J2', 5, 7)
move(PAIR, .8, 2.4, k='hang'); move(REAR, .8, 2.4, k='wait'); beat(2.8, 0, c15); show(PL); move(PL, .3, 1.7, o=(0, -4.05, round(-9 + 2.68, 2))); beat(2.1, 1)
for i, grp in enumerate(GROUP):
    w = ['lead_%d' % CIRC[j] for j in grp]; move(w, .1 + i * 1.0, .6 + i * 1.0, k='pre'); move(w, .6 + i * 1.0, 1.05 + i * 1.0, k='P')
beat(6.4, 2); move(PL, .2, 1.8, o=(0, -4.3, 0), a=0); move(PL, 2, 3, o=(0, 0, 0)); beat(3.4, 3); beat(1.6, 4, None, 0, hi=['lead_'])
c15b = cam(100, 62, DN, -3, 19, 22); move(PAIR, .6, 2.6, k='over'); beat(3, 5, c15b); move(PAIR, .1, 1.6, k='final'); beat(2.2, 6); beat(1.8, 7, None, 0, hi=['T1_receptacle'])

step(16, 2); PAD, COV, CS = ['heat_pad'], ['back_cover'], ids('screw_cover'); pose(PAD, o=dn(16)); pose(COV, o=dn(20)); ready(CS, dn(30)); label('heat_pad', 'Heat pad', 'over the transistors', 0, 1); label('back_cover', 'Back cover', 'aluminium, 1 mm', 1); label('core_tube', 'Tongue', 'at 6 o\'clock', 2, 2); label('screw_cover', 'Screw G', 'three times', 3)
show(PAD); move(PAD, .5, 1.9, o=(0, 0, 0)); beat(2.4, 0, cam(130, 38, DN, -6, 25, 26)); show(COV); beat(2, 1, cam(130, 36, DN, -10, 30, 28), hi=['back_cover']); move(TUBE1, .2, 1, r=14); move(TUBE1, 1, 1.8, r=0); beat(2.1, 2, None, 0, hi=['core_tube']); move(COV, .1, 1.4, o=(0, 0, 0)); beat(1.5, 3); show(CS); screws(CS, 0, .3, 1.1); beat(3, 3)

step(17, 1); IN1, INT = ids('plug_J1', 'wire_J1'), ids('plug_T1', 'T1_cable+', 'T1_cable-', 'T1_cable_prev'); pose(IN1 + INT + NEXT, o=(0, 16, 0)); c17 = cam(50, 24, UPS, 20, 32, 32); label('plug_J1', 'J1', 'from the last joint', 0, 0); label('plug_J1', 'J1', 'from the last joint', 4); label('output_flange', 'Output flange', 'your enclosure bolts here', 1, 3); label('gear_planet', 'Planet gears', '', 1, 2); label('gear_sun', 'Sun gear', 'four times as fast', 1, 2); label('plug_T1', 'P_T1', 'Ethernet, from the last joint', 4, 4); label('plug_J3', 'J3', 'to the next joint', 4, 4); label('plug_J4', 'J4', 'Ethernet, to the next joint', 4, 4)
show(IN1); move(IN1, .8, 2, o=(0, 0, 0)); beat(2.6, 0, c17); turning(.1, 6.9, 1); beat(4, 1, None, 1); beat(3, 2, None, 1); upright(now - .05); beat(2.2, 3, None, 0, hi=['output_flange'])
show(INT + NEXT); move(INT, .4, 1.5, o=(0, 0, 0)); move(ids('plug_J3', 'wire_J3'), 1.2, 2.3, o=(0, 0, 0)); move(ids('plug_J4', 'T1_next', 'T1_cable_next'), 1.9, 3, o=(0, 0, 0)); beat(3.6, 4); turning(.3, 7, 1); beat(7.6, -1, cam(50, 30, UPS, 20, 32, 32)); upright(now + 5)

# --- checks: every numbered line of the written steps gets its moment, and every part ends in its place
doc = open(ROOT + 'docs/assembly.html').read()
for i, s in enumerate(steps):
    card = doc[doc.index('data-crew-id="step-%d"' % s['n']):]; card = card[:card.index('</article>')]
    want = sum(q.count('<li>') for q in re.findall(r'<ol[ >].*?</ol>', card, re.S)); have = sorted({b['li'] for b in beats if b['s'] == i and b['li'] >= 0}); assert have == list(range(want)), ('step', s['n'], 'text lines', want, 'film', have)
for k in parts_all:
    assert k in seen or k.startswith('probe_'), ('never shown at the end', k); d = cur.get(k, {}); assert tuple(d.get('o', (0, 0, 0))) == (0, 0, 0) and d.get('a', 0) == 0 and d.get('r', 0) == 0, (k, d)

# --- write ------------------------------------------------------------------
cs = lambda o: json.dumps(o, separators=(',', ':'), ensure_ascii=False).replace('</', '<\\/')
meta = {'unit': STEP_UNIT, 'end': round(now, 2), 'parts': parts, 'wires': wires, 'steps': steps, 'beats': beats, 'track': track, 'up': UP, 'cuts': [[], SHELL, TUBE],
        'contacts': [['lead_%d' % CIRC[j] for j in grp] for grp in GROUP], 'plugz': -2.67}
plain = b''.join(blob) + cs(meta).encode(); data = base64.b64encode(zlib.compress(plain, 9)).decode()
size = sum(p['n'][0] * 6 + p['n'][1] * 6 for p in parts.values())
js = open(HERE + 'player.js').read()
new = '<script id="asm-data" type="text/plain" data-meta="%d %d">%s</script>\n<script id="asm-player">\n%s</script>\n' % (size, len(plain), data, js)
doc = re.sub(r'<script id="asm-data".*?</script>\s*<script id="asm-player">.*?</script>\s*', '', doc, flags=re.S)
assert doc.count('</body>') == 1 and 'content="scripted"' in doc and 'id="asm3d"' in doc
doc = doc.replace('</body>', new + '</body>')
open(ROOT + 'docs/assembly.html', 'w').write(doc)
print('PLAYER %d parts, %d triangles, %d wires, %.0f s, data %d KB, doc %d KB' % (len(parts), sum(p['n'][1] for p in parts.values()), len(wires), now, len(data) // 1024, len(doc.encode()) // 1024))
