#!/usr/bin/env python3
"""Write simple STEP (AP214) models made of coloured axis-aligned boxes, for parts with no vendor/KiCad 3D model.

Dimensions come from the part's datasheet (see MODELS below). Units: mm. Origin at the footprint origin,
Z = 0 on the board surface. Usage: python3 make_boxes_step.py   (writes every model next to this script)
"""
import os, time

MODELS = {
    # Abracon AOTA-B201610S (L1 on compact, AOTA-B201610S3R3-101-T): datasheet "Mechanical Specifications",
    # rev 7/23/2025: body 2.00 x 1.60 mm, height 1.00 max; bottom terminals 0.60 mm long at each end, full width.
    'L_Abracon_AOTA-B201610.step': [
        # (x0, y0, z0, x1, y1, z1, rgb)
        (-1.00, -0.80, 0.05, 1.00, 0.80, 1.00, (0.16, 0.16, 0.18)),     # molded body
        (-1.00, -0.80, 0.00, -0.40, 0.80, 0.05, (0.80, 0.80, 0.78)),    # terminal 1
        (0.40, -0.80, 0.00, 1.00, 0.80, 0.05, (0.80, 0.80, 0.78)),      # terminal 2
    ],
    # Molex Pico-Lock 504050-0691 (J1/J2 on compact): outline from the KiCad 10 footprint fab layer (12.75 x 6.10 mm,
    # open mouth |x| < 4.425), 2.00 mm high per Molex; wall thicknesses and tails are approximate. +y (model) = pin side.
    'Molex_Pico-Lock_504050-0691.step': [
        (-6.375, -3.315, 0.00, -4.425, 2.785, 2.00, (0.90, 0.88, 0.80)),      # left latch block
        (4.425, -3.315, 0.00, 6.375, 2.785, 2.00, (0.90, 0.88, 0.80)),        # right latch block
        (-4.425, 1.700, 0.25, 4.425, 2.785, 2.00, (0.90, 0.88, 0.80)),        # rear wall, contact tails pass below
        (-4.425, -1.315, 1.60, 4.425, 1.700, 2.00, (0.90, 0.88, 0.80)),       # roof
        (-4.425, -1.315, 0.15, 4.425, 1.700, 0.40, (0.90, 0.88, 0.80)),       # floor
    ] + [(x - 0.15, 0.500, 0.90, x + 0.15, 2.785, 1.10, (0.80, 0.68, 0.30)) for x in (-3.75, -2.25, -0.75, 0.75, 2.25, 3.75)]
      + [(x - 0.15, 2.785, 0.00, x + 0.15, 3.200, 0.20, (0.80, 0.68, 0.30)) for x in (-3.75, -2.25, -0.75, 0.75, 2.25, 3.75)]
      + [(x - 0.45, -3.100, 0.00, x + 0.45, -1.700, 0.20, (0.80, 0.80, 0.78)) for x in (-6.60, 6.60)],
    # Hirose DF52-2S-0.8H(21) (J4 on output_board): body 3.8 x 2.77 mm from the KiCad 10 footprint fab layer, 1.75 mm high
    # per Hirose MKT-E-14019F; wall thicknesses, tails and tabs are approximate. +y (model) = pin side.
    'Hirose_DF52-2S-0.8H.step': [
        (-1.900, -1.510, 0.02, -1.550, 1.260, 1.72, (0.90, 0.88, 0.80)),      # left wall
        (1.550, -1.510, 0.02, 1.900, 1.260, 1.72, (0.90, 0.88, 0.80)),        # right wall
        (-1.550, 0.360, 0.02, 1.550, 1.260, 1.72, (0.90, 0.88, 0.80)),        # rear wall
        (-1.550, -1.510, 1.50, 1.550, 0.360, 1.72, (0.90, 0.88, 0.80)),       # roof
        (-1.550, -1.510, 0.02, 1.550, 0.360, 0.30, (0.90, 0.88, 0.80)),       # floor
    ] + [(x - 0.10, 1.260, 0.00, x + 0.10, 1.560, 0.17, (0.80, 0.68, 0.30)) for x in (-0.40, 0.40)]
      + [(sx * 1.975 - 0.075, -1.510, 0.00, sx * 1.975 + 0.075, -0.110, 0.17, (0.80, 0.80, 0.78)) for sx in (-1, 1)],
    # Korean Hroparts TYPE-C-31-M-12 (J1 on probe_board): shell 8.94 x 7.35 x 3.26 mm. -y (model) = opening.
    'USB_C_HRO_TYPE-C-31-M-12.step': [(-4.47, -3.65, 0.00, 4.47, 3.70, 3.26, (0.75, 0.76, 0.78))],
    # JST SM03B-SRSS-TB (J2 on probe_board): body 5.0 x 4.25 mm from the KiCad footprint fab layer, 2.95 mm high. -y (model) = opening.
    'JST_SM03B-SRSS-TB.step': [(-2.50, -2.575, 0.00, 2.50, 1.675, 2.95, (0.90, 0.88, 0.80))],
    # SOT-23-6 (U1, U2 on probe_board): body 1.6 x 2.9 mm, 1.45 mm high at most, leads to 2.8 mm.
    'SOT-23-6.step': [(-0.80, -1.45, 0.05, 0.80, 1.45, 1.45, (0.16, 0.16, 0.18)), (-1.40, -1.20, 0.00, 1.40, 1.20, 0.15, (0.80, 0.80, 0.78))],
    # C&K PTS645SM43SMTR92 (SW1 on probe_board): body 6 x 6 mm, 4.3 mm to the top of the 3.5 mm round button (drawn square).
    'SW_PTS645SM43SMTR92.step': [(-3.00, -3.00, 0.00, 3.00, 3.00, 3.45, (0.16, 0.16, 0.18)), (-1.75, -1.75, 3.45, 1.75, 1.75, 4.30, (0.30, 0.30, 0.32))],
    # TI DRB0008B VSON-8 (U12/U13 on compact, THVD2450DRBR): datasheet drawing 4218876/A, 3.0 x 3.0 x 1.0 max.
    'VSON-8_3x3mm.step': [
        (-1.50, -1.50, 0.05, 1.50, 1.50, 0.95, (0.12, 0.12, 0.13)),
        (-0.825, -1.20, 0.00, 0.825, 1.20, 0.05, (0.80, 0.80, 0.78)),
    ] + [(sx * 1.30 - 0.20, y - 0.15, 0.00, sx * 1.30 + 0.20, y + 0.15, 0.05, (0.80, 0.80, 0.78))
         for sx in (-1, 1) for y in (-0.975, -0.325, 0.325, 0.975)],
}


class Step:
    def __init__(self):
        self.lines, self.n = [], 0

    def add(self, s):
        self.n += 1
        self.lines.append('#%d=%s;' % (self.n, s))
        return '#%d' % self.n

    def pt(self, x, y, z): return self.add('CARTESIAN_POINT(\'\',(%.6f,%.6f,%.6f))' % (x, y, z))
    def dr(self, x, y, z): return self.add('DIRECTION(\'\',(%.6f,%.6f,%.6f))' % (x, y, z))


def box(st, x0, y0, z0, x1, y1, z1):
    """Closed B-rep box; faces wound counter-clockwise seen from outside."""
    V = [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0), (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]
    vp = [st.add('VERTEX_POINT(\'\',%s)' % st.pt(*v)) for v in V]
    edges = {}
    def edge(a, b):
        if (a, b) in edges: return edges[(a, b)], '.T.'
        if (b, a) in edges: return edges[(b, a)], '.F.'
        (ax, ay, az), (bx, by, bz) = V[a], V[b]
        d = (bx - ax, by - ay, bz - az); L = sum(c * c for c in d) ** 0.5
        line = st.add('LINE(\'\',%s,%s)' % (st.pt(ax, ay, az), st.add('VECTOR(\'\',%s,%.6f)' % (st.dr(*[c / L for c in d]), L))))
        edges[(a, b)] = st.add('EDGE_CURVE(\'\',%s,%s,%s,.T.)' % (vp[a], vp[b], line))
        return edges[(a, b)], '.T.'
    # (vertex loop CCW from outside, outward normal, reference direction)
    faces = [((0, 3, 2, 1), (0, 0, -1), (1, 0, 0)), ((4, 5, 6, 7), (0, 0, 1), (1, 0, 0)),
             ((0, 1, 5, 4), (0, -1, 0), (1, 0, 0)), ((2, 3, 7, 6), (0, 1, 0), (-1, 0, 0)),
             ((1, 2, 6, 5), (1, 0, 0), (0, 1, 0)), ((3, 0, 4, 7), (-1, 0, 0), (0, -1, 0))]
    fs = []
    for loop, n, r in faces:
        oes = []
        for i in range(4):
            e, sense = edge(loop[i], loop[(i + 1) % 4])
            oes.append(st.add('ORIENTED_EDGE(\'\',*,*,%s,%s)' % (e, sense)))
        bound = st.add('FACE_OUTER_BOUND(\'\',%s,.T.)' % st.add('EDGE_LOOP(\'\',(%s))' % ','.join(oes)))
        plane = st.add('PLANE(\'\',%s)' % st.add('AXIS2_PLACEMENT_3D(\'\',%s,%s,%s)' % (st.pt(*V[loop[0]]), st.dr(*n), st.dr(*r))))
        fs.append(st.add('ADVANCED_FACE(\'\',(%s),%s,.T.)' % (bound, plane)))
    return st.add('MANIFOLD_SOLID_BREP(\'\',%s)' % st.add('CLOSED_SHELL(\'\',(%s))' % ','.join(fs)))


def write(path, boxes):
    st = Step(); name = os.path.splitext(os.path.basename(path))[0]
    ctx_app = st.add('APPLICATION_CONTEXT(\'automotive_design\')')
    st.add('APPLICATION_PROTOCOL_DEFINITION(\'international standard\',\'automotive_design\',2000,%s)' % ctx_app)
    prod = st.add('PRODUCT(\'%s\',\'%s\',\'\',(%s))' % (name, name, st.add('PRODUCT_CONTEXT(\'\',%s,\'mechanical\')' % ctx_app)))
    pdf = st.add('PRODUCT_DEFINITION_FORMATION(\'\',\'\',%s)' % prod)
    pd = st.add('PRODUCT_DEFINITION(\'design\',\'\',%s,%s)' % (pdf, st.add('PRODUCT_DEFINITION_CONTEXT(\'part definition\',%s,\'design\')' % ctx_app)))
    pds = st.add('PRODUCT_DEFINITION_SHAPE(\'\',\'\',%s)' % pd)
    mm = st.add('( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) )')
    rad = st.add('( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) )')
    sr = st.add('( NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT() )')
    unc = st.add('UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-07),%s,\'distance_accuracy_value\',\'confusion accuracy\')' % mm)
    ctx = st.add('( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((%s)) '
                 'GLOBAL_UNIT_ASSIGNED_CONTEXT((%s,%s,%s)) REPRESENTATION_CONTEXT(\'\',\'\') )' % (unc, mm, rad, sr))
    origin = st.add('AXIS2_PLACEMENT_3D(\'\',%s,%s,%s)' % (st.pt(0, 0, 0), st.dr(0, 0, 1), st.dr(1, 0, 0)))
    solids, styled = [], []
    for x0, y0, z0, x1, y1, z1, rgb in boxes:
        s = box(st, x0, y0, z0, x1, y1, z1); solids.append(s)
        col = st.add('COLOUR_RGB(\'\',%.3f,%.3f,%.3f)' % rgb)
        fill = st.add('FILL_AREA_STYLE(\'\',(%s))' % st.add('FILL_AREA_STYLE_COLOUR(\'\',%s)' % col))
        side = st.add('SURFACE_STYLE_USAGE(.BOTH.,%s)' % st.add('SURFACE_SIDE_STYLE(\'\',(%s))' % st.add('SURFACE_STYLE_FILL_AREA(%s)' % fill)))
        styled.append(st.add('STYLED_ITEM(\'color\',(%s),%s)' % (st.add('PRESENTATION_STYLE_ASSIGNMENT((%s))' % side), s)))
    rep = st.add('ADVANCED_BREP_SHAPE_REPRESENTATION(\'\',(%s,%s),%s)' % (','.join(solids), origin, ctx))
    st.add('SHAPE_DEFINITION_REPRESENTATION(%s,%s)' % (pds, rep))
    st.add('MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION(\'\',(%s),%s)' % (','.join(styled), ctx))
    head = ['ISO-10303-21;', 'HEADER;', 'FILE_DESCRIPTION((\'%s, simple model from datasheet dimensions\'),\'2;1\');' % name,
            'FILE_NAME(\'%s\',\'%s\',(\'\'),(\'\'),\'make_boxes_step.py\',\'\',\'\');' % (os.path.basename(path), time.strftime('%Y-%m-%dT%H:%M:%S')),
            'FILE_SCHEMA((\'AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }\'));', 'ENDSEC;', 'DATA;']
    open(path, 'w').write('\n'.join(head + st.lines + ['ENDSEC;', 'END-ISO-10303-21;', '']))


if __name__ == '__main__':
    here = os.path.dirname(os.path.abspath(__file__))
    for fname, boxes in MODELS.items():
        write(os.path.join(here, fname), boxes); print('wrote', fname)
