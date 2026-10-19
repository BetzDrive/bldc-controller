#!/usr/bin/env python3
"""Write simple STEP (AP214) models made of coloured axis-aligned boxes, for parts with no vendor/KiCad 3D model.

Dimensions come from the part's datasheet (see MODELS below). Units: mm. Origin at the footprint origin,
Z = 0 on the board surface. Usage: python3 make_boxes_step.py   (writes every model next to this script)
"""
import os, time

MODELS = {
    # TI DGX0019A (TPS48111LQDGXRQ1), VSSOP-19: SLUSEE5E p.47 package outline. Body 5.0-5.2 x 2.9-3.1 mm, 1.1 mm max
    # height, standoff 0.05-0.15; lead tip-to-tip 4.7-5.1 mm, leads 0.165-0.275 wide, 0.5 mm pitch; position 16 has no lead.
    # Footprint origin = body centre; rows run along Y (pins 1-10 at x<0 top to bottom, 11-20 at x>0 bottom to top).
    'TI_DGX0019A_VSSOP-19.step': [(-1.50, -2.55, 0.10, 1.50, 2.55, 1.05, (0.16, 0.16, 0.18)),
                                  (-1.20, -2.30, 1.05, -0.90, -2.00, 1.07, (0.85, 0.85, 0.85))]   # pin-1 dot
        + [(-2.45, -2.25 + 0.5 * k - 0.11, 0.0, -1.50, -2.25 + 0.5 * k + 0.11, 0.15, (0.80, 0.80, 0.78)) for k in range(10)]
        + [(1.50, -2.25 + 0.5 * k - 0.11, 0.0, 2.45, -2.25 + 0.5 * k + 0.11, 0.15, (0.80, 0.80, 0.78)) for k in range(10) if k != 4],
    # HANXIA HX 3x4x2-2P-1.6N tactile switch (JLC C49234124), drawing "HX 3x4x2-2P-1.6N": body 4.0 x 3.0 mm, 2.0 mm high
    # including the 1.8 mm round actuator, terminals 1.3 mm wide reaching 4.9 mm overall, 0.12 mm thick.
    'SW_HX_3x4x2-2P.step': [(-2.00, -1.50, 0.00, 2.00, 1.50, 1.45, (0.20, 0.20, 0.22)),
                            (-0.90, -0.90, 1.45, 0.90, 0.90, 2.00, (0.08, 0.08, 0.08)),
                            (-2.45, -0.65, 0.00, -2.00, 0.65, 0.12, (0.80, 0.80, 0.78)),
                            (2.00, -0.65, 0.00, 2.45, 0.65, 0.12, (0.80, 0.80, 0.78))],
    # TI RUK0020B WQFN-20 (TPD4S480): TPD4S480 datasheet package outline, body 3.0 x 3.0 mm, 0.8 mm max height,
    # 0.4 mm pitch, 5 leads per side 0.2 wide x 0.4 long, exposed pad 1.7 x 1.7.
    'Texas_RUK0020B_WQFN-20_3x3mm.step': [(-1.50, -1.50, 0.02, 1.50, 1.50, 0.75, (0.16, 0.16, 0.18)),
                                          (-1.25, -1.25, 0.75, -1.00, -1.00, 0.76, (0.85, 0.85, 0.85))]
        + [b for k in range(5) for b in (
            (-1.50, -0.80 + 0.4 * k - 0.10, 0.0, -1.10, -0.80 + 0.4 * k + 0.10, 0.03, (0.80, 0.80, 0.78)),
            (1.10, -0.80 + 0.4 * k - 0.10, 0.0, 1.50, -0.80 + 0.4 * k + 0.10, 0.03, (0.80, 0.80, 0.78)),
            (-0.80 + 0.4 * k - 0.10, -1.50, 0.0, -0.80 + 0.4 * k + 0.10, -1.10, 0.03, (0.80, 0.80, 0.78)),
            (-0.80 + 0.4 * k - 0.10, 1.10, 0.0, -0.80 + 0.4 * k + 0.10, 1.50, 0.03, (0.80, 0.80, 0.78)))],
    # TI RSE UQFN-10 (TS3USB221): datasheet package outline, body 1.5 x 2.0 mm, 0.55 mm max height, 0.5 mm pitch.
    # Footprint orientation: 1.5 mm along X, 2.0 mm along Y (as Package_DFN_QFN:Texas_UQFN-10_1.5x2mm_P0.5mm).
    'Texas_UQFN-10_1.5x2mm.step': [(-0.75, -1.00, 0.02, 0.75, 1.00, 0.55, (0.16, 0.16, 0.18)),
                                   (-0.60, -0.85, 0.55, -0.45, -0.70, 0.56, (0.85, 0.85, 0.85))],
    # Littelfuse Nano2 452/454 (2410): datasheet dimensions 6.10 x 2.69 x 2.69 mm body, end caps 1.27 mm (approx.).
    'Fuse_Littelfuse_Nano2_2410.step': [(-1.80, -1.345, 0.0, 1.80, 1.345, 2.69, (0.92, 0.92, 0.88)),
                                        (-3.05, -1.345, 0.0, -1.80, 1.345, 2.69, (0.80, 0.80, 0.78)),
                                        (1.80, -1.345, 0.0, 3.05, 1.345, 2.69, (0.80, 0.80, 0.78))],
    # Amass XT30PW-F right-angle female (JLC C2913282), Amass drawing V1.2: 14.90 mm overall length, 6.00 mm mating
    # section in front of the flange, 13.30 mm across the mounting ears, contacts 5.00 mm apart, 9.90 mm housing width,
    # pegs 11.00 mm apart 5.00 mm in front of the contact row. Origin = pin 1, pins at (0,0) and (5,0), mating face toward -Y.
    'AMASS_XT30PW-F.step': [(-1.92, -14.05, 0.40, 6.92, -8.05, 5.30, (0.93, 0.74, 0.10)),     # mating section
                            (-2.45, -8.05, 0.00, 7.45, -6.00, 6.00, (0.93, 0.74, 0.10)),      # flange
                            (-3.15, -6.00, 0.00, 8.15, -4.00, 1.50, (0.93, 0.74, 0.10)),      # mounting ears
                            (-1.92, -6.00, 0.00, 6.92, -1.20, 5.30, (0.93, 0.74, 0.10)),      # rear housing
                            (-0.60, -1.20, 2.00, 0.60, 0.60, 3.20, (0.85, 0.70, 0.30)),       # contact 1 tail
                            (4.40, -1.20, 2.00, 5.60, 0.60, 3.20, (0.85, 0.70, 0.30)),        # contact 2 tail
                            (-0.60, -0.60, -2.00, 0.60, 0.60, 3.20, (0.85, 0.70, 0.30)),      # pin 1
                            (4.40, -0.60, -2.00, 5.60, 0.60, 3.20, (0.85, 0.70, 0.30)),       # pin 2
                            (-3.45, -5.30, -1.60, -2.55, -4.70, 0.00, (0.20, 0.20, 0.20)),    # peg
                            (7.55, -5.30, -1.60, 8.45, -4.70, 0.00, (0.20, 0.20, 0.20))],     # peg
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
        y0, y1 = -y1, -y0                     # KiCad footprints are Y-down, STEP models Y-up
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
