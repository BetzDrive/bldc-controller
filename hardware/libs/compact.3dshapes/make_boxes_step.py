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
