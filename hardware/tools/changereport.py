#!/usr/bin/env python3
"""One-image change report for a KiCad board: DRC before/after, every changed layer, 3D top/bottom, schematic sheets.

usage: changereport.py PROJECT_DIR -b BEFORE [-a AFTER] -o OUT.png [-t TITLE] [--no-3d] [--no-sch]

  PROJECT_DIR  directory holding <name>.kicad_pcb / .kicad_pro / .kicad_dru (e.g. hardware/compact)
  BEFORE/AFTER a git revision (HEAD~1, a1b2c3d) or a directory with the same project files.
               AFTER defaults to the working tree (PROJECT_DIR itself).

Each side is copied into a temp project (sibling library dirs symlinked so fp-lib-table paths resolve),
zones are refilled, and DRC runs with schematic parity. Violations are matched before vs after by type + items:
  red = new, green = fixed (before only), grey = unchanged. Each one gets a numbered arrow on the panel of its layer
  (before panel for fixed/unchanged, after panel for new/unchanged), and the number is listed in the header.
Layers are plotted in board coordinates (page-size mode 1), so before/after need no registration. A layer is shown
if its pixels changed or a violation sits on it; the crop is the changed area plus any violations, plus a margin.
3D renders (top/bottom) are added when a footprint on that side was added, removed, moved, rotated or re-valued.
Schematic sheets are diffed page by page and shown when they changed. Bottom-side layers are mirrored (viewed from below).
Needs: kicad-cli10 (KiCad 10), ImageMagick convert, pdftoppm, xvfb-run (for 3D), python3 + numpy + Pillow.
"""
import argparse, fnmatch, glob, json, os, re, shutil, subprocess, sys, tempfile
import numpy as np
from PIL import Image, ImageDraw, ImageFont

CLI = os.environ.get('KICAD_CLI', 'kicad-cli10')
DPMM = 40                      # plot resolution, px per mm
PANEL_W = 620                  # each of before | delta | after is scaled to at most this width
MARGIN = 1.5                   # mm around a change
LAYERS = ['F.Cu', 'In1.Cu', 'In2.Cu', 'In3.Cu', 'In4.Cu', 'B.Cu', 'F.Silkscreen', 'B.Silkscreen',
          'F.Mask', 'B.Mask', 'F.Paste', 'B.Paste', 'Edge.Cuts']
BG = np.array((16, 16, 16))
COL = {'new': (255, 60, 60), 'fixed': (40, 220, 90), 'same': (170, 170, 170)}
F = lambda s: ImageFont.load_default(size=s)


def run(*a, **k):
    return subprocess.run(a, check=True, capture_output=True, text=True, **k)


# ---------------------------------------------------------------- project copies
def materialise(proj, spec, tmp, tag):
    """Copy the project at git rev / directory `spec` into tmp/tag/<projdir name>; return the .kicad_pcb path."""
    proj = os.path.abspath(proj); name = os.path.basename(proj)
    root = os.path.join(tmp, tag); dst = os.path.join(root, name); os.makedirs(dst)
    for sib in os.listdir(os.path.dirname(proj)):            # ../libs etc. for ${KIPRJMOD}/../ paths
        if sib != name: os.symlink(os.path.join(os.path.dirname(proj), sib), os.path.join(root, sib))
    pats = ('*.kicad_pcb', '*.kicad_pro', '*.kicad_dru', '*.kicad_sch', '*.kicad_sym', 'fp-lib-table', 'sym-lib-table')
    if spec is None or os.path.isdir(spec):
        src = os.path.abspath(spec or proj)
        for p in pats:
            for f in glob.glob(os.path.join(src, p)): shutil.copy(f, dst)
    else:
        top = run('git', '-C', proj, 'rev-parse', '--show-toplevel').stdout.strip()
        rel = os.path.relpath(proj, top)
        files = run('git', '-C', top, 'ls-tree', '--name-only', spec, rel + '/').stdout.split()
        for f in files:
            b = os.path.basename(f)
            if any(fnmatch.fnmatch(b, p) for p in pats):
                with open(os.path.join(dst, b), 'wb') as o:
                    o.write(subprocess.run(['git', '-C', top, 'show', f'{spec}:{f}'], check=True, capture_output=True).stdout)
    pcbs = glob.glob(os.path.join(dst, '*.kicad_pcb'))
    if len(pcbs) != 1: sys.exit(f'{spec}: expected one .kicad_pcb, found {len(pcbs)}')
    return pcbs[0]


def drc(pcb):
    """Refill zones (saved, so the plots match) and return the DRC report."""
    out = pcb + '.drc.json'
    subprocess.run([CLI, 'pcb', 'drc', '--schematic-parity', '--severity-all', '--refill-zones', '--save-board',
                    '--format', 'json', '-o', out, pcb], capture_output=True)
    return json.load(open(out))


def viol_list(rep):
    out = []
    for k in ('violations', 'unconnected_items', 'schematic_parity'):
        for v in rep.get(k, []):
            if v.get('excluded'): continue  # waived in the project's drc_exclusions
            items = [(i.get('description', ''), i.get('pos', {})) for i in v.get('items', [])]
            key = (v['type'], tuple(sorted(re.sub(r'length [\d.]+ mm', '', d) for d, _ in items)))
            out.append(dict(kind=k, type=v['type'], sev=v.get('severity', ''), desc=v.get('description', ''),
                            items=items, key=key))
    return out


def match(before, after):
    """Tag each violation new / fixed / same (multiset match on type + item descriptions)."""
    pool = {}
    for v in before: pool.setdefault(v['key'], []).append(v)
    for v in after:
        lst = pool.get(v['key'])
        if lst: v['status'] = 'same'; lst.pop(0)['status'] = 'same'
        else: v['status'] = 'new'
    for v in before: v.setdefault('status', 'fixed')
    return before, after


def item_layers(desc):
    """Copper layers a DRC item lives on, from its description ('... on B.Cu', 'on F.Cu - B.Cu' = through)."""
    m = re.search(r' on ([A-Za-z0-9.]+)(?: - ([A-Za-z0-9.]+))?', desc)
    if not m: return ['F.Cu', 'B.Cu']                        # footprint/courtyard items: show on both outer layers
    if m.group(2): return ['F.Cu', 'B.Cu']                   # through via / hole
    return [m.group(1)]


# ---------------------------------------------------------------- plotting
def _arc_pts(p0, rx, ry, large, sweep, p1, n=48):
    """Sample an SVG elliptical arc (circular case, rx == ry) from p0 to p1."""
    import math
    r = rx; (x0, y0), (x1, y1) = p0, p1
    dx, dy = (x0 - x1) / 2, (y0 - y1) / 2; d2 = dx * dx + dy * dy
    if d2 == 0: return [p1]
    r = max(r, math.sqrt(d2))
    k = math.sqrt(max(0.0, r * r / d2 - 1)) * (-1 if large == sweep else 1)
    cx, cy = (x0 + x1) / 2 + k * dy, (y0 + y1) / 2 - k * dx
    a0, a1 = math.atan2(y0 - cy, x0 - cx), math.atan2(y1 - cy, x1 - cx)
    da = a1 - a0
    if sweep and da < 0: da += 2 * math.pi
    if not sweep and da > 0: da -= 2 * math.pi
    return [(cx + r * math.cos(a0 + da * i / n), cy + r * math.sin(a0 + da * i / n)) for i in range(n + 1)]


def board_bbox(pcb, tmp):
    """Board outline bbox in board mm (+0.5 mm), from the Edge.Cuts SVG geometry (page coordinates)."""
    svg = os.path.join(tmp, 'edge.svg')
    run(CLI, 'pcb', 'export', 'svg', '--layers', 'Edge.Cuts', '--mode-single', '--page-size-mode', '1',
        '--exclude-drawing-sheet', '-o', svg, pcb)
    t = open(svg).read()
    vb = list(map(float, re.search(r'viewBox="([^"]+)"', t).group(1).split()))
    unit = vb[2] / float(re.search(r'width="([\d.]+)mm"', t).group(1))
    pts = []
    for d in re.findall(r'<path[^>]*\sd="([^"]+)"', t):
        tok = re.findall(r'[MLA]|-?[\d.]+', d); i = 0; cur = None
        while i < len(tok):
            c = tok[i]
            if c in 'ML': cur = (float(tok[i + 1]), float(tok[i + 2])); pts.append(cur); i += 3
            elif c == 'A':
                rx, ry, _, large, sweep, x, y = map(float, tok[i + 1:i + 8])
                pts += _arc_pts(cur, rx, ry, int(large), int(sweep), (x, y)); cur = (x, y); i += 8
            else: i += 1
    for cx, cy, r in re.findall(r'<circle cx="([-\d.]+)" cy="([-\d.]+)" r="([\d.]+)"', t):
        cx, cy, r = float(cx), float(cy), float(r); pts += [(cx - r, cy - r), (cx + r, cy + r)]
    xs = [p[0] / unit for p in pts]; ys = [p[1] / unit for p in pts]
    return min(xs) - 0.5, min(ys) - 0.5, max(xs) + 0.5, max(ys) + 0.5


def plot(pcb, layer, box, tmp, tag):
    """Raster one layer (+ edge) over board-coordinate box, front view. Returns an int16 RGB array."""
    svg = os.path.join(tmp, f'{tag}_{layer}.svg')
    run(CLI, 'pcb', 'export', 'svg', '--layers', layer + ',Edge.Cuts', '--mode-single', '--page-size-mode', '1',
        '--exclude-drawing-sheet', '--drill-shape-opt', '2', '-o', svg, pcb)
    t = open(svg).read()
    vb = list(map(float, re.search(r'viewBox="([^"]+)"', t).group(1).split()))
    w_mm = float(re.search(r'width="([\d.]+)mm"', t).group(1))
    unit = vb[2] / w_mm                                       # svg user units per mm
    x0, y0, x1, y1 = box
    t = re.sub(r'viewBox="[^"]+"', 'viewBox="%f %f %f %f"' % (x0 * unit, y0 * unit, (x1 - x0) * unit, (y1 - y0) * unit), t, 1)
    t = re.sub(r'width="[\d.]+mm"', 'width="%fmm"' % (x1 - x0), t, 1)
    t = re.sub(r'height="[\d.]+mm"', 'height="%fmm"' % (y1 - y0), t, 1)
    open(svg, 'w').write(t)
    png = svg[:-4] + '.png'
    run('convert', '-density', str(int(DPMM * 25.4)), '-background', '#101010', svg, '-flatten', png)
    return np.asarray(Image.open(png).convert('RGB')).astype(np.int16)


def delta(a, b):
    ink = lambda im: np.abs(im - BG).sum(-1) > 60
    ia, ib = ink(a), ink(b)
    ch = np.abs(a - b).sum(-1) > 60
    d = (b * 0.3 + BG * 0.7).astype(np.uint8)
    d[ia & ~ib] = (230, 40, 40); d[~ia & ib] = (20, 190, 60); d[ia & ib & ch] = (255, 210, 40)
    return d, ch


def arrow(dr, x, y, n, col):
    """Arrow pointing at (x, y) from one of four diagonals (rotated by n so stacked markers stay readable)."""
    sx, sy = ((1, -1), (-1, -1), (1, 1), (-1, 1))[n % 4]
    tx, ty = x + 34 * sx, y + 34 * sy
    dr.line([(tx, ty), (x + 4 * sx, y + 4 * sy)], fill=col, width=4)
    dr.polygon([(x, y), (x + 13 * sx, y + 3 * sy), (x + 3 * sx, y + 13 * sy)], fill=col)
    dr.text((tx + (2 if sx > 0 else -14), ty - (18 if sy < 0 else -2)), str(n), fill=col, font=F(20), stroke_width=3, stroke_fill='black')


def triptych(title, a, d, b, marks_a, marks_b, mirror):
    """marks: [(x_px, y_px, n, colour)] in unmirrored array coords."""
    ims = [Image.fromarray(np.ascontiguousarray(x).astype(np.uint8)) for x in (a, d, b)]
    h, w = a.shape[:2]
    if mirror: ims = [im.transpose(Image.FLIP_LEFT_RIGHT) for im in ims]
    s = min(1.0, PANEL_W / w)
    ims = [im.resize((max(1, int(w * s)), max(1, int(h * s)))) for im in ims]
    W, H = ims[0].size
    out = Image.new('RGB', (3 * W + 16, H + 58), (30, 30, 30)); dr = ImageDraw.Draw(out)
    dr.text((6, 4), title, fill=(255, 208, 96), font=F(20))
    for i, (lbl, im) in enumerate(zip(('before', 'delta', 'after'), ims)):
        out.paste(im, (4 + i * (W + 4), 54)); dr.text((8 + i * (W + 4), 30), lbl, fill=(220, 220, 220), font=F(17))
    for panel, marks in ((0, marks_a), (2, marks_b), (1, marks_a + marks_b)):
        for x, y, n, c in marks:
            px = (w - x if mirror else x) * s
            arrow(dr, 4 + panel * (W + 4) + px, 54 + y * s, n, c)
    return out


# ---------------------------------------------------------------- 3D + footprints
def footprints(pcb):
    t = open(pcb).read(); out = {}
    for m in re.finditer(r'\n\t\(footprint "([^"]+)"', t):
        blk = t[m.start():t.find('\n\t)', m.start())]
        ref = re.search(r'\(property "Reference" "([^"]+)"', blk)
        if not ref: continue
        at = re.search(r'\n\t\t\(at ([-\d.]+) ([-\d.]+)(?: ([-\d.]+))?\)', blk)
        side = re.search(r'\n\t\t\(layer "([FB])\.Cu"\)', blk)
        val = re.search(r'\(property "Value" "([^"]*)"', blk)
        out[ref.group(1)] = (m.group(1), side.group(1) if side else 'F', round(float(at.group(1)), 3), round(float(at.group(2)), 3),
                             round(float(at.group(3) or 0), 1), val.group(1) if val else '')
    return out


def render3d(pcb, side, out):
    subprocess.run(['xvfb-run', '-a', CLI, 'pcb', 'render', '--side', side, '--quality', 'high', '-w', '1400', '-h', '1400',
                    '--background', 'opaque', '--use-board-stackup-colors', '-o', out, pcb], check=True, capture_output=True)
    return np.asarray(Image.open(out).convert('RGB')).astype(np.int16)


# ---------------------------------------------------------------- schematic
def sch_pages(pro_dir, tag, tmp):
    roots = [f for f in glob.glob(os.path.join(pro_dir, '*.kicad_sch'))
             if os.path.splitext(os.path.basename(f))[0] == os.path.splitext(os.path.basename(glob.glob(os.path.join(pro_dir, '*.kicad_pro'))[0]))[0]]
    if not roots: return []
    pdf = os.path.join(tmp, f'{tag}_sch.pdf')
    run(CLI, 'sch', 'export', 'pdf', '--exclude-drawing-sheet', '-o', pdf, roots[0])
    run('pdftoppm', '-r', '120', '-png', pdf, os.path.join(tmp, f'{tag}_sch'))
    return sorted(glob.glob(os.path.join(tmp, f'{tag}_sch-*.png')))


def clusters(mask, gap, pad, maxn=6):
    """Bounding boxes (y0, y1, x0, x1) of groups of changed pixels; groups closer than `gap` px merge."""
    B = gap
    g = np.zeros((mask.shape[0] // B + 1, mask.shape[1] // B + 1), bool)
    ys, xs = np.nonzero(mask); g[ys // B, xs // B] = True
    seen = np.zeros_like(g); boxes = []
    for sy, sx in zip(*np.nonzero(g)):
        if seen[sy, sx]: continue
        st = [(sy, sx)]; seen[sy, sx] = True; cells = []
        while st:
            y, x = st.pop(); cells.append((y, x))
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    ny, nx = y + dy, x + dx
                    if 0 <= ny < g.shape[0] and 0 <= nx < g.shape[1] and g[ny, nx] and not seen[ny, nx]:
                        seen[ny, nx] = True; st.append((ny, nx))
        cy, cx = [c[0] for c in cells], [c[1] for c in cells]
        boxes.append((max(0, min(cy) * B - pad), min(mask.shape[0], (max(cy) + 1) * B + pad),
                      max(0, min(cx) * B - pad), min(mask.shape[1], (max(cx) + 1) * B + pad)))
    boxes.sort(key=lambda b: -(b[1] - b[0]) * (b[3] - b[2]))
    return sorted(boxes[:maxn])


# ---------------------------------------------------------------- main
def short(spec):
    return '/'.join(os.path.abspath(spec).split('/')[-2:]) if os.path.isdir(spec) else spec


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('project'); ap.add_argument('-b', '--before', required=True); ap.add_argument('-a', '--after')
    ap.add_argument('-o', '--out', required=True); ap.add_argument('-t', '--title', default='')
    ap.add_argument('--no-3d', action='store_true'); ap.add_argument('--no-sch', action='store_true')
    o = ap.parse_args()
    tmp = tempfile.mkdtemp(prefix='changereport_')
    pa, pb = materialise(o.project, o.before, tmp, 'before'), materialise(o.project, o.after, tmp, 'after')
    va, vb = match(viol_list(drc(pa)), viol_list(drc(pb)))
    numbered = [v for v in vb if v['status'] == 'new'] + [v for v in va if v['status'] == 'fixed'] + [v for v in vb if v['status'] == 'same']
    for i, v in enumerate(numbered, 1): v['n'] = i
    for v in va:                                              # unchanged ones share the number of their after twin
        if v['status'] == 'same': v['n'] = next((w['n'] for w in vb if w['status'] == 'same' and w['key'] == v['key']), 0)

    bb = board_bbox(pb, tmp)
    rows = []
    # violation points per layer (board mm)
    def pts(vs, layer):
        r = []
        for v in vs:
            for desc, pos in v['items'][:1] or []:
                if pos and layer in item_layers(desc): r.append((pos['x'], pos['y'], v['n'], COL[v['status']]))
        return r
    for L in LAYERS:
        a, b = plot(pa, L, bb, tmp, 'a'), plot(pb, L, bb, tmp, 'b')
        d, ch = delta(a, b)
        ma = pts([v for v in va if v['status'] != 'same'] + [v for v in va if v['status'] == 'same'], L)
        mb = pts([v for v in vb], L)
        if not ch.any() and not ma and not mb: continue
        ys, xs = np.nonzero(ch)
        xsmm = list(bb[0] + xs / DPMM) + [p[0] for p in ma + mb]; ysmm = list(bb[1] + ys / DPMM) + [p[1] for p in ma + mb]
        cx0, cx1 = max(bb[0], min(xsmm) - MARGIN), min(bb[2], max(xsmm) + MARGIN)
        cy0, cy1 = max(bb[1], min(ysmm) - MARGIN), min(bb[3], max(ysmm) + MARGIN)
        if cx1 - cx0 < 8: c = (cx0 + cx1) / 2; cx0, cx1 = max(bb[0], c - 4), min(bb[2], c + 4)
        if cy1 - cy0 < 8: c = (cy0 + cy1) / 2; cy0, cy1 = max(bb[1], c - 4), min(bb[3], c + 4)
        X0, Y0, X1, Y1 = (int((cx0 - bb[0]) * DPMM), int((cy0 - bb[1]) * DPMM), int((cx1 - bb[0]) * DPMM), int((cy1 - bb[1]) * DPMM))
        crop = lambda im: im[Y0:Y1, X0:X1]
        px = lambda m: [((x - cx0) * DPMM, (y - cy0) * DPMM, n, c) for x, y, n, c in m]
        bottom = L.startswith('B.')
        nchg = int(ch.sum())
        rows.append(triptych('%s%s  -  %s' % (L, '  (viewed from bottom, mirrored)' if bottom else '',
                                              '%d px changed' % nchg if nchg else 'unchanged; shown for DRC markers'),
                             crop(a), crop(d), crop(b), px(ma), px(mb), bottom))

    if not o.no_3d:
        fa, fb = footprints(pa), footprints(pb)
        moved = {r for r in set(fa) | set(fb) if fa.get(r) != fb.get(r)}
        for side, code in (('top', 'F'), ('bottom', 'B')):
            refs = sorted(r for r in moved if (fa.get(r) or fb.get(r))[1] == code or (fb.get(r) or fa.get(r))[1] == code)
            if not refs: continue
            a3, b3 = render3d(pa, side, os.path.join(tmp, f'a_{side}.png')), render3d(pb, side, os.path.join(tmp, f'b_{side}.png'))
            ch = np.abs(a3 - b3).sum(-1) > 45
            if not ch.any(): continue
            ys, xs = np.nonzero(ch); m = 60
            Y0, Y1, X0, X1 = max(0, ys.min() - m), ys.max() + m, max(0, xs.min() - m), xs.max() + m
            d3 = (b3 * 0.45).astype(np.uint8); d3[ch] = (255, 210, 40)
            rows.append(triptych('3D %s  -  footprints changed: %s' % (side, ', '.join(refs)),
                                 a3[Y0:Y1, X0:X1], d3[Y0:Y1, X0:X1], b3[Y0:Y1, X0:X1], [], [], False))

    if not o.no_sch:
        sa, sb = sch_pages(os.path.dirname(pa), 'a', tmp), sch_pages(os.path.dirname(pb), 'b', tmp)
        for i, (fa_, fb_) in enumerate(zip(sa, sb), 1):
            a, b = (np.asarray(Image.open(f).convert('RGB')).astype(np.int16) for f in (fa_, fb_))
            if a.shape != b.shape: continue
            ch = np.abs(a - b).sum(-1) > 300
            if not ch.any(): continue
            d = (b * 0.25 + 255 * 0.75).astype(np.uint8)
            ink = lambda im: im.sum(-1) < 600
            d[ink(a) & ~ink(b)] = (230, 40, 40); d[~ink(a) & ink(b)] = (20, 170, 60)
            for k, (Y0, Y1, X0, X1) in enumerate(clusters(ch, 60, 40), 1):
                rows.append(triptych('Schematic page %d, change %d' % (i, k), a[Y0:Y1, X0:X1], d[Y0:Y1, X0:X1], b[Y0:Y1, X0:X1], [], [], False))

    # header: DRC summary + numbered list
    def counts(vs):
        c = {}
        for v in vs: c[v['kind']] = c.get(v['kind'], 0) + 1
        return c
    ca, cb = counts(va), counts(vb)
    W = max([r.width for r in rows] + [1400])
    lines = [('%s' % (o.title or 'Change report'), (255, 208, 96), 30),
             ('before: %s     after: %s' % (short(o.before), short(o.after) if o.after else 'working tree'), (200, 200, 200), 18),
             ('DRC  violations %d -> %d    unconnected %d -> %d    schematic parity %d -> %d' % (
                 ca.get('violations', 0), cb.get('violations', 0), ca.get('unconnected_items', 0), cb.get('unconnected_items', 0),
                 ca.get('schematic_parity', 0), cb.get('schematic_parity', 0)),
              (255, 255, 255) if not vb else (255, 120, 120), 24),
             ('arrows: red = new in after, green = fixed (shown on before), grey = unchanged; delta: red removed, green added, yellow changed',
              (170, 170, 170), 16)]
    for v in numbered:
        it = '; '.join(d for d, _ in v['items'][:2])
        lines.append(('%2d  %-5s %s: %s  [%s]' % (v['n'], v['status'], v['type'], v['desc'][:70], it[:110]), COL[v['status']], 17))
    if not numbered: lines.append(('no DRC findings before or after', (40, 220, 90), 18))
    hh = 14 + sum(s + 8 for _, _, s in lines)
    H = hh + sum(r.height + 10 for r in rows)
    img = Image.new('RGB', (W, H), (22, 22, 22)); dr = ImageDraw.Draw(img); y = 10
    for t, c, s in lines: dr.text((12, y), t, fill=c, font=F(s)); y += s + 8
    y = hh
    for r in rows: img.paste(r, (0, y)); y += r.height + 10
    img.save(o.out)
    print('%s  %dx%d  layers/rows: %d  DRC before %s after %s' % (o.out, W, H, len(rows), ca, cb))
    shutil.rmtree(tmp, ignore_errors=True)


if __name__ == '__main__':
    main()
