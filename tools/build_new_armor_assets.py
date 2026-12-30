#!/usr/bin/env python3
"""Build the RM 2027 dot-matrix armor module (new four-plate target) OBJ meshes.

Reference specification
-----------------------
Official rulebook: RoboMaster 2027 机甲大师高校系列赛机器人制作规范手册 V1.1.0 (20261230)
  * Section 3.6, Fig. 3-16 "装甲模块示意图" (printed page 64, PDF page 65):
      - overall width across the left/right side lugs      : 141 mm (y = +/-70.5 mm)
      - overall height including the two top M4 tabs       : 136 mm (z = -62.5 .. +73.5 mm)
      - main body height (front-view flat body height)     : 125 mm (z = -62.5 .. +62.5 mm)
      - main body outer width (flat side wall to side wall): 135 mm (y = -67.5 .. +67.5 mm)
      - outer 45 deg corner chamfer                        :   7.5 mm (y to +/-60, z to +/-55)
      - inner bezel opening (octagon)                      : 111 x 96 mm, chamfer 5 mm
        -> straight top/bottom flat = 111 - 2*5 = 101 mm, straight side flat = 96 - 2*5 = 86 mm
        (this explains the four CAD callouts 111 / 101 / 96 / 86 on the hatched area),
      - A-A section LED screen recess behind front bezel   :   2.5 mm,
      - front slab thickness (without rear support frame)  : ~10 mm (side view 75 mm / 112 deg).
      - S124 mounting rule: face normal makes a 75 deg acute angle with -Z, i.e. the outward
        normal points 15 deg above horizontal. Handled by NewArmorTarget (tilt = 15 deg), so
        the mesh itself is modelled in the plate frame with +X = outward face normal.
  * Appendix 3 "装甲模块灯效示意图" (printed pages 94-99):
      - Normal ground robots carry 4 small armor modules displaying the ROBOT NUMBER of one
        team on all four plates: 1 (heavy), 3 / 4 (infantry), 7 (sentry). Team colour red/blue.
      - Appendix figures 1/2 numbering continues from Appendix 2 stickers; robot figures are
        附录图3..6 (red 1,3,4,7), 附录图9..12 (blue 1,3,4,7). Base/outpost icons (附录图7/8/13/14)
        belong to later base/outpost modules, not the four-plate robot mode.
      - LED lattice extracted from the embedded high-resolution official photos (pdfimages)
        and verified identically across red and blue photos and against the 111/96 mm CAD
        inner opening:
        pitch p = 6.4 mm (15 * p = 96 mm vertical span between top/bottom border rows).
        Outer ring (64 LEDs total), relative to the LED matrix centre:
          top & bottom straight rows: 16 LEDs each, x = (i - 7.5) * p (i = 0..15), z = +/-7.5p;
          left & right straight cols: 14 LEDs each, z = (j - 6.5) * p (j = 0..13), x = +/-8.5p;
          4 chamfer transition LEDs : (x, z) = (+-8.0p, +-7.0p) (one on each 45 deg chamfer).
        Inner digit (12 rows, z = (5.5 - r) * p for row r = 0..11, stroke width 3 LEDs):
          digit 1: 6 columns, col c at x = (c - 3.5) * p (stem slightly right of centre, as in official photos);
          digit 3: 8 columns, col c at x = (c - 3.5) * p (centred);
          digit 4: 10 columns, col c at x = (c - 4.5) * p (centred);
          digit 7: 8 columns, col c at x = (c - 3.5) * p (centred).

Plate-local frame (same frame `ArmorTarget` produces for `armor_i` bodies):
  +X = outward face normal (towards viewer), +Y = viewer's right (plate width),
  +Z = viewer's up (along the plate face). Origin = centre of the 135 x 125 mm body.
Pure standard library Python; deterministic output (`v` + `f` only, outward winding).
"""

import argparse
import math
from pathlib import Path

PITCH_MM = 6.4
LED_DIGITS = (1, 3, 4, 7)

# Exact bitmaps read from Appendix 3 (verified independently on red and blue photos).
DIGIT_PATTERNS = {
    1: [
        "...###",
        "..####",
        ".#####",
        "######",
        "##.###",
        "...###",
        "...###",
        "...###",
        "...###",
        "...###",
        "...###",
        "...###",
    ],
    3: [
        ".######.",
        "########",
        "##....##",
        "......##",
        "......##",
        "..#####.",
        "..#####.",
        "......##",
        "......##",
        "##....##",
        "########",
        ".######.",
    ],
    4: [
        ".......##.",
        "......###.",
        ".....####.",
        "....#####.",
        "...##.###.",
        "..##..###.",
        ".##...###.",
        "##....###.",
        "##########",
        "##########",
        "......###.",
        "......###.",
    ],
    7: [
        "########",
        "########",
        "########",
        ".....###",
        ".....###",
        ".....###",
        ".....###",
        ".....###",
        ".....###",
        ".....###",
        ".....###",
        ".....###",
    ],
}

# Column offset of pattern column c=0 in units of pitch p relative to LED matrix centre.
DIGIT_COL_OFFSET = {1: -3.5, 3: -3.5, 4: -4.5, 7: -3.5}


def ring_leds_mm():
    """Return the 64 outer-ring LED centre positions (x_mm, z_mm) relative to matrix centre."""
    pts = []
    for i in range(16):
        x = (i - 7.5) * PITCH_MM
        pts.append((x, 7.5 * PITCH_MM))
        pts.append((x, -7.5 * PITCH_MM))
    for j in range(14):
        z = (j - 6.5) * PITCH_MM
        pts.append((-8.5 * PITCH_MM, z))
        pts.append((8.5 * PITCH_MM, z))
    for sx in (-1, 1):
        for sz in (-1, 1):
            pts.append((sx * 8.0 * PITCH_MM, sz * 7.0 * PITCH_MM))
    assert len(pts) == 64
    return pts


def digit_leds_mm(digit):
    """Return the inner digit LED centre positions (x_mm, z_mm) relative to matrix centre."""
    rows = DIGIT_PATTERNS[digit]
    n_rows = len(rows)
    n_cols = len(rows[0])
    assert n_rows == 12
    offset = DIGIT_COL_OFFSET[digit]
    pts = []
    for r, row in enumerate(rows):
        assert len(row) == n_cols
        z = (5.5 - r) * PITCH_MM
        for c, ch in enumerate(row):
            if ch == "#":
                pts.append(((c + offset) * PITCH_MM, z))
            else:
                assert ch == "."
    return pts


def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


class MeshBuilder:
    """Triangle soup OBJ builder; every face is oriented against a reference normal."""

    def __init__(self):
        self.verts = []
        self.faces = []

    def add_tri(self, p0, p1, p2, ref_normal):
        n = _cross(_sub(p1, p0), _sub(p2, p0))
        if _dot(n, n) < 1e-20:
            return
        if _dot(n, ref_normal) < 0:
            p1, p2 = p2, p1
        base = len(self.verts) + 1
        self.verts.extend((p0, p1, p2))
        self.faces.append((base, base + 1, base + 2))

    def add_quad(self, p0, p1, p2, p3, ref_normal):
        self.add_tri(p0, p1, p2, ref_normal)
        self.add_tri(p0, p2, p3, ref_normal)

    def add_fan(self, ring_xz, x, normal_sign):
        """Cap a (y, z) polygon at axial position x with triangles facing +X (1) or -X (-1)."""
        n = len(ring_xz)
        cy = sum(p[0] for p in ring_xz) / n
        cz = sum(p[1] for p in ring_xz) / n
        centre = (x, cy, cz)
        for i in range(n):
            a = ring_xz[i]
            b = ring_xz[(i + 1) % n]
            p1 = (x, a[0], a[1])
            p2 = (x, b[0], b[1])
            self.add_tri(centre, p1, p2, (float(normal_sign), 0.0, 0.0))

    def add_prism_yz(self, poly_yz_mm, x0_mm, x1_mm, cap_front=True, cap_back=True):
        """Closed prism extruded along X from x0_mm to x1_mm; poly given in mm."""
        x0, x1 = x0_mm * 1e-3, x1_mm * 1e-3
        n = len(poly_yz_mm)
        cy = sum(p[0] for p in poly_yz_mm) / n
        cz = sum(p[1] for p in poly_yz_mm) / n
        for i in range(n):
            a = poly_yz_mm[i]
            b = poly_yz_mm[(i + 1) % n]
            a0, b0 = (x0, a[0] * 1e-3, a[1] * 1e-3), (x0, b[0] * 1e-3, b[1] * 1e-3)
            a1, b1 = (x1, a[0] * 1e-3, a[1] * 1e-3), (x1, b[0] * 1e-3, b[1] * 1e-3)
            # Outward radial direction of this side edge in the YZ plane.
            my = 0.5 * (a[0] + b[0]) - cy
            mz = 0.5 * (a[1] + b[1]) - cz
            ref = (0.0, my, mz)
            self.add_quad(a0, b0, b1, a1, ref)
        if cap_front:
            self.add_fan([(y * 1e-3, z * 1e-3) for y, z in poly_yz_mm], x1, 1)
        if cap_back:
            self.add_fan([(y * 1e-3, z * 1e-3) for y, z in poly_yz_mm], x0, -1)

    def add_ring_loft_yz(self, outer_yz_mm, x_outer_mm, inner_yz_mm, x_inner_mm):
        """Quad strip connecting two 8-vertex polygons; visible front surface (normal +X)."""
        assert len(outer_yz_mm) == len(inner_yz_mm)
        n = len(outer_yz_mm)
        for i in range(n):
            a = outer_yz_mm[i]
            b = outer_yz_mm[(i + 1) % n]
            ia = inner_yz_mm[i]
            ib = inner_yz_mm[(i + 1) % n]
            p0 = (x_outer_mm * 1e-3, a[0] * 1e-3, a[1] * 1e-3)
            p1 = (x_outer_mm * 1e-3, b[0] * 1e-3, b[1] * 1e-3)
            p2 = (x_inner_mm * 1e-3, ib[0] * 1e-3, ib[1] * 1e-3)
            p3 = (x_inner_mm * 1e-3, ia[0] * 1e-3, ia[1] * 1e-3)
            self.add_quad(p0, p1, p2, p3, (1.0, 0.0, 0.0))

    def write_obj(self, path, comment):
        lines = [f"# {comment}", "# Generated by tools/build_new_armor_assets.py (do not edit by hand)."]
        for x, y, z in self.verts:
            lines.append(f"v {x:.7f} {y:.7f} {z:.7f}")
        for a, b, c in self.faces:
            lines.append(f"f {a} {b} {c}")
        path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def octagon(w_mm, h_mm, c_mm):
    """8-vertex chamfered rectangle (y, z) in mm, centred at origin, clockwise seen from +X."""
    hw, hh = w_mm / 2.0, h_mm / 2.0
    return [
        (-hw + c_mm, hh), (hw - c_mm, hh),
        (hw, hh - c_mm), (hw, -hh + c_mm),
        (hw - c_mm, -hh), (-hw + c_mm, -hh),
        (-hw, -hh + c_mm), (-hw, hh - c_mm),
    ]


def shifted_rect(y0_mm, y1_mm, z0_mm, z1_mm, chamfer_mm):
    w = y1_mm - y0_mm
    h = z1_mm - z0_mm
    yc = 0.5 * (y0_mm + y1_mm)
    zc = 0.5 * (z0_mm + z1_mm)
    return [(y + yc, z + zc) for y, z in octagon(w, h, chamfer_mm)]


def build_housing(path):
    m = MeshBuilder()
    # 1. Main body shell: outer octagon 135 x 125 mm (chamfer 7.5 mm), x in [-5, +4] mm.
    body = octagon(135.0, 125.0, 7.5)
    # Side walls of outer shell (outward normals in YZ).
    n = len(body)
    for i in range(n):
        a = body[i]
        b = body[(i + 1) % n]
        my, mz = 0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])
        p0 = (-0.005, a[0] * 1e-3, a[1] * 1e-3)
        p1 = (-0.005, b[0] * 1e-3, b[1] * 1e-3)
        p2 = (0.004, b[0] * 1e-3, b[1] * 1e-3)
        p3 = (0.004, a[0] * 1e-3, a[1] * 1e-3)
        m.add_quad(p0, p1, p2, p3, (0.0, my, mz))
    # Back plate cap.
    m.add_fan([(y * 1e-3, z * 1e-3) for y, z in body], -0.005, -1)

    # 2. Stepped front bezel: outer bevel -> flat rim -> 45 deg recess wall to 111 x 96 opening.
    rim_outer = octagon(123.0, 113.0, 8.0)
    rim_inner = octagon(116.0, 100.0, 5.5)
    opening = octagon(111.0, 96.0, 5.0)
    m.add_ring_loft_yz(body, 4.0, rim_outer, 5.0)        # outer sloped bevel up to x=+5 mm
    m.add_ring_loft_yz(rim_outer, 5.0, rim_inner, 5.0)   # flat top rim at x=+5 mm
    m.add_ring_loft_yz(rim_inner, 5.0, opening, 2.5)     # inner bevel down to screen at x=+2.5 mm
    # Inner floor of housing at x = +1.95 mm closes the housing shell (screen slab sits on [+2.0, +2.5] mm).
    m.add_fan([(y * 1e-3, z * 1e-3) for y, z in opening], 0.00195, 1)

    # 3. Side lugs (left/right): reach y = +/-70.5 mm (overall width 141 mm), centred at z=0.
    left_lug = shifted_rect(-70.5, -66.5, -30.0, 30.0, 2.5)
    right_lug = shifted_rect(66.5, 70.5, -30.0, 30.0, 2.5)
    m.add_prism_yz(left_lug, -4.0, 4.5)
    m.add_prism_yz(right_lug, -4.0, 4.5)

    # 4. Two top M4 mounting clips: y centres +/-43.3 mm, tab top at z=+73.5 mm -> total height 136 mm.
    for yc in (-43.3, 43.3):
        tab = shifted_rect(yc - 7.5, yc + 7.5, 61.0, 73.5, 1.2)
        m.add_prism_yz(tab, -3.5, 3.5)
        # Raised octagonal screw boss on the front of each clip.
        boss = [(y + yc, z + 69.2) for y, z in octagon(8.0, 8.0, 2.4)]
        m.add_prism_yz(boss, 3.5, 5.2)

    m.write_obj(path, "RM 2027 dot-matrix armor housing, 135x125 mm body, 141 mm across lugs, 136 mm total height")
    return m


def build_screen(path):
    m = MeshBuilder()
    # Closed thin slab from x = +2.0 mm to +2.5 mm so the visible face is at x = +2.5 mm
    # (2.5 mm below front bezel x = +5.0 mm) and the mesh has positive volume for MuJoCo.
    slab = octagon(111.6, 96.6, 5.2)
    m.add_prism_yz(slab, 2.0, 2.5)
    m.write_obj(path, "Recessed matte-black LED matrix slab x=[+2.0, +2.5] mm (111 x 96 mm opening)")
    return m


def build_led_mesh(path, digit):
    """Build low-profile 8-sided LED lens frustums for ring + one robot digit."""
    assert digit in LED_DIGITS
    m = MeshBuilder()
    centres = ring_leds_mm() + digit_leds_mm(digit)
    r_base = 1.95   # mm, LED lens base radius
    r_top = 1.45    # mm, flat emissive top face radius
    x_base = 2.5    # mm, sits on recessed screen plane
    x_top = 3.35    # mm, slightly raised LED dome top (still recessed below +5 mm bezel)
    sides = 8
    for cx_mm, cz_mm in centres:
        base_ring = []
        top_ring = []
        for k in range(sides):
            ang = 2.0 * math.pi * k / sides + math.pi / sides
            y = cx_mm + r_base * math.cos(ang)
            z = cz_mm + r_base * math.sin(ang)
            base_ring.append((y, z))
            yt = cx_mm + r_top * math.cos(ang)
            zt = cz_mm + r_top * math.sin(ang)
            top_ring.append((yt, zt))
        # Top emissive face (normal +X), bottom face (normal -X) and side walls -> closed convex frustum.
        m.add_fan([(y * 1e-3, z * 1e-3) for y, z in top_ring], x_top * 1e-3, 1)
        m.add_fan([(y * 1e-3, z * 1e-3) for y, z in base_ring], x_base * 1e-3, -1)
        for k in range(sides):
            a = base_ring[k]
            b = base_ring[(k + 1) % sides]
            ta = top_ring[k]
            tb = top_ring[(k + 1) % sides]
            p0 = (x_base * 1e-3, a[0] * 1e-3, a[1] * 1e-3)
            p1 = (x_base * 1e-3, b[0] * 1e-3, b[1] * 1e-3)
            p2 = (x_top * 1e-3, tb[0] * 1e-3, tb[1] * 1e-3)
            p3 = (x_top * 1e-3, ta[0] * 1e-3, ta[1] * 1e-3)
            my = 0.5 * (a[0] + b[0]) - cx_mm
            mz = 0.5 * (a[1] + b[1]) - cz_mm
            m.add_quad(p0, p1, p2, p3, (0.0, my, mz))
    m.write_obj(path, f"LED lenses for digit {digit} (64 ring + {len(digit_leds_mm(digit))} digit = {len(centres)} LEDs, pitch 6.4 mm)")
    return len(centres), m


def main():
    default_out = Path(__file__).resolve().parent.parent / "src" / "rm_auto_aim_sim" / "scenes" / "new_armor"
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out-dir", type=Path, default=default_out)
    args = parser.parse_args()
    out = args.out_dir
    out.mkdir(parents=True, exist_ok=True)

    housing = build_housing(out / "new_armor_housing.obj")
    screen = build_screen(out / "new_armor_screen.obj")
    for digit in LED_DIGITS:
        count, _ = build_led_mesh(out / f"new_armor_leds_{digit}.obj", digit)
        print(f"digit {digit}: {count} LEDs (64 ring + {count - 64} digit)")
    # Sanity check global envelope in millimetres.
    xs = [v[0] for v in housing.verts]
    ys = [v[1] for v in housing.verts]
    zs = [v[2] for v in housing.verts]
    print(f"housing envelope (mm): x=[{min(xs)*1e3:.2f}, {max(xs)*1e3:.2f}], "
          f"y=[{min(ys)*1e3:.2f}, {max(ys)*1e3:.2f}] (width {(max(ys)-min(ys))*1e3:.2f}), "
          f"z=[{min(zs)*1e3:.2f}, {max(zs)*1e3:.2f}] (height {(max(zs)-min(zs))*1e3:.2f})")
    assert abs((max(ys) - min(ys)) * 1e3 - 141.0) < 1e-6, "Overall lug width must be 141 mm"
    assert abs((max(zs) - min(zs)) * 1e3 - 136.0) < 1e-6, "Overall clip height must be 136 mm"
    print(f"wrote meshes to {out} (housing faces={len(housing.faces)}, screen faces={len(screen.faces)})")


if __name__ == "__main__":
    main()
