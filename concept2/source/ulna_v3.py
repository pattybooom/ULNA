"""ULNA concept v2 rev B (stylised, 6-part moving arm) drawing generator.
Writes SVG sheets; render with rsvg-convert. All geometry in mm, y-up."""
import math, os, sys

OUT = sys.argv[1]
W, H = 1600, 1060
FONT = "Helvetica Neue, Helvetica, Arial, sans-serif"
RED = "#d3222a"

# ---------------- design constants (mm) ----------------
SL, SW, SH = 45.2, 24.7, 35.0          # STS3215 / STS3250 case
S_NEAR, S_FAR = 10.1, 35.1             # shaft to near / far end of case (along SL)
HORN = 21.0                            # horn face from servo mid-plane
CHEEK_T, GAP = 5.0, 42.0               # clevis cheek thickness, inner gap
OUTW = GAP + 2 * CHEEK_T               # 52
CHEEK_R, HUB_R = 25.0, 21.0            # cheek Ø50, parent hub Ø42
BW, BD, WALL = 41.0, 32.0, 3.0         # link body width (lateral) / depth (in plane)
Z_PED, Z_PLATE, J2Z = 41.0, 44.0, 70.0
L1, L2 = 140.0, 120.0
J3Z, J4Z = J2Z + L1, J2Z + L1 + L2
WR0, WR1, HORN5 = 25.0, 64.0, 66.0     # wrist cartridge start/end, J5 horn face (from J4)
CX, CD, CR = -12.5, 10.2, 19.0         # wrist cartridge: obround centre x, half straight, end radius
FL0, FL1, JB1, JAW0, JAW1 = 66.0, 70.5, 80.0, 79.0, 107.0   # P6 flange / jaw body / jaws (from J4)
JY = 13.0                              # jaw centre-line offset
TIP = J4Z + JAW1                       # 437
BASE_R, PCD_R, PED_R0 = 65.0, 56.0, 50.0
PED_R1 = PED_R0 - 35 * math.tan(math.radians(8))
GAP3, TAB3, GAP4, TAB4 = 41.5, 50.0, 27.5, 34.0


# ---------------- svg primitives ----------------
def esc(s):
    return str(s).replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


class V:
    """2-D view: mm (y-up) -> px, with nested translate/rotate frames."""
    def __init__(self, ox, oy, k, m=None):
        self.ox, self.oy, self.k = ox, oy, k
        self.m = m or (1, 0, 0, 1, 0, 0)

    def sub(self, tx, ty, deg=0):
        c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
        a, b, cc, d, e, f = self.m
        # new = old ∘ T(tx,ty) ∘ R(deg)
        e2, f2 = a * tx + cc * ty + e, b * tx + d * ty + f
        a2, b2 = a * c + cc * s, b * c + d * s
        c2, d2 = -a * s + cc * c, -b * s + d * c
        return V(self.ox, self.oy, self.k, (a2, b2, c2, d2, e2, f2))

    def P(self, x, y):
        a, b, c, d, e, f = self.m
        X, Y = a * x + c * y + e, b * x + d * y + f
        return (self.ox + X * self.k, self.oy - Y * self.k)

    def ang(self):  # px angle of local +y axis (for text along a link)
        p0, p1 = self.P(0, 0), self.P(0, 1)
        return math.degrees(math.atan2(p1[1] - p0[1], p1[0] - p0[0]))


def path(pts, cls, close=True, extra=""):
    d = "M" + " L".join(f"{x:.2f},{y:.2f}" for x, y in pts) + (" Z" if close else "")
    return f'<path d="{d}" class="{cls}" {extra}/>'


def rr_pts(x0, y0, x1, y1, r=0, n=6):
    x0, x1 = min(x0, x1), max(x0, x1); y0, y1 = min(y0, y1), max(y0, y1)
    r = min(r, (x1 - x0) / 2, (y1 - y0) / 2)
    if r <= 0:
        return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    pts = []
    for cx, cy, a0 in ((x1 - r, y0 + r, -90), (x1 - r, y1 - r, 0), (x0 + r, y1 - r, 90), (x0 + r, y0 + r, 180)):
        for i in range(n + 1):
            a = math.radians(a0 + 90 * i / n)
            pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    return pts


def rr(v, x0, y0, x1, y1, r=0, cls="w"):
    return path([v.P(*p) for p in rr_pts(x0, y0, x1, y1, r)], cls)


def poly(v, pts, cls="w", close=True):
    return path([v.P(*p) for p in pts], cls, close)


def circ(v, x, y, r, cls="w"):
    X, Y = v.P(x, y)
    return f'<circle cx="{X:.2f}" cy="{Y:.2f}" r="{r * v.k:.2f}" class="{cls}"/>'


def ln(v, x0, y0, x1, y1, cls="ln"):
    (a, b), (c, d) = v.P(x0, y0), v.P(x1, y1)
    return f'<line x1="{a:.2f}" y1="{b:.2f}" x2="{c:.2f}" y2="{d:.2f}" class="{cls}"/>'


def T(x, y, s, cls="t", anchor="start", rot=0):
    tr = f' transform="rotate({rot:.2f} {x:.2f} {y:.2f})"' if rot else ""
    return f'<text x="{x:.2f}" y="{y:.2f}" class="{cls}" text-anchor="{anchor}"{tr}>{esc(s)}</text>'


def TL(x, y, lines, cls="t", anchor="start", dy=15):
    return "".join(T(x, y + i * dy, s, cls if i == 0 else "ts", anchor) for i, s in enumerate(lines))


def arrow(x, y, ang):
    a = math.radians(ang)
    p = [(x, y), (x - 8 * math.cos(a) + 2.6 * math.sin(a), y - 8 * math.sin(a) - 2.6 * math.cos(a)),
         (x - 8 * math.cos(a) - 2.6 * math.sin(a), y - 8 * math.sin(a) + 2.6 * math.cos(a))]
    return path(p, "ah")


def dim(p1, p2, off, label, sub=None, tpos=0.5):
    """aligned dimension between px points, offset px along left normal"""
    (x1, y1), (x2, y2) = p1, p2
    L = math.hypot(x2 - x1, y2 - y1) or 1
    ux, uy = (x2 - x1) / L, (y2 - y1) / L
    nx, ny = uy, -ux
    a1, b1 = x1 + nx * off, y1 + ny * off
    a2, b2 = x2 + nx * off, y2 + ny * off
    sgn = 1 if off >= 0 else -1
    s = [f'<line x1="{x1 + nx * 3 * sgn:.1f}" y1="{y1 + ny * 3 * sgn:.1f}" x2="{a1 + nx * 5 * sgn:.1f}" y2="{b1 + ny * 5 * sgn:.1f}" class="ext"/>',
         f'<line x1="{x2 + nx * 3 * sgn:.1f}" y1="{y2 + ny * 3 * sgn:.1f}" x2="{a2 + nx * 5 * sgn:.1f}" y2="{b2 + ny * 5 * sgn:.1f}" class="ext"/>',
         f'<line x1="{a1:.1f}" y1="{b1:.1f}" x2="{a2:.1f}" y2="{b2:.1f}" class="dim"/>']
    ang = math.degrees(math.atan2(uy, ux))
    s += [arrow(a2, b2, ang), arrow(a1, b1, ang + 180)]
    tx, ty = a1 + (a2 - a1) * tpos, b1 + (b2 - b1) * tpos
    rot = ang
    if rot > 90 or rot <= -90:
        rot += 180
    gap = 6 * sgn
    X, Y = tx + nx * gap, ty + ny * gap + (9 if sgn < 0 and abs(nx) < .5 else 0)
    if abs(nx) > .5:
        X += 4 * sgn * (1 if nx > 0 else -1)
    sub_t = f'<tspan class="ds" dx="5">{esc(sub)}</tspan>' if sub else ""
    s.append(f'<text x="{X:.2f}" y="{Y:.2f}" class="dt" text-anchor="middle" transform="rotate({rot:.2f} {X:.2f} {Y:.2f})">{esc(label)}{sub_t}</text>')
    return "".join(s)


def dimv(v, a, b, off, label, sub=None, tpos=0.5):
    return dim(v.P(*a), v.P(*b), off, label, sub, tpos)


def leader(p, q, lines, anchor="start", cls="lb"):
    (x1, y1), (x2, y2) = p, q
    s = f'<circle cx="{x1:.1f}" cy="{y1:.1f}" r="2.2" class="dot"/><polyline points="{x1:.1f},{y1:.1f} {x2:.1f},{y2:.1f}" class="ldr"/>'
    dx = 4 if anchor == "start" else -4
    return s + "".join(T(x2 + dx, y2 + 4 + i * 13, t, cls if i == 0 else "ls", anchor) for i, t in enumerate(lines))


def cl(v, x0, y0, x1, y1):
    return ln(v, x0, y0, x1, y1, "cl")


def cross(v, x, y, r):
    return cl(v, x - r, y, x + r, y) + cl(v, x, y - r, x, y + r)


def gear_pts(cx, cy, rp, z, rot=0):
    ra, rf = rp + rp * 2 / z, rp - rp * 2.5 / z
    pts, pa = [], 2 * math.pi / z
    for i in range(z):
        a = math.radians(rot) + i * pa
        for da, r in ((-0.5, rf), (-0.22, rf), (-0.12, ra), (0.12, ra), (0.22, rf), (0.5, rf)):
            pts.append((cx + r * math.cos(a + da * pa), cy + r * math.sin(a + da * pa)))
    return pts


def hatch_rect(v, x0, y0, x1, y1, cls="hat"):
    return rr(v, x0, y0, x1, y1, 0, cls)


STYLE = f"""
<defs>
 <pattern id="h1" patternUnits="userSpaceOnUse" width="7" height="7" patternTransform="rotate(45)"><line x1="0" y1="0" x2="0" y2="7" stroke="#333" stroke-width="0.9"/></pattern>
 <pattern id="h2" patternUnits="userSpaceOnUse" width="7" height="7" patternTransform="rotate(-45)"><line x1="0" y1="0" x2="0" y2="7" stroke="{RED}" stroke-width="0.9"/></pattern>
</defs>
<style>
 text{{font-family:{FONT};fill:#1b1b1b}}
 .w{{fill:#fff;stroke:#1b1b1b;stroke-width:1.5;stroke-linejoin:round}}
 .g{{fill:#eceeef;stroke:#1b1b1b;stroke-width:1.5;stroke-linejoin:round}}
 .sil{{fill:#fff;stroke:#1b1b1b;stroke-width:3;stroke-linejoin:round}}
 .silf{{fill:#fff;stroke:none}}
 .dk{{fill:#2c2d30;stroke:#111;stroke-width:1.2}}
 .dk2{{fill:#45474b;stroke:#111;stroke-width:1}}
 .rd{{fill:none;stroke:{RED};stroke-width:2.6}}
 .rdf{{fill:{RED};stroke:none}}
 .ln{{fill:none;stroke:#1b1b1b;stroke-width:1.3}}
 .thin{{fill:none;stroke:#1b1b1b;stroke-width:0.8}}
 .hid{{fill:none;stroke:#6a6a6a;stroke-width:1;stroke-dasharray:5 3}}
 .hidr{{fill:none;stroke:{RED};stroke-width:1.1;stroke-dasharray:5 3}}
 .cl{{fill:none;stroke:#8a8a8a;stroke-width:0.8;stroke-dasharray:16 3 2 3}}
 .hat{{fill:url(#h1);stroke:#1b1b1b;stroke-width:1.4}}
 .hat2{{fill:url(#h2);stroke:#1b1b1b;stroke-width:1.4}}
 .ext{{stroke:#555;stroke-width:0.7}}
 .dim{{stroke:#333;stroke-width:0.8}}
 .ah{{fill:#333;stroke:none}}
 .ldr{{fill:none;stroke:#333;stroke-width:0.8}}
 .dot{{fill:#333}}
 .frame{{fill:none;stroke:#1b1b1b;stroke-width:1.6}}
 .box{{fill:#fff;stroke:#bbb;stroke-width:1}}
 .tile{{fill:#f6f6f6;stroke:#d5d5d5;stroke-width:1}}
 .t{{font-size:13px;font-weight:600}}
 .ts{{font-size:11px;fill:#555}}
 .dt{{font-size:13px;font-weight:600}}
 .ds{{font-size:10px;fill:#444}}
 .lb{{font-size:11.5px;font-weight:600}}
 .ls{{font-size:10px;fill:#555}}
 .vt{{font-size:17px;font-weight:700;letter-spacing:0.5px}}
 .vs{{font-size:12px;fill:#666;letter-spacing:0.5px}}
 .h1{{font-size:28px;font-weight:700;letter-spacing:0.5px}}
 .h2{{font-size:15px;font-weight:700;letter-spacing:0.4px}}
 .p{{font-size:12px;fill:#222}}
 .pb{{font-size:12px;font-weight:700}}
 .pr{{font-size:12px;font-weight:700;fill:{RED}}}
 .big{{font-size:34px;font-weight:700}}
 .logo{{font-size:60px;font-weight:900;letter-spacing:2px}}
 .tb{{font-size:24px;letter-spacing:1px}}
 .tbs{{font-size:14px;fill:#555;letter-spacing:0.5px}}
 .mono{{font-family:Menlo,monospace;font-size:11px;fill:#222}}
</style>"""


def sheet(num, title, body, note="CONCEPT v2 REV B — 6-PART MOVING ARM"):
    s = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}">', STYLE,
         f'<rect width="{W}" height="{H}" fill="#fff"/>',
         f'<rect x="14" y="14" width="{W - 28}" height="{H - 28}" class="frame"/>',
         f'<line x1="14" y1="958" x2="{W - 14}" y2="958" class="frame"/>',
         # logo: ULN + triangular A with red notch
         T(40, 1027, "ULN", "logo"),
         path([(190, 1027), (219, 979), (248, 1027), (232, 1027), (219, 1004), (206, 1027)], "dk"),
         path([(219, 1011), (227, 1027), (211, 1027)], "rdf"),
         '<line x1="280" y1="972" x2="280" y2="1034" class="frame"/>',
         T(312, 1012, f"{num} — {title}", "tb"),
         '<line x1="900" y1="958" x2="900" y2="1046" class="frame"/>',
         T(925, 998, "ALL DIMENSIONS mm", "tbs"), T(925, 1020, "SCALE: NTS — WORK TO DIMENSIONS", "tbs"),
         '<line x1="1200" y1="958" x2="1200" y2="1046" class="frame"/>',
         T(1222, 990, note, "tbs"), T(1222, 1012, "SERVO: FEETECH STS3215 / STS3250 (12 V)", "tbs"),
         T(1222, 1034, "REV B · 2026-11-02 · MATCHES FUSION MODEL", "tbs"),
         body, "</svg>"]
    name = f"{num}_{title.lower().replace(' & ', '_').replace(' ', '_').replace('/', '_').replace(',', '')}"
    with open(os.path.join(OUT, name + ".svg"), "w") as f:
        f.write("\n".join(s))
    return name


def vlabel(x, y, a, b=None):
    return T(x, y, a, "vt", "middle") + (T(x, y + 19, b, "vs", "middle") if b else "")



def table(x, y, cols, rows, widths, rh=21, head_cls="pb", hl=None):
    s = [f'<rect x="{x}" y="{y}" width="{sum(widths)}" height="{rh}" fill="#1b1b1b"/>']
    cx = x
    for c, w in zip(cols, widths):
        s.append(f'<text x="{cx + 7}" y="{y + 14.5}" style="font-size:11px;font-weight:700;fill:#fff;letter-spacing:0.4px">{esc(c)}</text>')
        cx += w
    for i, r in enumerate(rows):
        yy = y + rh * (i + 1)
        fill = "#fdf1f1" if hl and hl(i, r) else ("#f6f6f6" if i % 2 else "#fff")
        s.append(f'<rect x="{x}" y="{yy}" width="{sum(widths)}" height="{rh}" fill="{fill}" stroke="#e1e1e1" stroke-width="0.6"/>')
        cx = x
        for j, (c, w) in enumerate(zip(r, widths)):
            s.append(T(cx + 7, yy + 14.5, c, "pb" if j == 0 else "p"))
            cx += w
    return "".join(s)




# =====================================================================
# REV B part geometry — mirrors the Fusion model (source/fusion/*.py)
# =====================================================================
import base64


def sil(v, shapes):
    """union silhouette: thick stroke pass then fill pass"""
    out = []
    for cls in ("sil", "silf"):
        for sh in shapes:
            if sh[0] == "c":
                out.append(circ(v, sh[1], sh[2], sh[3], cls))
            elif sh[0] == "p":
                out.append(poly(v, sh[1], cls))
            else:
                out.append(rr(v, sh[1], sh[2], sh[3], sh[4], sh[5], cls))
    return "".join(out)


def arc_pts(cx, cy, r, a0, a1, n=24):
    return [(cx + r * math.cos(math.radians(a0 + (a1 - a0) * i / n)), cy + r * math.sin(math.radians(a0 + (a1 - a0) * i / n)))
            for i in range(n + 1)]


def joint_cap(v, x=0, y=0):
    """outer cheek face: white cheek Ø50, red light ring Ø38.3–42.9, black cap Ø33"""
    return circ(v, x, y, 21.45, "rdf") + circ(v, x, y, 19.15, "w") + circ(v, x, y, 16.5, "dk")


def link_profile(L):
    a = math.radians(25)
    A = (25 * math.cos(a), 25 * math.sin(a))
    B, C = (13, 0.45 * L), (16, L - 38)
    Dp = (21 * math.cos(math.radians(30)), L - 10.5)
    right = [A, B, C, Dp]
    top = arc_pts(0, L, 21, -30, 210)
    left = [(-p[0], p[1]) for p in reversed(right)]
    bottom = arc_pts(0, 0, 25, 155, 385)
    return right + top + left + bottom


def cheek_profile(tab):
    a = math.radians(25)
    A = (25 * math.cos(a), 25 * math.sin(a))
    return arc_pts(0, 0, 25, 155, 385) + [(14, tab), (-14, tab)]


def side_link(v, L, gap, tab, hidden=True):
    s = sil(v, [("p", link_profile(L)), ("p", cheek_profile(tab))])
    s += poly(v, cheek_profile(tab), "ln")
    if hidden:
        s += rr(v, -SW / 2, L - S_FAR, SW / 2, L + S_NEAR, 0, "hid")
        s += path([v.P(*p) for p in arc_pts(0, 0, gap, 25, 155)], "hid", close=False)
    s0, s1 = 0.36 * L, L - 40
    s += rr(v, -1.8, s0, 1.8, s1, 1.8, "rdf")
    s += joint_cap(v)
    return s


def obround_side():
    return (CX - CD - CR, CX + CD + CR)


def side_wrist(v, hidden=True):
    x0, x1 = obround_side()
    s = sil(v, [("p", cheek_profile(36)), ("p", [(x0, WR0), (x1, WR0), (x1, WR1 - 2), (x1 - 2, WR1), (x0 + 2, WR1), (x0, WR1 - 2)])])
    s += poly(v, cheek_profile(36), "ln")
    s += rr(v, x0, 53.1, x1, 56.4, 0, "rdf")
    if hidden:
        s += rr(v, -S_FAR, WR0 + 3, S_NEAR, WR1 - 1, 0, "hid")
    s += joint_cap(v)
    s += rr(v, -10, WR1 - 0.5, 10, HORN5, 0, "dk")
    s += rr(v, -17, FL0, 17, FL1, 0.8, "dk")
    s += rr(v, -9, FL1, 9, JB1, 1.6, "w")
    s += rr(v, -4, JAW0, 4, JAW1, 1.2, "w")
    s += rr(v, -4, JAW0 + 12.5, 4, JAW0 + 24.5, 0, "hid")
    return s


def base_side(v, hidden=True):
    s = rr(v, -BASE_R, 0, BASE_R, 6, 1.5, "dk2")
    a = PED_R0 * math.cos(math.radians(15)); b = PED_R1 * math.cos(math.radians(15))
    s += poly(v, [(-a, 6), (a, 6), (b, Z_PED), (-b, Z_PED)], "w")
    for th in (-45, -15, 15, 45):  # visible facet edges of the 12-gon
        s += ln(v, PED_R0 * math.sin(math.radians(th)), 6, PED_R1 * math.sin(math.radians(th)), Z_PED, "thin")
    rz = 31.6
    s += poly(v, [(-(a - (a - b) * (rz - 6) / 35), rz), ((a - (a - b) * (rz - 6) / 35), rz),
                  ((a - (a - b) * (34.4 - 6) / 35), 34.4), (-(a - (a - b) * (34.4 - 6) / 35), 34.4)], "rdf")
    if hidden:
        s += rr(v, -S_FAR, 6, S_NEAR, Z_PED, 0, "hid")
        for x in (-PCD_R * math.cos(math.radians(45)), PCD_R * math.cos(math.radians(45))):
            s += ln(v, x - 3.25, 0, x - 3.25, 6, "hid") + ln(v, x + 3.25, 0, x + 3.25, 6, "hid")
    return s


TURRET = [(-28.6, 48), (10, 48), (13, 51), (13, 80), (7, 86), (-33, 86), (-38.6, 80.4), (-38.6, 58)]


def turret_side(v, hidden=True):
    s = rr(v, -10, Z_PED, 10, Z_PLATE, 0, "dk") + rr(v, -20, Z_PLATE, 20, 48.2, 0.8, "dk2")
    s += poly(v, TURRET, "w") + rr(v, -28, 85.3, 0, 86, 0, "rdf")
    if hidden:
        s += rr(v, -S_FAR, J2Z - SW / 2, S_NEAR, J2Z + SW / 2, 0, "hid")
    return s


def front_arm(v, hidden=True):
    a = PED_R0 * math.cos(math.radians(15)); b = PED_R1 * math.cos(math.radians(15))
    s = rr(v, -BASE_R, 0, BASE_R, 6, 1.5, "dk2")
    s += poly(v, [(-a, 6), (a, 6), (b, Z_PED), (-b, Z_PED)], "w")
    for th in (-45, -15, 15, 45):
        s += ln(v, PED_R0 * math.sin(math.radians(th)), 6, PED_R1 * math.sin(math.radians(th)), Z_PED, "thin")
    w = lambda z: a - (a - b) * (z - 6) / 35
    s += poly(v, [(-w(31.6), 31.6), (w(31.6), 31.6), (w(34.4), 34.4), (-w(34.4), 34.4)], "rdf")
    X, Y = v.P(0, 17)
    s += T(X, Y + 6, "ULNA", "h2", "middle")
    if hidden:
        s += rr(v, -SW / 2, 6, SW / 2, Z_PED, 0, "hid")
    s += rr(v, -10, Z_PED, 10, Z_PLATE, 0, "dk") + rr(v, -20, Z_PLATE, 20, 48.2, 0.8, "dk2")
    s += rr(v, -19, 48, 19, 86, 1.6, "w")
    if hidden:
        s += rr(v, -SH / 2, J2Z - SW / 2, SH / 2, J2Z + SW / 2, 0, "hid")

    def clevis(zj, tab, body_bot, body_top, inner=BW / 2):
        sh = [("r", -OUTW / 2, zj - CHEEK_R, -GAP / 2, zj + tab, 2.5), ("r", GAP / 2, zj - CHEEK_R, OUTW / 2, zj + tab, 2.5),
              ("p", [(-OUTW / 2, zj + tab - 5.5), (OUTW / 2, zj + tab - 5.5), (inner, zj + tab), (-inner, zj + tab)]),
              ("r", -inner, body_bot, inner, body_top, 3)]
        o = sil(v, sh)
        for sg in (-1, 1):
            o += rr(v, sg * OUTW / 2, zj - 16.5, sg * (OUTW / 2 + 1.3), zj + 16.5, 0, "dk")
        return o
    s += clevis(J2Z, TAB3, J2Z + GAP3, J3Z + HUB_R)
    X, Y = v.P(0, J2Z + L1 * 0.62)
    s += T(X + 6, Y, "ULNA", "h2", "middle", -90)
    s += clevis(J3Z, TAB4, J3Z + GAP4, J4Z + HUB_R)
    s += clevis(J4Z, 36, J4Z + WR0, J4Z + WR1, CR)
    s += rr(v, -CR, J4Z + WR1 - 2, CR, J4Z + WR1, 0, "w") + rr(v, -CR, J4Z + 53.1, CR, J4Z + 56.4, 0, "rdf")
    s += rr(v, -10, J4Z + WR1 - 0.5, 10, J4Z + HORN5, 0, "dk")
    s += end_effector_front(v.sub(0, J4Z))
    return s


def jaw_pts(sg):
    k = -sg
    pts = [(-5, 0), (5, 0), (5, 6), (7.5, 11), (7.5, 26), (5.5, 28), (-0.5, 28), (-2.5, 26), (-2.5, 11), (-5, 6)]
    return [(sg * JY + k * t, JAW0 + vv) for t, vv in pts]


def end_effector_front(v):
    s = rr(v, -17, FL0, 17, FL1, 0.8, "dk") + rr(v, -18, FL1, 18, JB1, 1.6, "w")
    for sg in (-1, 1):
        k = -sg
        s += poly(v, jaw_pts(sg), "w")
        s += rr(v, sg * JY + k * 6.6, JAW0 + 12.5, sg * JY + k * 8.2, JAW0 + 24.5, 0.5, "dk")
        s += circ(v, sg * JY + k * 1.5, JAW0 + 23, 1.4, "dk2")
    return s


def hero_image(x, y, w, h):
    p = os.path.join(os.path.dirname(OUT.rstrip("/")), "3d", "ULNA_concept2_hero.png")
    if not os.path.exists(p):
        p = "/Users/patrick/Documents/ULNA/concept2/3d/ULNA_concept2_hero.png"
    data = base64.b64encode(open(p, "rb").read()).decode()
    return (f'<clipPath id="hc"><rect x="{x}" y="{y}" width="{w}" height="{h}" rx="6"/></clipPath>'
            f'<image x="{x}" y="{y - h * 0.08}" width="{w}" height="{h * 1.12}" preserveAspectRatio="xMidYMid slice" clip-path="url(#hc)" href="data:image/png;base64,{data}"/>'
            f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="6" fill="none" stroke="#bbb"/>')


# ---------------- SHEET 01 ----------------
def sheet01():
    b = []
    k = 1.8
    vf = V(370, 880, k)
    b.append(front_arm(vf))
    b.append(cl(vf, 0, -6, 0, TIP + 8))
    for z in (J2Z, J3Z, J4Z):
        b.append(cl(vf, -36, z, 36, z))
    xL = -84
    for z0, z1, t, sub in [(0, J2Z, "70", "BASE TO J2"), (J2Z, J3Z, "140", "UPPER ARM P3"), (J3Z, J4Z, "120", "FOREARM P4"),
                           (J4Z, TIP, f"{TIP - J4Z:.0f}", "WRIST P5 + END P6")]:
        b.append(ln(vf, -66, z1, xL - 4, z1, "ext"))
        b.append(dimv(vf, (xL, z1), (xL, z0), 0, ""))
        X, Y = vf.P(xL, (z0 + z1) / 2)
        b.append(T(X + 10, Y - 2, t, "dt") + T(X + 10, Y + 12, sub, "ds"))
    b.append(ln(vf, -66, 0, -134, 0, "ext") + ln(vf, -10, TIP, -134, TIP, "ext"))
    b.append(dimv(vf, (-130, TIP), (-130, 0), 0, ""))
    X, Y = vf.P(-130, TIP / 2)
    b.append(T(X - 8, Y - 10, f"{TIP:.0f}", "big", "end") + TL(X - 8, Y + 10, ["OVERALL", "(TO JAW TIP)"], "ds", "end", 13))
    b.append(dimv(vf, (-BASE_R, 0), (BASE_R, 0), -9, "Ø130"))
    b.append(leader(vf.P(OUTW / 2, J2Z - 10), vf.P(70, J2Z - 4), ["CLEVIS CHEEKS 52 O/A", "(J2 / J3 / J4)"]))
    b.append(leader(vf.P(16, J4Z + 98), vf.P(55, TIP + 4), ["P6 FIXED JAWS", "(NO GRIPPER SERVO YET)"]))
    b.append(leader(vf.P(CR, J4Z + 55), vf.P(60, J4Z + 40), ["P5 WRIST CARTRIDGE", "RED RING"]))
    b.append(leader(vf.P(40, 33), vf.P(78, 70 - 40), ["LIGHT RING (ACCENT)"]))
    b.append(vlabel(370, 925, "FRONT ELEVATION", "(ARM VERTICAL — ZERO POSE)"))

    vs = V(745, 880, k)
    b.append(base_side(vs) + turret_side(vs))
    b.append(side_link(vs.sub(0, J2Z), L1, GAP3, TAB3))
    b.append(side_link(vs.sub(0, J3Z), L2, GAP4, TAB4))
    b.append(side_wrist(vs.sub(0, J4Z)))
    b.append(cl(vs, 0, -6, 0, TIP + 8))
    for z, n, d in ((TIP, f"z = {TIP:.0f}", "JAW TIP"), (J4Z, "z = 330", "J4 AXIS (WRIST PITCH)"),
                    (J3Z, "z = 210", "J3 AXIS (ELBOW)"), (J2Z, "z = 70", "J2 AXIS (SHOULDER)"), (0, "z = 0", "BASE BOTTOM")):
        b.append(ln(vs, 30, z, 86, z, "ext"))
        X, Y = vs.P(88, z)
        b.append(T(X, Y - 4, n, "dt") + T(X, Y + 11, d, "ds"))
    b.append(leader(vs.P(-25, J4Z + 45), vs.P(-90, J4Z + 70), ["J5 WRIST ROLL", "(AXIS ON CENTRELINE)"], "end"))
    b.append(leader(vs.P(-20, J2Z + 34), vs.P(-90, J2Z + 100), ["SHOULDER FORK R41.5", "(CLEARS TURRET)"], "end"))
    b.append(leader(vs.P(-36, 75), vs.P(-90, J2Z + 45), ["P2 TURRET", "HOLDS J2"], "end"))
    b.append(vlabel(745, 925, "RIGHT SIDE ELEVATION", "(ARM VERTICAL)"))

    vp = V(1255, 175, 1.2)
    b.append(circ(vp, 0, 0, BASE_R, "dk2") + circ(vp, 0, 0, BASE_R - 2, "dk2"))
    b.append(poly(vp, [(PED_R0 * math.cos(math.radians(15 + 30 * i)), PED_R0 * math.sin(math.radians(15 + 30 * i))) for i in range(12)], "w"))
    b.append(poly(vp, [(PED_R1 * math.cos(math.radians(15 + 30 * i)), PED_R1 * math.sin(math.radians(15 + 30 * i))) for i in range(12)], "thin"))
    for i in range(4):
        a = math.radians(45 + 90 * i)
        b.append(circ(vp, PCD_R * math.cos(a), PCD_R * math.sin(a), 3.25, "w"))
    b.append(poly(vp, [(x, -19) for x, _ in [(-38.6, 0), (13, 0)]] + [(13, 19), (-38.6, 19)], "w"))
    for sg in (-1, 1):
        b.append(rr(vp, -CHEEK_R, sg * GAP / 2, CHEEK_R, sg * OUTW / 2, 2))
    b.append(rr(vp, CX - CD, -CR, CX + CD, CR, 0, "w") + circ(vp, CX - CD, 0, CR, "w") + circ(vp, CX + CD, 0, CR, "w"))
    b.append(rr(vp, CX - CD, -CR + 1, CX + CD, CR - 1, 0, "silf"))
    b.append(rr(vp, -9, -18, 9, 18, 1.6))
    for sg in (-1, 1):
        b.append(rr(vp, -4, sg * JY - 5, 4, sg * JY + 5, 1.2, "w"))
    b.append(cross(vp, 0, 0, 74))
    b.append(dimv(vp, (-BASE_R, -70), (BASE_R, -70), -8, "Ø130"))
    b.append(leader(vp.P(39.6, 39.6), vp.P(78, 70), ["4 × Ø6.5 ON Ø112 PCD", "(M6 BENCH BOLTS)"]))
    b.append(T(*vp.P(-108, 2), "FORWARD +X →", "ls", "middle"))
    b.append(vlabel(1255, 300, "PLAN VIEW", "(TOP, ARM VERTICAL)"))

    b.append(hero_image(1040, 335, 530, 312))
    b.append(T(1305, 668, "FUSION MODEL — PICK POSE (J1 35° · J2 −28° · J3 −78° · J4 −58°)", "vs", "middle"))
    bx, by = 1040, 712
    rows = ["REV B — WHAT CHANGED SINCE REV A",
            "• Gripper servo, palm and geared fingers removed → P6 fixed jaws",
            "  (gripper actuation deferred; P6 flange is the future tool interface)",
            "• 6 printed parts, 5 servos (was 8 and 6)",
            "• Base Ø110 → Ø130; holes on Ø112 PCD; 12-sided tapered pedestal",
            "• Shoulder fork deepened (R41.5) so J2 swings ±100°",
            "• Wrist = rounded cartridge with red ring; J4 now ±70°",
            "• Overall height 455 → 437; reach from J2 ≈ 367"]
    b.append(f'<rect x="{bx}" y="{by - 22}" width="530" height="{len(rows) * 17 + 16}" class="tile"/>')
    for i, r in enumerate(rows):
        b.append(T(bx + 12, by + i * 17, r, "pr" if i == 0 else "p"))
    return sheet("01", "GENERAL ARRANGEMENT", "".join(b))


# ---------------- SHEET 02 ----------------
def sheet02():
    b = [T(40, 58, "PART COUNT: CONCEPT 1 → CONCEPT 2 REV B", "h2")]
    tiles = [("≈ 49", "6", "CUSTOM MECHANICAL PARTS", "6 printed, 0 machined"), ("≈ 12", "0", "BEARINGS / SHAFTS / BUSHINGS", "servo output + idle hub carry loads"),
             ("TBC", "5", "SERVOS (ONE CASE SIZE)", "STS3250 at J2, STS3215 elsewhere"), ("4", "0", "LIDS / COVERS", "open-channel links, no lids"),
             ("12", "0", "GRIPPER MECHANISM PARTS", "deferred — fixed jaws for now")]
    for i, (a, n, l1, l2) in enumerate(tiles):
        x = 40 + i * 305
        b.append(f'<rect x="{x}" y="72" width="290" height="92" class="tile"/>')
        b.append(T(x + 16, 118, a, "big") + T(x + 16 + 22 * len(a) + 8, 118, "→", "big") +
                 f'<text x="{x + 16 + 22 * len(a) + 50}" y="118" class="big" style="fill:{RED}">{esc(n)}</text>')
        b.append(T(x + 16, 140, l1, "pb") + T(x + 16, 155, l2, "ts"))

    b.append(T(40, 200, "PRINTED PARTS (PETG or PLA+, 4 perimeters, 30–40 % gyroid)", "h2"))
    rows = [("P1", "BASE", "Ø130 flange + 12-sided pedestal; J1 pocket", "flange down", "B01, B02, underside lid, J1 mount"),
            ("P2", "SHOULDER TURRET", "Ø40 turntable on J1 horn; cradles J2", "plate down", "B03 yaw plate, B04 yoke, yaw bearings"),
            ("P3", "UPPER ARM (L 140)", "fork R41.5 at J2; J3 servo pocket", "open side up", "L01 + lid, B05 shaft, bushings, J2/J3 parts"),
            ("P4", "FOREARM (L 120)", "= P3 model, L 120, fork R27.5; J4 pocket", "open side up", "L02 + lid, J3 caps/rings/support parts"),
            ("P5", "WRIST CARTRIDGE", "clevis at J4; J5 roll servo; red ring", "cheeks down", "W01 sleeve, ring, wrist bearings, J4 caps"),
            ("P6", "END EFFECTOR (FIXED)", "flange on J5 horn + 2 fixed jaws", "flange down", "W02, G01–G03, pads, screw, nuts, sliders")]
    b.append(table(40, 212, ["ID", "PART", "FUNCTION", "PRINT", "REPLACES (CONCEPT 1)"], rows, [44, 170, 275, 100, 315]))
    b.append(TL(40, 378, ["ACCENTS (optional, cosmetic): joint caps, light rings/strips, grip pads. Print them in place with a",
                          "filament colour change or multi-material, or press-fit as inlays. Leave them out for a plain build."], "p", "start", 16))

    b.append(T(40, 432, "BOUGHT-IN PARTS", "h2"))
    rows2 = [("S1", "Feetech STS3250 12 V, 50 kg·cm, 1:345", "1", "J2 shoulder"),
             ("S2", "Feetech STS3215-C018 12 V, 30 kg·cm, 1:345", "4", "J1, J3, J4, J5"),
             ("E1", "Waveshare Bus Servo Adapter (A), USB/UART", "1", "drives all 5 servos on one bus"),
             ("E2", "12 V DC PSU, ≥ 5 A, 5.5×2.1 barrel", "1", "one supply, no regulators"),
             ("F1", "Servo horn + case screws", "—", "supplied with servos"),
             ("F2", "M6 × 20 bolt", "4", "bench mounting (Ø6.5 on Ø112 PCD)"),
             ("F3", "Cable ties 2.5 mm", "6", "bus cable in open channels")]
    b.append(table(40, 444, ["ID", "ITEM", "QTY", "USE"], rows2, [44, 330, 50, 280]))
    b.append(TL(40, 640, ["Distinct custom designs: 5 (P3/P4 share one parametric model).",
                          "Fastener types: 2 (+ servo-supplied screws). No inserts, bearings or metal stock."], "p", "start", 16))

    b.append(T(800, 432, "ASSEMBLY CHAIN (EACH SERVO LIVES IN THE PARENT PART)", "h2"))
    chain = ["P1", "P2", "P3", "P4", "P5", "P6"]
    jn = ["J1 yaw", "J2 pitch", "J3 pitch", "J4 pitch", "J5 roll"]
    rng = ["continuous", "±100°", "±85°", "±70°", "continuous"]
    for i, p in enumerate(chain):
        y = 460 + i * 78
        b.append(f'<rect x="812" y="{y}" width="64" height="34" rx="5" class="w"/>' + T(844, y + 22, p, "pb", "middle"))
        if i < 5:
            b.append(f'<line x1="844" y1="{y + 34}" x2="844" y2="{y + 78}" class="ln"/>')
            b.append(f'<circle cx="844" cy="{y + 56}" r="9" class="dk"/><circle cx="844" cy="{y + 56}" r="9" fill="none" stroke="{RED}" stroke-width="2"/>')
            b.append(T(866, y + 54, jn[i], "lb") + T(866, y + 67, rng[i], "ls") + T(950, y + 60, "S1 STS3250" if i == 1 else "S2 STS3215", "ls"))
    b.append(TL(1060, 470, ["ASSEMBLY ORDER", "1  J1 servo into P1, screw through the flange from below.",
                            "2  P2 onto J1 horn; drop J2 servo into the P2 cradle.",
                            "3  J3 servo into P3; fit P3 fork cheeks to J2 horn + idle hub.",
                            "4  J4 servo into P4; fit P4 cheeks to J3 horn + idle hub.",
                            "5  J5 servo into P5; fit P5 cheeks to J4 horn + idle hub.",
                            "6  P6 onto the J5 horn (4 horn screws).",
                            "7  Daisy-chain the bus lead J1 → J5 through the channels.",
                            "", "Centre every servo (position 2048) BEFORE fitting", "horns/cheeks, so zero pose = arm straight up.",
                            "", "Joint ranges are clash-free sweeps from the", "Fusion model (5° margin), one joint at a time."], "pb", "start", 18))
    return sheet("02", "PARTS & SIMPLIFICATION", "".join(b))


# ---------------- SHEET 03 ----------------
def sheet03():
    b = []
    v = V(330, 560, 4.2)
    b.append(rr(v, -BW / 2, -45, BW / 2, HUB_R, 3, "hat"))
    b.append(rr(v, -SH / 2, -42, SH / 2, S_NEAR + 0.3, 0, "w"))
    b.append(rr(v, -BW / 2 - 1, -12, -SH / 2, 12, 0, "w") + rr(v, SH / 2, -12, BW / 2 + 1, 12, 0, "w"))
    b.append(rr(v, -SH / 2, -S_FAR, SH / 2, S_NEAR, 1.5, "g"))
    X, Y = v.P(0, -16)
    b.append(T(X, Y, "SERVO", "pb", "middle") + T(X, Y + 14, "STS3215 / STS3250", "ts", "middle"))
    b.append(rr(v, SH / 2, -10, HORN, 10, 0, "dk") + rr(v, -HORN, -7, -SH / 2, 7, 0, "dk2"))
    for sg in (-1, 1):
        b.append(rr(v, sg * HORN, -CHEEK_R, sg * (HORN + CHEEK_T), 46, 0, "hat2"))
        b.append(rr(v, sg * (HORN + CHEEK_T - 1.5), -16.5, sg * (HORN + CHEEK_T + 1.3), 16.5, 0, "dk"))
    b.append(rr(v, -OUTW / 2, 38, OUTW / 2, 46, 0, "hat2"))
    b.append(rr(v, -BW / 2, 46, -BW / 2 + WALL, 62, 0, "hat2") + rr(v, BW / 2 - WALL, 46, BW / 2, 62, 0, "hat2"))
    for yy in (-6, 6):
        b.append(rr(v, HORN - 6, yy - 1.5, HORN + CHEEK_T, yy + 1.5, 0, "dk2"))
    b.append(rr(v, -HORN - CHEEK_T, -1.5, -HORN + 8, 1.5, 0, "dk2"))
    b.append(cl(v, -34, 0, 34, 0) + cl(v, 0, -48, 0, 66))
    b.append(dimv(v, (-SH / 2, -S_FAR), (SH / 2, -S_FAR), -14, "35", "SERVO"))
    b.append(dimv(v, (-BW / 2, -45), (BW / 2, -45), -30, "41", "PARENT HUB"))
    b.append(dimv(v, (-HORN, 46), (HORN, 46), 48, "42", "CHEEK GAP"))
    b.append(dimv(v, (-OUTW / 2, 62), (OUTW / 2, 62), 26, "52", "OVER CHEEKS"))
    b.append(dimv(v, (HORN, -CHEEK_R), (HORN + CHEEK_T, -CHEEK_R), -12, "5"))
    b.append(leader(v.P(HORN - 1, 8), v.P(36, 56), ["HORN — CHEEK BOLTS HERE", "(M3, servo-supplied screws)"]))
    b.append(leader(v.P(-HORN + 1, 4), v.P(-36, 56), ["IDLE SIDE: CHEEK BOSS ON", "SERVO REAR HUB + 1 × M3"], "end"))
    b.append(leader(v.P(-BW / 2 + 1, -30), v.P(-40, -30), ["PARENT LINK", "(hatched)"], "end"))
    b.append(leader(v.P(-OUTW / 2 + 1, 20), v.P(-40, 10), ["CHILD CLEVIS", "(red hatch)"], "end"))
    b.append(leader(v.P(HORN + CHEEK_T + 1, -12), v.P(36, -30), ["JOINT CAP Ø33 + LIGHT RING", "(accent inlay, optional)"]))
    b.append(vlabel(330, 905, "SECTION J–J  ·  JOINT STANDARD", "(USED AT J2, J3, J4 — ONE DESIGN)"))

    vj = V(700, 450, 3.0)
    b.append(rr(vj, -BD / 2, -60, BD / 2, 0, 0, "w") + circ(vj, 0, 0, HUB_R))
    b.append(rr(vj, -SW / 2, -S_FAR, SW / 2, S_NEAR, 0, "hid"))
    b.append(circ(vj, 0, 0, CHEEK_R, "w") + joint_cap(vj))
    for g, lab in ((GAP4, "R27.5 P4"), (GAP3, "R41.5 P3")):
        b.append(path([vj.P(*p) for p in arc_pts(0, 0, g, 20, 160)], "hidr", close=False))
    b.append(cross(vj, 0, 0, 46))
    b.append(dimv(vj, (-CHEEK_R, 0), (CHEEK_R, 0), 150, "Ø50", "CHEEK"))
    b.append(leader(vj.P(-HUB_R * .7, -HUB_R * .7), vj.P(-45, -50), ["Ø42 PARENT HUB"], "end"))
    b.append(leader(vj.P(GAP3 * 0.94, GAP3 * 0.34), vj.P(32, -56), ["FORK GAP (RED DASH)", "P3 R41.5 · P4 R27.5 · P5 R25.5"]))
    b.append(dimv(vj, (SW / 2, -S_FAR), (-SW / 2, -S_FAR), 22, "24.7"))
    b.append(ln(vj, SW / 2, S_NEAR, 36, S_NEAR, "ext") + ln(vj, SW / 2, -S_FAR, 36, -S_FAR, "ext") + ln(vj, CHEEK_R, 0, 36, 0, "ext"))
    b.append(dimv(vj, (34, 0), (34, S_NEAR), -2, "10.1"))
    b.append(dimv(vj, (34, -S_FAR), (34, 0), -2, "35.1"))
    b.append(vlabel(700, 735, "JOINT SIDE VIEW", "(SERVO AXIS = JOINT AXIS)"))
    b.append(TL(570, 790, ["RULES FOR EVERY PITCH JOINT", "• Servo pocket = servo STEP body + 0.3 mm all round.",
                            "• Shaft axis 10.1 from the near end of the case.",
                            "• Parent wall 3 mm; Ø24 holes clear horn & idle hub.",
                            "• Fork gap: cut a cylinder of radius R, width 42, on the",
                            "  joint axis, so the child clears the parent's sweep."], "pb", "start", 16))

    vp = V(1030, 190, 1.25)
    b.append(circ(vp, 0, 0, BASE_R, "dk2"))
    b.append(poly(vp, [(PED_R0 * math.cos(math.radians(15 + 30 * i)), PED_R0 * math.sin(math.radians(15 + 30 * i))) for i in range(12)], "w"))
    b.append(poly(vp, [(PED_R1 * math.cos(math.radians(15 + 30 * i)), PED_R1 * math.sin(math.radians(15 + 30 * i))) for i in range(12)], "thin"))
    for i in range(4):
        a = math.radians(45 + 90 * i)
        b.append(circ(vp, PCD_R * math.cos(a), PCD_R * math.sin(a), 5.6, "thin") + circ(vp, PCD_R * math.cos(a), PCD_R * math.sin(a), 3.25, "w"))
    b.append(rr(vp, -S_FAR - 0.3, -SW / 2 - 0.3, S_NEAR + 0.3, SW / 2 + 0.3, 0.5, "g"))
    b.append(rr(vp, -52, -4, -38, 4, 1, "w"))
    b.append(cross(vp, 0, 0, 74))
    b.append(dimv(vp, (-BASE_R, 0), (BASE_R, 0), -86, "Ø130"))
    b.append(leader(vp.P(39.6, 39.6), vp.P(75, 66), ["4 × Ø6.5, CBORE Ø11.2 × 1.8", "ON Ø112 PCD"]))
    b.append(leader(vp.P(-45, 0), vp.P(-82, 58), ["CABLE SLOT 8 × 9", "AT REAR"], "end"))
    b.append(leader(vp.P(5, 10), vp.P(78, -48), ["J1 POCKET 45.8 × 25.3", "SHAFT ON BASE AXIS"]))
    b.append(vlabel(1030, 335, "P1 BASE — PLAN", "(12-SIDED PEDESTAL, CIRCUMRADIUS 50 → 45)"))
    vs = V(1030, 530, 1.6)
    a0 = PED_R0 * math.cos(math.radians(15)); a1 = PED_R1 * math.cos(math.radians(15))
    b.append(rr(vs, -BASE_R, 0, BASE_R, 6, 0, "hat"))
    b.append(poly(vs, [(-a0, 6), (-a0 + 3.5, 6), (-a1 + 3.5, Z_PED), (-a1, Z_PED)], "hat") +
             poly(vs, [(a0, 6), (a0 - 3.5, 6), (a1 - 3.5, Z_PED), (a1, Z_PED)], "hat"))
    b.append(rr(vs, -S_FAR, 6, S_NEAR, Z_PED, 0, "g") + rr(vs, -10, Z_PED, 10, Z_PLATE, 0, "dk"))
    b.append(rr(vs, -a0 + 2.5, 31.6, -a0 + 3.7, 34.4, 0, "rdf") + rr(vs, a0 - 3.7, 31.6, a0 - 2.5, 34.4, 0, "rdf"))
    b.append(cl(vs, 0, -4, 0, 52))
    b.append(dimv(vs, (72, 0), (72, Z_PED), 0, "41") + dimv(vs, (-72, 0), (-72, 6), 0, "6"))
    b.append(dimv(vs, (-a1, Z_PED), (a1, Z_PED), 30, "87", "ACROSS FLATS AT TOP"))
    b.append(leader(vs.P(-a0 + 3, 33), vs.P(-85, 48), ["LIGHT RING", "z 31.6–34.4"], "end"))
    b.append(vlabel(1030, 590, "P1 — SECTION", "(PEDESTAL TAPER 8°, SERVO FLUSH WITH TOP)"))

    vt = V(1405, 380, 2.4)
    b.append(turret_side(vt))
    b.append(circ(vt, 0, J2Z, GAP3, "hidr"))
    b.append(cross(vt, 0, J2Z, 30) + cl(vt, 0, 36, 0, 96))
    b.append(dimv(vt, (-38.6, 48), (13, 48), -26, "51.6"))
    b.append(dimv(vt, (20, Z_PLATE), (20, J2Z), -6, "26", "TO J2"))
    b.append(leader(vt.P(-30, J2Z + 30), vt.P(-46, 120), ["P3 FORK SWEEP R41.5"], "end"))
    b.append(vlabel(1405, 335, "P2 TURRET — SIDE", None))
    vt2 = V(1405, 640, 2.4)
    b.append(rr(vt2, -10, Z_PED, 10, Z_PLATE, 0, "dk") + rr(vt2, -20, Z_PLATE, 20, 48.2, 0.8, "dk2") + rr(vt2, -19, 48, 19, 86, 1.6, "w"))
    b.append(rr(vt2, -SH / 2, J2Z - SW / 2, SH / 2, J2Z + SW / 2, 0, "hid"))
    for sg in (-1, 1):
        b.append(rr(vt2, sg * 19, J2Z - 10, sg * HORN, J2Z + 10, 0, "dk"))
        b.append(rr(vt2, sg * HORN, J2Z - CHEEK_R, sg * (HORN + CHEEK_T), J2Z + 20, 0, "hidr"))
    b.append(dimv(vt2, (-19, 48), (19, 48), -24, "38"))
    b.append(leader(vt2.P(18, 46), vt2.P(40, 30), ["Ø40 TURNTABLE"]))
    b.append(vlabel(1405, 590, "P2 TURRET — FRONT", "(RED DASH = P3 CHEEKS)"))

    b.append(f'<rect x="900" y="640" width="660" height="300" class="tile"/>')
    b.append(TL(920, 668, ["P1 / P2 NOTES",
                           "• P1: Ø130 × 6 flange (graphite) + 12-sided pedestal, 8° taper, 41 high. The flange is the floor.",
                           "• J1 servo drops in from the top; screw through the flange from below.",
                           "• P2: Ø40 turntable bolts to the J1 horn (recess Ø20.6 × 0.8 for the horn).",
                           "  Shell profile (side): (−28.6,48) (10,48) (13,51) (13,80) (7,86) (−33,86)",
                           "  (−38.6,80.4) (−38.6,58), extruded 38 wide. Horn holes Ø25 both sides.",
                           "• P2 stays inside ±19 so the P3 cheeks (±21…26) pass outside it.",
                           "• Light ring / strip = optional accent (colour change or inlay)."], "pb", "start", 17))
    return sheet("03", "JOINT STANDARD, BASE & TURRET", "".join(b))


# ---------------- SHEET 04 ----------------
def sheet04():
    b = []
    L = L1
    v = V(165, 260, 3.0).sub(0, 0, -90)
    b.append(side_link(v, L, GAP3, TAB3))
    b.append(cl(v, 0, -32, 0, L + 30) + cross(v, 0, 0, 30) + cross(v, 0, L, 26))
    b.append(dimv(v, (0, 0), (0, L), -100, "L", "PIVOT TO PIVOT · P3 = 140 · P4 = 120"))
    b.append(dimv(v, (BD / 2, L - S_FAR), (BD / 2, L + S_NEAR), -50, "45.2", "SERVO POCKET"))
    b.append(dimv(v, (16, L - 38), (-16, L - 38), 0, "32"))
    b.append(leader(v.P(-GAP3 * 0.5, GAP3 * 0.87), (v.P(0, 0)[0] + 70, 140), ["FORK GAP R (DASHED) — P3 41.5 / P4 27.5"]))
    b.append(leader(v.P(-10, L + 10), (v.P(-30, L + 20)[0], v.P(0, L)[1] - 85), ["Ø42 HUB, SERVO INSIDE"]))
    b.append(leader(v.P(0, 0.6 * L), (v.P(0, 0.6 * L)[0] + 20, 190), ["LIGHT STRIP 3.6 × 1 (ACCENT), BOTH SIDES"]))
    b.append(vlabel(380, 430, "P3 / P4 — SIDE ELEVATION", "(ONE PARAMETRIC MODEL: L, GAP R, TAB)"))

    vt = V(165, 610, 3.0)
    shapes = [("r", -CHEEK_R, GAP / 2, TAB3, OUTW / 2, 2.5), ("r", -CHEEK_R, -OUTW / 2, TAB3, -GAP / 2, 2.5),
              ("p", [(TAB3 - 5.5, -OUTW / 2), (TAB3 - 5.5, OUTW / 2), (TAB3, BW / 2), (TAB3, -BW / 2)]),
              ("r", GAP3 - 2, -BW / 2, L + HUB_R, BW / 2, 4)]
    b.append(sil(vt, shapes))
    b.append(rr(vt, L - S_FAR - 0.3, -SH / 2, L + S_NEAR + 0.3, SH / 2, 0, "hid"))
    for sg in (-1, 1):
        b.append(rr(vt, L - 10, sg * BW / 2, L + 10, sg * HORN, 0, "dk"))
        b.append(rr(vt, -16.5, sg * OUTW / 2, 16.5, sg * (OUTW / 2 + 1.3), 0, "dk"))
        b.append(rr(vt, 0.36 * L, sg * (BW / 2 - 0.2), L - 40, sg * (BW / 2 + 0.4), 0, "rdf"))
    b.append(cl(vt, -32, 0, L + 32, 0) + cl(vt, 0, -34, 0, 34) + cl(vt, L, -30, L, 30))
    b.append(dimv(vt, (-CHEEK_R, OUTW / 2), (-CHEEK_R, -OUTW / 2), 18, "52"))
    b.append(dimv(vt, (L + HUB_R, BW / 2), (L + HUB_R, -BW / 2), -18, "41"))
    b.append(dimv(vt, (-CHEEK_R, -GAP / 2), (-CHEEK_R, GAP / 2), 44, "42", "GAP"))
    b.append(dimv(vt, (0, -OUTW / 2), (TAB3, -OUTW / 2), -30, "TAB", "P3 50 / P4 34"))
    b.append(leader(vt.P(GAP3 - 2, 0), vt.P(70, 40), ["BODY STARTS AT R = GAP"]))
    b.append(vlabel(380, 772, "P3 / P4 — TOP VIEW", None))

    vs = V(980, 260, 4.2)
    b.append(path([vs.P(*p) for p in [(-BW / 2, -BD / 2), (BW / 2, -BD / 2), (BW / 2, BD / 2), (BW / 2 - WALL, BD / 2),
                                       (BW / 2 - WALL, -BD / 2 + WALL), (-BW / 2 + WALL, -BD / 2 + WALL), (-BW / 2 + WALL, BD / 2), (-BW / 2, BD / 2)]], "hat"))
    b.append(circ(vs, -6, -2, 3, "g") + circ(vs, 0, -2, 3, "g") + circ(vs, 6, -2, 3, "g"))
    b.append(T(*vs.P(0, 6), "3-PIN BUS LEAD", "ls", "middle"))
    b.append(dimv(vs, (-BW / 2, -BD / 2), (BW / 2, -BD / 2), -14, "41"))
    b.append(dimv(vs, (BW / 2, -BD / 2), (BW / 2, BD / 2), -16, "32"))
    b.append(dimv(vs, (-BW / 2, BD / 2), (-BW / 2 + WALL, BD / 2), 14, "3", "WALL"))
    b.append(vlabel(980, 395, "SECTION A–A", "(U-CHANNEL, OPEN FACE UP FOR PRINTING)"))

    rows = [("L", "140", "120", "pivot to pivot"), ("Fork gap R", "41.5", "27.5", "cut ±21 wide on axis"),
            ("Cheek tab", "50", "34", "cheek plate height"), ("Servo end", "J3", "J4", "Ø42 hub; pocket +0.3"),
            ("Chamfers", "2 / 1.5", "2 / 1.5", "body / cheeks"), ("Mass (est.)", "≈ 60 g", "≈ 50 g", "PETG, 4 walls, 35 %")]
    b.append(T(1190, 160, "PARAMETERS", "h2"))
    b.append(table(1190, 172, ["", "P3", "P4", "NOTE"], rows, [86, 64, 64, 160]))
    b.append(f'<rect x="770" y="470" width="790" height="270" class="tile"/>')
    b.append(TL(790, 500, ["SIDE PROFILE (FROM PROXIMAL AXIS, mm)",
                           "Cheek arc R25 at (0,0) → tangent point A (22.66, 10.57) at 25°",
                           "→ B (13, 0.45 L) → C (16, L − 38) → D (18.19, L − 10.5) on the Ø42 hub",
                           "→ hub arc over the top → mirror back. Extrude 41 wide; chamfer the outline 2.",
                           "Cheek plate: arc R25 + lines to (±14, TAB); extrude 52 wide, chamfer 1.5, join.",
                           "Then cut the fork gap cylinder (radius GAP, 42 wide) on the proximal axis.",
                           "",
                           "WHY P3 HAS A DEEPER FORK: at R27.5 the upper-arm body hit the turret",
                           "as soon as it leaned back. At R41.5 only the cheeks pass the turret → J2 ±100°."], "pb", "start", 22))
    b.append(f'<rect x="40" y="800" width="1520" height="140" class="tile"/>')
    b.append(TL(60, 825, ["MODELLING ORDER IN FUSION (P3/P4)",
                          "1  User parameters L, GAP, TAB. Sketch the side profile on XZ (points above); extrude symmetric 41; chamfer outline edges 2.",
                          "2  Sketch the cheek plate; extrude symmetric 52; chamfer 1.5; Combine → Join. Cut the GAP cylinder (±21) on the proximal axis.",
                          "3  Insert servo STEP at (0, L), Combine → Cut (keep tool), Offset Face +0.3. Cut Ø25 horn holes through the hub.",
                          "4  Optional accents: Ø33 cap + ring groove on each cheek, light-strip slot on each side.  5  Change L/GAP/TAB → P4."], "pb", "start", 22))
    return sheet("04", "LINKS P3 & P4", "".join(b))


# ---------------- SHEET 05 ----------------
def sheet05():
    b = []
    v = V(420, 640, 3.9)
    b.append(rr(v, -BD / 2, -40, BD / 2, 0, 0, "w") + circ(v, 0, 0, HUB_R))
    b.append(side_wrist(v))
    b.append(cl(v, 0, -42, 0, JAW1 + 8) + cross(v, 0, 0, 32))
    for u, t in ((WR0, "25"), (53.1, "53.1"), (HORN5, "66"), (FL1, "70.5"), (JB1, "80"), (JAW1, f"{JAW1:.0f}")):
        b.append(ln(v, 19, u, 40, u, "ext"))
        X, Y = v.P(42, u)
        b.append(T(X, Y + 4, t, "dt"))
    X, Y = v.P(42, -6)
    b.append(T(X, Y + 4, "0 = J4 AXIS", "ds"))
    x0, x1 = obround_side()
    b.append(dimv(v, (x0, WR0), (x1, WR0), 26, f"{x1 - x0:.1f}", "P5 CARTRIDGE"))
    b.append(leader(v.P(-30, 45), v.P(-56, 46), ["P5 WRIST CARTRIDGE", "J5 ROLL SERVO INSIDE", "(SHAFT ON TOOL AXIS)"], "end"))
    b.append(leader(v.P(-30, 54.7), v.P(-56, 72), ["RED RING (ACCENT)"], "end"))
    b.append(leader(v.P(-16, 68), v.P(-56, 88), ["P6 FLANGE Ø34 × 4.5", "(GRAPHITE)"], "end"))
    b.append(leader(v.P(0, 100), v.P(-56, 110), ["P6 FIXED JAWS"], "end"))
    b.append(vlabel(420, 830, "WRIST + END EFFECTOR — SIDE", "(DIMENSIONS FROM J4 AXIS)"))

    vf = V(765, 640, 4.2)
    b.append(rr(vf, -CR, WR0 + 15, CR, WR1, 2, "w") + rr(vf, -CR, 53.1, CR, 56.4, 0, "rdf") + rr(vf, -10, WR1 - 0.5, 10, HORN5, 0, "dk"))
    b.append(end_effector_front(vf))
    b.append(cl(vf, 0, WR0 + 10, 0, JAW1 + 12))
    b.append(dimv(vf, (-CR, WR0 + 15), (CR, WR0 + 15), -18, "38", "CARTRIDGE"))
    b.append(dimv(vf, (-JY - 5, JAW1 + 2), (JY + 5, JAW1 + 2), 18, "36", "OVER JAWS"))
    b.append(dimv(vf, (-JY + 8.2, JAW0 + 18), (JY - 8.2, JAW0 + 18), -30, "≈ 9.6", "PAD GAP"))
    b.append(leader(vf.P(-JY + 7, JAW0 + 20), vf.P(-36, JAW0 + 6), ["GRIP PAD 1.6 × 12", "(ACCENT / TPU)"], "end"))
    b.append(vlabel(765, 830, "END EFFECTOR — FRONT", "(FIXED JAWS, NO GRIPPER SERVO)"))

    vd = V(1130, 470, 6.0)
    pts = [(-5, 0), (5, 0), (5, 6), (7.5, 11), (7.5, 26), (5.5, 28), (-0.5, 28), (-2.5, 26), (-2.5, 11), (-5, 6)]
    b.append(poly(vd, pts, "w") + rr(vd, 6.6, 12.5, 8.2, 24.5, 0.4, "dk") + circ(vd, 1.5, 23, 1.4, "dk2"))
    b.append(cl(vd, 0, -4, 0, 31))
    b.append(dimv(vd, (-5, 0), (5, 0), -12, "10"))
    b.append(dimv(vd, (-5, 0), (-5, 28), 30, "28", "ABOVE JAW BODY"))
    b.append(dimv(vd, (5, 6), (7.5, 11), -26, "2.5", "STEP IN"))
    b.append(dimv(vd, (-2.5, 28), (7.5, 28), 14, "10"))
    b.append(leader(vd.P(1.5, 23), vd.P(-16, 34), ["Ø2.8 HOLE"], "end"))
    b.append(vlabel(1130, 560, "JAW PROFILE (×2, MIRRORED)", "(8 THICK, EDGES CHAMFERED 0.8)"))

    b.append(T(1250, 160, "P6 END EFFECTOR", "h2"))
    rows = [("Flange", "Ø34 × 4.5, graphite"), ("Jaw body", "18 × 36 × 9.5"), ("Jaws", "2 × (10 × 8 × 28)"),
            ("Jaw centres", "± 13 from axis"), ("Mounting", "4 screws to J5 horn"), ("Mass (est.)", "≈ 25 g")]
    b.append(table(1250, 172, ["ITEM", "VALUE"], rows, [110, 200]))
    b.append(TL(1250, 340, ["• One printed part (colour change at the", "  flange gives the graphite ring).",
                            "• The flange is the tool interface: a", "  powered gripper can bolt on later",
                            "  without touching the arm.",
                            "• Replaces palm, cover, 2 fingers, pads,", "  lead screw, nuts, sliders, bearings."], "p", "start", 16))
    b.append(f'<rect x="900" y="640" width="660" height="300" class="tile"/>')
    b.append(TL(920, 668, ["P5 WRIST CARTRIDGE",
                           "Capsule section: two R19 ends 20.4 apart (x −41.7 … 16.7), 38 wide.",
                           "The J5 servo shaft is ON the tool axis, so the capsule sits 12.5 back.",
                           "Height 25 → 64 from J4; top edges chamfered 2; Ø24 horn hole in the top.",
                           "Red ring = groove 3.5 high at 53–56.5, filled with red (accent).",
                           "Fork gap R25.5 + everything below the J4 axis removed between the",
                           "cheeks, so the wrist pitches ±70° without touching the forearm.",
                           "",
                           "GRIPPER LATER: put a gripper servo on the P6 flange, not in the arm."], "pb", "start", 24))
    b.append(f'<rect x="40" y="860" width="840" height="80" class="tile"/>')
    b.append(TL(60, 888, ["KEY INTERFACES  J4 → cartridge 25 · red ring 53.1 · J5 horn face 66 · jaw body 70.5–80 · tip 107",
                          "P6 is centred on the J5 roll axis, so the jaws don't orbit when the wrist rolls."], "pb", "start", 20))
    return sheet("05", "WRIST & END EFFECTOR", "".join(b))


# ---------------- SHEET 06 ----------------
def sheet06():
    b = []
    m_s = 55
    items = [(60, 75), (m_s, L1 - 12.5), (50, L1 + 65), (m_s, L1 + L2 - 12.5), (30, L1 + L2 + 44),
             (m_s, L1 + L2 + 45.5), (25, L1 + L2 + 84), (100, L1 + L2 + 97)]

    def tq(o):
        return sum(m * (d - o) for m, d in items if d > o) / 10000
    t2, t3, t4 = tq(0), tq(L1), tq(L1 + L2)
    rows = [("J1", "base yaw", "STS3215-C018", "inertia only", "10", "30", "—", "continuous"),
            ("J2", "shoulder", "STS3250", f"{t2:.1f}", "16", "50", f"{50 / t2:.1f}×", "±100°"),
            ("J3", "elbow", "STS3215-C018", f"{t3:.1f}", "10", "30", f"{30 / t3:.1f}×", "±85°"),
            ("J4", "wrist pitch", "STS3215-C018", f"{t4:.1f}", "10", "30", f"{30 / t4:.1f}×", "±70°"),
            ("J5", "wrist roll", "STS3215-C018", "≈ 0", "10", "30", "—", "continuous")]
    b.append(T(40, 58, "SERVO SELECTION — WORST CASE: ARM STRAIGHT & HORIZONTAL, 100 g PAYLOAD", "h2"))
    b.append(table(40, 72, ["JOINT", "ROLE", "SERVO (12 V)", "LOAD kg·cm", "RATED", "STALL", "STALL / LOAD", "RANGE"], rows,
                   [56, 90, 120, 100, 60, 60, 100, 84], hl=lambda i, r: i == 1))
    b.append(TL(40, 222, [f"Masses: servo 55 g (STS3250 74.5 g sits in P2, no moment on J2), P3 60, P4 50, P5 30, P6 25 g, payload 100 g",
                          "between the jaws (97 mm past J4). Removing the gripper servo + palm cut the J2 load from 13.2 to "
                          f"{t2:.1f} kg·cm.",
                          "J2 keeps the STS3250: the load is at the STS3215's 10 kg·cm rating, so the extra margin is worth it.",
                          "Ranges = clash-free sweeps in the Fusion model, one joint at a time, with 5° margin."], "p", "start", 16))

    b.append(T(40, 330, "WIRING — ONE BUS, ONE SUPPLY", "h2"))
    y = 370
    b.append(f'<rect x="40" y="{y}" width="120" height="50" rx="6" class="w"/>' + T(100, y + 22, "12 V ≥ 5 A", "pb", "middle") + T(100, y + 38, "PSU", "ts", "middle"))
    b.append(f'<rect x="200" y="{y}" width="140" height="50" rx="6" class="w"/>' + T(270, y + 22, "BUS ADAPTER (A)", "pb", "middle") + T(270, y + 38, "Waveshare", "ts", "middle"))
    b.append(f'<rect x="200" y="{y + 90}" width="140" height="40" rx="6" class="w"/>' + T(270, y + 115, "PC / Pi (USB)", "pb", "middle"))
    b.append(f'<line x1="160" y1="{y + 25}" x2="200" y2="{y + 25}" class="ln"/><line x1="270" y1="{y + 50}" x2="270" y2="{y + 90}" class="ln"/>')
    for i in range(5):
        x = 380 + i * 92
        b.append(f'<line x1="{x - 40 if i else 340}" y1="{y + 25}" x2="{x}" y2="{y + 25}" class="ln" style="stroke-width:2"/>')
        b.append(f'<rect x="{x}" y="{y + 5}" width="52" height="40" rx="5" class="dk"/>' +
                 f'<text x="{x + 26}" y="{y + 25}" text-anchor="middle" style="font-size:12px;font-weight:700;fill:#fff">J{i + 1}</text>' +
                 f'<text x="{x + 26}" y="{y + 39}" text-anchor="middle" style="font-size:9px;fill:#ddd">ID {i + 1}</text>')
    b.append(TL(380, y + 75, ["Servo-supplied 3-pin leads daisy-chain J1 → J5 (each servo has 2 ports).",
                              "Set IDs 1–5 one servo at a time (Feetech FD software or LeRobot tools) before assembly.",
                              "Set software angle limits to the RANGE column so the arm can't drive into itself."], "p", "start", 16))

    b.append(f'<rect x="900" y="40" width="660" height="560" class="tile"/>')
    b.append(TL(920, 70, ["BUILDING IT IN AUTODESK FUSION",
                          "Do you need an STL of the arm?  NO. Fusion builds it as solids; STL is",
                          "what you EXPORT for the slicer.",
                          "",
                          "Servo model (STEP) for the pockets:",
                          "github.com/TheRobotStudio/SO-ARM100/blob/main/STEP/SO100/STS3215_03a.step",
                          "",
                          "The finished model is already in concept2/3d:",
                          "  ULNA_concept2_stylised.f3d  — open in Fusion (timeline + joints)",
                          "  ULNA_concept2_stylised.step — any CAD",
                          "  stl/ — one file per printed body and accent",
                          "",
                          "1  Parameters: L1 140, L2 120, GAP 42, CHEEK 5, HUB 42, BODY_W 41,",
                          "    BODY_D 32, WALL 3, CLR 0.3, FORK_P3 41.5, FORK_P4 27.5.",
                          "2  Insert the servo STEP 5× on the J1–J5 axes (sheet 01 z-values).",
                          "3  One component per part P1–P6; pockets = Combine → Cut + CLR.",
                          "4  As-built revolute joints at each axis, with the RANGE limits.",
                          "5  Inspect → Interference while driving each joint."], "pb", "start", 24))
    b.append(f'<rect x="900" y="620" width="660" height="320" class="tile"/>')
    b.append(TL(920, 650, ["CHECK BEFORE ORDERING / PRINTING",
                           "• Horn screw size & idle-hub thread: measure from STEP or a real servo.",
                           "• Confirm 12 V SKUs: STS3215-C018 (30 kg·cm) and STS3250 (50 kg·cm).",
                           "• Print P3 first and test-fit two servos before printing the rest.",
                           "• Ranges were swept one joint at a time — check combined poses",
                           "  (e.g. J2 far back + J3 folded) before running motion code.",
                           "",
                           "TOTAL BUILD: 6 printed parts · 5 servos · 1 adapter · 1 PSU",
                           "2 fastener types (+ servo-supplied screws) · accents optional."], "pb", "start", 24))
    b.append(f'<rect x="40" y="540" width="830" height="400" class="tile"/>')
    b.append(TL(60, 570, ["ZERO POSE & CALIBRATION",
                          "All servos at position 2048 (mid-range) = arm straight up as on sheet 01.",
                          "Fit each horn/cheek at that position so joint limits stay symmetric.",
                          "",
                          "MASS (est.)  ≈ 0.55 kg total: servos ≈ 295 g + printed parts ≈ 260 g.",
                          "",
                          "POWER  5 servos on one 12 V bus; 5 A covers a couple of servos",
                          "stalling briefly. Use a switched supply; never hot-plug the bus.",
                          "",
                          "NEXT STEP — GRIPPER",
                          "When the arm moves well, design a gripper module that bolts to the",
                          "P6 flange (its own servo + jaws). The arm itself stays unchanged."], "pb", "start", 24))
    return sheet("06", "SERVOS, ELECTRONICS & CAD GUIDE", "".join(b))


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    names = [f() for f in (sheet01, sheet02, sheet03, sheet04, sheet05, sheet06)]
    print("\n".join(names))
