"""Draw to-scale views of crawler v5 from params.py. Output: crawler_v5_drawing.svg"""
import sys, math, os
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from params import *

W, H = 2200, 1520
o = []
def a(s): o.append(s)
DIM = "#b71c1c"

def line(x1, y1, x2, y2, c="#333", w=1.2, dash=None):
    d = f' stroke-dasharray="{dash}"' if dash else ""
    a(f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" stroke="{c}" stroke-width="{w}"{d}/>')
def rect(x, y, w, h, fill="none", stroke="#333", sw=1.2, rx=0, dash=None):
    d = f' stroke-dasharray="{dash}"' if dash else ""
    a(f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}" rx="{rx}"{d}/>')
def circ(x, y, r, fill="none", stroke="#333", sw=1.2, dash=None):
    d = f' stroke-dasharray="{dash}"' if dash else ""
    a(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="{r:.1f}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}"{d}/>')
def text(x, y, s, size=12, c="#222", anchor="middle", bold=False):
    b = ' font-weight="bold"' if bold else ""
    a(f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" fill="{c}" text-anchor="{anchor}"{b}>{s}</text>')
def arrow(x1, y1, x2, y2, c=DIM):
    line(x1, y1, x2, y2, c, 1)
    ang = math.atan2(y2 - y1, x2 - x1)
    for (px, py), d in (((x2, y2), ang), ((x1, y1), ang + math.pi)):
        for k in (0.35, -0.35):
            a(f'<line x1="{px:.1f}" y1="{py:.1f}" x2="{px - 7*math.cos(d+k):.1f}" y2="{py - 7*math.sin(d+k):.1f}" stroke="{c}" stroke-width="1"/>')
def dim_h(x1, x2, y, label, ext=None, size=11):
    if ext is not None:
        line(x1, ext, x1, y + 4, DIM, .6); line(x2, ext, x2, y + 4, DIM, .6)
    arrow(x1, y, x2, y); text((x1 + x2) / 2, y - 4, label, size, DIM)
def dim_v(x, y1, y2, label, ext=None, side=-1, size=11):
    if ext is not None:
        line(ext, y1, x + 4 * (-side), y1, DIM, .6); line(ext, y2, x + 4 * (-side), y2, DIM, .6)
    arrow(x, y1, x, y2)
    tx = x + side * 5
    a(f'<text x="{tx:.1f}" y="{(y1 + y2) / 2:.1f}" font-size="{size}" fill="{DIM}" text-anchor="middle" transform="rotate(-90 {tx:.1f} {(y1 + y2) / 2:.1f})">{label}</text>')
def hatch(x, y, w, h, label):
    rect(x, y, w, h, "#d7ccc8", "#8d6e63", 1)
    for i in range(0, int(w), 14):
        line(x + i, y + h, x + i + 10, y, "#a1887f", .8)
    text(x + w / 2, y + h / 2 + 4, label, 11, "#4e342e", "middle", True)

# colours
BLUE, BLUE_D, STEEL, DARK = "#1976d2", "#0d47a1", "#90a4ae", "#37474f"
SENS = {"rgb": ("#2e7d32", "#a5d6a7"), "tof": ("#d84315", "#ef9a9a")}

a(f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" font-family="Arial, Helvetica, sans-serif">')
a(f'<rect width="{W}" height="{H}" fill="#ffffff"/>')
text(30, 38, "Under-vehicle inspection crawler v5: dimensioned concept (engine-off inspection)", 24, "#111", "start", True)
text(30, 60, "All dimensions in mm. Scale differs per view and is stated on each. Concept sizes, not manufacturing drawings. Telescoping stages and the yaw/tilt/pitch drives are simplified. v5: thermal camera and ultrasound mic deferred; head has RGB + 8x8 ToF; 6 proximity ToF on the boom.", 12, "#555", "start")

# ---------- helpers for the chassis (side view) ----------
def side_chassis(X, Z, S):
    for sx in (-1, 1):
        circ(X(sx * WHEEL_X), Z(WHEEL_R), S * WHEEL_R, "#222", "#000"); circ(X(sx * WHEEL_X), Z(WHEEL_R), S * 14, "#999", "#666")
    rect(X(-BASE_L / 2), Z(BASE_Z1), S * BASE_L, S * (BASE_Z1 - BASE_Z0), DARK, "#222", rx=3)
    rect(X(YAW_X - TURNTABLE_D / 2), Z(TURNTABLE_TOP), S * TURNTABLE_D, S * (TURNTABLE_TOP - BASE_Z1), STEEL, DARK, 1)
    rect(X(FRONT_CAM["x"] - 6), Z(FRONT_CAM["z"] + FRONT_CAM["h"] / 2), S * FRONT_CAM["d"], S * FRONT_CAM["h"], "#2e7d32", "#111", 1)
    for sx in (-1, 1):
        rect(X(sx * UP_CAM["x"] - UP_CAM["w"] / 2), Z(BASE_Z1 + UP_CAM["d"]), S * UP_CAM["w"], S * UP_CAM["d"], "#2e7d32", "#111", 1)

def head_side(Xc, Yc, S, angle_deg=0, opacity=1.0):
    """head in side profile, axis at (Xc, Yc) px, tilt angle counter-clockwise (up) in degrees."""
    a(f'<g transform="rotate({-angle_deg} {Xc:.1f} {Yc:.1f})" opacity="{opacity}">')
    rect(Xc - S * HEAD_T / 2, Yc - S * HEAD_H / 2, S * HEAD_T, S * HEAD_H, "#263238", "#000", 1)
    rect(Xc + S * HEAD_T / 2, Yc - S * 8, S * 12, S * 16, "#a5d6a7", "#2e7d32", .8)               # camera / sensor block
    rect(Xc + S * HEAD_T / 2, Yc - S * PROBE_SLEEVE_D / 2, S * PROBE_SLEEVE_L, S * PROBE_SLEEVE_D, "#b0bec5", "#37474f", 1)  # probe sleeve
    rect(Xc + S * (HEAD_T / 2 + PROBE_SLEEVE_L - 10), Yc - S * PROBE_PLUNGER_D / 2, S * (PROBE_TIP - HEAD_T / 2 - PROBE_SLEEVE_L + 10), S * PROBE_PLUNGER_D, "#455a64", "#111", 1)
    a('</g>')

# =============== A. SIDE VIEW, FOLDED (S = 1.0) ===============
S = 1.0
oxA, oyA = 330, 300
XA = lambda x: oxA + S * x
ZA = lambda z: oyA - S * z
text(oxA, 105, "SIDE VIEW, folded, 1 : 1 (driving under the car)", 14, "#111", "middle", True)
line(30, ZA(0), 700, ZA(0), "#888", 2)
hatch(XA(-320), ZA(100) - 34, 680, 34, "car underside: example with 100 mm clearance")
side_chassis(XA, ZA, S)
y0 = YAW_X
rect(XA(y0), ZA(BOOM_TOP), S * L1, S * BOOM_SECT1, BLUE, BLUE_D, 1)                                            # rigid first half
rect(XA(y0 + L1), ZA(BOOM_TOP), S * STAGE_L, S * BOOM_SECT1, "#1565c0", BLUE_D, 1)                            # stage 1
rect(XA(y0 + L1), ZA(BOOM_Z + BOOM_SECT2 / 2), S * STAGE_L, S * BOOM_SECT2, "none", "#cfd8dc", 1, dash="3 2")  # stage 2 (nested)
rect(XA(y0 + L1 + 4), ZA(BOOM_Z + BOOM_SECT3 / 2), S * STAGE_L, S * BOOM_SECT3, "none", "#cfd8dc", 1, dash="3 2")
rect(XA(y0 + L1 + STAGE_L), ZA(BOOM_Z + 4), S * STUB, S * 8, STEEL, DARK, 1)                                   # stub to the head axis
circ(XA(y0 + L1), ZA(BOOM_TOP), 4, "#fff", "#000", 1.5)                                                         # pitch hinge on the top edge
for _n, (_p, _px, _py, _pz, _f) in PROX.items():
    if _f == "+z":
        _x0 = y0 + _px if _p == "boom_a_link" else y0 + L1 + _px
        _z0 = BOOM_Z + _pz if _p == "boom_a_link" else BOOM_TOP + _pz
        rect(XA(_x0 - PROX_SIZE["w"] / 2), ZA(_z0 + PROX_SIZE["t"] / 2), S * PROX_SIZE["w"], S * PROX_SIZE["t"], "#d84315", "#7f0000", 1)
hxA = y0 + L1 + STAGE_L + STUB
head_side(XA(hxA), ZA(BOOM_Z), S)
text(XA(-160), ZA(30) + 4, "battery + compute + drives", 10, "#cfd8dc")
dim_h(XA(-BASE_L / 2), XA(BASE_L / 2), ZA(0) + 44, f"chassis length {BASE_L}", ext=ZA(BASE_Z0))
dim_h(XA(-WHEEL_X), XA(WHEEL_X), ZA(0) + 22, f"wheelbase {2*WHEEL_X}")
dim_v(XA(BASE_L / 2) + 46, ZA(0), ZA(75), "75 folded", ext=XA(BASE_L / 2) + 14)
dim_v(XA(BASE_L / 2) + 72, ZA(75), ZA(100), "25", ext=XA(BASE_L / 2) + 14)
text(XA(0), ZA(0) + 72, "blue = first half and telescoping tubes folded flat; white dot = pitch hinge on the top edge; green = cameras; red on the tube = proximity ToF (flush, 1 mm proud)", 11, "#555")

# =============== B. SIDE VIEW, WORKING POSES (S = 0.7) ===============
S = 0.7
oxB, oyB = 440, 930
XB = lambda x: oxB + S * x
ZB = lambda z: oyB - S * z
text(oxB + 150, 392, "SIDE VIEW, working poses, 1 : 1.43", 14, "#111", "middle", True)
line(30, ZB(0), 900, ZB(0), "#888", 2)
hatch(XB(-320), ZB(700) - 30, 640, 30, "car underside: example with 700 mm clearance (tall van or lifted truck)")
side_chassis(XB, ZB, S)
pvx, pvy = XB(y0), ZB(BOOM_Z)                       # shoulder pivot (screen)
q1, q2 = STROKE_EACH, STROKE_EACH
def arm(sh, el, opacity, dash=None):
    d = f' stroke-dasharray="{dash}"' if dash else ""
    c, sn = math.cos(math.radians(sh)), math.sin(math.radians(sh))
    a(f'<g transform="translate({pvx:.1f} {pvy:.1f}) rotate({-sh})" opacity="{opacity}"><rect x="0" y="{-S*BOOM_SECT1/2:.1f}" width="{S*L1:.1f}" height="{S*BOOM_SECT1:.1f}" fill="{BLUE}" stroke="{BLUE_D}" stroke-width="1.1"{d}/></g>')
    lx, lz = L1, BOOM_SECT1 / 2
    hx_, hy_ = pvx + S * (lx * c - lz * sn), pvy - S * (lx * sn + lz * c)
    a(f'<g transform="translate({hx_:.1f} {hy_:.1f}) rotate({-(sh+el)})" opacity="{opacity}">')
    def lr(x0, x1, z0, z1, fill, stroke):
        a(f'<rect x="{S*x0:.1f}" y="{-S*z1:.1f}" width="{S*(x1-x0):.1f}" height="{S*(z1-z0):.1f}" fill="{fill}" stroke="{stroke}" stroke-width="1.1"{d}/>')
    lr(0, STAGE_L, -BOOM_SECT1, 0, "#1565c0", BLUE_D)
    lr(q1, q1 + STAGE_L, -12 - BOOM_SECT2 / 2, -12 + BOOM_SECT2 / 2, "#90a4ae", DARK)
    lr(q1 + q2, q1 + q2 + STAGE_L, -12 - BOOM_SECT3 / 2, -12 + BOOM_SECT3 / 2, "#b0bec5", DARK)
    lr(q1 + q2 + STAGE_L, q1 + q2 + STAGE_L + STUB, -16, -8, "#b0bec5", DARK)
    hx = q1 + q2 + STAGE_L + STUB
    lr(hx - HEAD_T / 2, hx + HEAD_T / 2, -12 - HEAD_H / 2, -12 + HEAD_H / 2, "#263238", "#000")
    lr(hx + HEAD_T / 2, hx + HEAD_T / 2 + PROBE_SLEEVE_L, -12 - PROBE_SLEEVE_D / 2, -12 + PROBE_SLEEVE_D / 2, "#b0bec5", DARK)
    lr(hx + HEAD_T / 2 + PROBE_SLEEVE_L - 10, hx + PROBE_TIP, -12 - PROBE_PLUNGER_D / 2, -12 + PROBE_PLUNGER_D / 2, "#455a64", "#111")
    a('</g>')
    circ(hx_, hy_, 4, "#fff", "#000", 1.3)
arm(0, 0, 0.4, "5 3")          # level, fully extended (ghost)
arm(90, 90, 0.45, "5 3")       # L shape (bends backward; yaw 180 deg puts it in front)
arm(90, 0, 1.0)                # both halves vertical
circ(pvx, pvy, 5, "#fff", "#000", 1.5)
dim_v(XB(-80) + 150, ZB(0), ZB(686), "probe tip up to 686", ext=XB(-80) + 40)
dim_h(XB(y0), XB(y0 + L1 + STAGE_L + STROKE + STUB), ZB(0) + 62, f"level reach from the yaw axis {L1 + STAGE_L + STROKE + STUB} (head axis); 214 mm past the front edge", ext=ZB(BOOM_Z))
text(pvx - 12, pvy - 24, "shoulder (yaw axis)", 10, "#333", "end")
text(XB(y0 + 120), ZB(BOOM_Z) - 70, "elbow", 10, "#333", "start")
text(XB(330), ZB(BOOM_Z) - 30, "dashed: level and fully out", 10, "#555")
text(40, ZB(230) - 20, "dashed: L shape (yaw 180 deg turns it to the front)", 10, "#555", "start")

# =============== C. TOP VIEW (S = 0.6) ===============
S = 0.6
cx, cy = 1240, 600
TX = lambda x: cx + S * x
TY = lambda y: cy - S * y
text(cx, 205, "TOP VIEW, boom sweep, 1 : 1.67", 14, "#111", "middle", True)
rect(TX(-BASE_L / 2), TY(BASE_W / 2), S * BASE_L, S * BASE_W, DARK, "#222", rx=3)
for sx in (-1, 1):
    for sy in (-1, 1):
        rect(TX(sx * WHEEL_X - WHEEL_R), TY(sy * WHEEL_Y + WHEEL_W / 2), S * 2 * WHEEL_R, S * WHEEL_W, "#111", "#000")
R_REACH = L1 + STAGE_L + STROKE + STUB
circ(TX(YAW_X), TY(0), S * R_REACH, "none", BLUE, 1.2, dash="7 5")
for ang in (90, 180, -90):
    r = math.radians(ang)
    ex, ey = TX(YAW_X + R_REACH * math.cos(r)), TY(R_REACH * math.sin(r))
    line(TX(YAW_X), TY(0), ex, ey, "#90caf9", BOOM_SECT1 * S)
    rect(ex - 4, ey - 4, 8, 8, "#263238", "#000", 1)
# folded boom pointing forward
line(TX(YAW_X), TY(0), TX(YAW_X + L1 + STAGE_L), TY(0), BLUE, BOOM_SECT1 * S)
rect(TX(YAW_X + L1 + STAGE_L), TY(2), S * STUB, 4, STEEL, DARK, .8)
rect(TX(hxA) - 2, TY(HEAD_W / 2), 4, S * HEAD_W, "#263238", "#000", 1)
circ(TX(YAW_X), TY(0), S * TURNTABLE_D / 2, STEEL, DARK, 1.5)
for sx in (-1, 1):
    rect(TX(sx * UP_CAM["x"]) - 7, TY(11), 14, 13, "#2e7d32", "#111", 1)
rect(TX(FRONT_CAM["x"]) - 3, TY(FRONT_CAM["w"] / 2), 6, S * FRONT_CAM["w"], "#2e7d32", "#111", 1)
def arc(r, sweep_deg, ccw, col, cxm):
    n = 50; pts = []
    for i in range(n + 1):
        t = math.radians((sweep_deg * i / n) * (1 if ccw else -1))
        pts.append((TX(cxm + r * math.cos(t)), TY(r * math.sin(t))))
    a(f'<polyline points="{" ".join(f"{x:.1f},{y:.1f}" for x, y in pts)}" fill="none" stroke="{col}" stroke-width="1.6" stroke-dasharray="2 3"/>')
    (x1, y1), (x2, y2) = pts[-2], pts[-1]
    ang = math.atan2(y2 - y1, x2 - x1)
    for k in (0.4, -0.4):
        a(f'<line x1="{x2:.1f}" y1="{y2:.1f}" x2="{x2 - 9*math.cos(ang+k):.1f}" y2="{y2 - 9*math.sin(ang+k):.1f}" stroke="{col}" stroke-width="1.6"/>')
arc(R_REACH + 16, YAW_LIMIT, True, "#2e7d32", YAW_X)
arc(R_REACH + 30, YAW_LIMIT, False, "#ef6c00", YAW_X)
text(TX(YAW_X), TY(-R_REACH) + 56, f"yaw turns {2*YAW_LIMIT} deg in total (+-{YAW_LIMIT}, green and orange arcs), no slip ring", 12, "#1565c0")
text(TX(YAW_X), TY(-R_REACH) + 74, f"dashed circle = head reach {R_REACH} from the yaw axis; {R_REACH - OVERALL_W // 2 + YAW_X * 0} mm past the wheels sideways", 12, "#1565c0")
text(TX(YAW_X), TY(-R_REACH) + 92, "boom shown folded forward and extended at 90, 180 and -90 degrees", 11, "#555")

# =============== D. FRONT VIEW, FOLDED (S = 1.0) ===============
S = 1.0
fx, fy = 1240, 1335
FX = lambda y: fx + S * y
FZ = lambda z: fy - S * z
text(fx, 1228, "FRONT VIEW, folded, 1 : 1", 14, "#111", "middle", True)
line(1000, FZ(0), 1480, FZ(0), "#888", 2)
for sy in (-1, 1):
    rect(FX(sy * WHEEL_Y - WHEEL_W / 2), FZ(2 * WHEEL_R), S * WHEEL_W, S * 2 * WHEEL_R, "#222", "#000", rx=6)
rect(FX(-BASE_W / 2), FZ(BASE_Z1), S * BASE_W, S * (BASE_Z1 - BASE_Z0), DARK, "#222", rx=3)
rect(FX(-HEAD_W / 2), FZ(BOOM_Z + HEAD_H / 2), S * HEAD_W, S * HEAD_H, "#263238", "#000", 1)
for key, s_ in HEAD_SENSORS.items():
    rect(FX(s_["y"] - s_["w"] / 2), FZ(BOOM_Z + s_["h"] / 2), S * s_["w"], S * s_["h"], SENS[key][1], SENS[key][0], 1)
circ(FX(0), FZ(BOOM_Z), S * PROBE_SLEEVE_D / 2, "#b0bec5", "#37474f", 1.2); circ(FX(0), FZ(BOOM_Z), S * 3, "#455a64")
dim_h(FX(-OVERALL_W / 2), FX(OVERALL_W / 2), FZ(0) + 28, f"overall width {OVERALL_W}", ext=FZ(WHEEL_R))
dim_h(FX(-WHEEL_Y), FX(WHEEL_Y), FZ(0) + 52, f"track {2*WHEEL_Y}")
dim_v(FX(OVERALL_W / 2) + 36, FZ(0), FZ(75), "75", ext=FX(OVERALL_W / 2) - 6)

# =============== E. HEAD FRONT VIEW (S = 3.8) ===============
S = 3.8
hx0, hy0 = 1780, 190
HX = lambda y: hx0 + S * y
HZ = lambda z: hy0 - S * z
text(hx0, 105, "SENSOR HEAD, front view, 3.8 : 1", 14, "#111", "middle", True)
rect(HX(-HEAD_W / 2), HZ(HEAD_H / 2), S * HEAD_W, S * HEAD_H, "#263238", "#000", rx=6)
for key, s_ in HEAD_SENSORS.items():
    rect(HX(s_["y"] - s_["w"] / 2), HZ(s_["h"] / 2), S * s_["w"], S * s_["h"], SENS[key][1], SENS[key][0], 2, rx=2)
    circ(HX(s_["y"]), HZ(0), S * min(s_["w"], s_["h"]) * 0.28, SENS[key][0])
circ(HX(0), HZ(0), S * 11, "none", "#fff", 1.2, dash="3 2")                                  # gimbal ring
circ(HX(0), HZ(0), S * PROBE_SLEEVE_D / 2, "#b0bec5", "#37474f", 1.5); circ(HX(0), HZ(0), S * 3, "#455a64")
dim_h(HX(-HEAD_W / 2), HX(HEAD_W / 2), HZ(HEAD_H / 2) - 12, f"{HEAD_W}")
dim_v(HX(-HEAD_W / 2) - 14, HZ(HEAD_H / 2), HZ(-HEAD_H / 2), f"{HEAD_H}")
circ(HX(HEAD_SENSORS["rgb"]["y"]), HZ(0), S * RING_LED_D / 2, "none", "#f9a825", 2, dash="2 2")
for _i in range(8):
    _a = _i * math.pi / 4
    circ(HX(HEAD_SENSORS["rgb"]["y"]) + S * RING_LED_D / 2 * math.cos(_a), HZ(0) - S * RING_LED_D / 2 * math.sin(_a), 3, "#fff59d", "#f9a825", 1)
_t = HEAD_SENSORS["tof"]
for _r in range(8):
    for _c in range(8):
        circ(HX(_t["y"] - _t["w"] / 2 + (_c + .5) * _t["w"] / 8), HZ(_t["h"] / 2 - (_r + .5) * _t["h"] / 8), 0.9, "#7f0000", "none")
leg = [("RGB camera module, 16 x 16, with LED ring light (dashed)", "rgb"), ("multi-zone ToF 8 x 8 zones, 12 x 12 (centre zone = stand-off)", "tof")]
for i, (lab, key) in enumerate(leg):
    ly = HZ(-HEAD_H / 2) + 34 + i * 20
    rect(hx0 - 170, ly - 11, 13, 13, SENS[key][1], SENS[key][0], 1.5)
    text(hx0 - 150, ly, lab, 12, SENS[key][0], "start", True)
ly = HZ(-HEAD_H / 2) + 34 + 2 * 20
circ(hx0 - 163, ly - 5, 6, "#b0bec5", "#37474f", 1.5)
text(hx0 - 150, ly, f"thickness probe on a self-aligning gimbal (+-{GIMBAL_LIMIT} deg), sleeve {PROBE_SLEEVE_D}", 12, "#37474f", "start", True)

# =============== F. HEAD TILT (S = 3.5) ===============
S = 3.5
tx0, ty0 = 1850, 530
text(1790, 385, f"HEAD TILT +-{TILT_LIMIT} deg ({2*TILT_LIMIT} deg total), side view, 3.5 : 1", 14, "#111", "middle", True)
tube_end = tx0 - S * STUB
rect(1590, ty0 - S * BOOM_SECT3 / 2, tube_end - 1590, S * BOOM_SECT3, "#b0bec5", DARK, 1.2)
text(1650, ty0 - 40, "boom tube (stage 3)", 11, DARK, "middle")
rect(tube_end, ty0 - S * 4, S * STUB, S * 8, STEEL, DARK, 1.2)
circ(tx0, ty0, S * PROBE_TIP, "none", "#999", 1, dash="4 4")
for ang, op in ((180, 0.3), (90, 0.5), (0, 1.0)):
    head_side(tx0, ty0, S, ang, op)
circ(tx0, ty0, 4, "#fff", "#000", 1.5)
text(tx0 + S * PROBE_TIP + 8, ty0 + 4, "0", 12, DIM, "start", True)
text(tx0, ty0 - S * PROBE_TIP - 10, "90 (up)", 12, DIM, "middle", True)
text(tube_end + 8, ty0 - S * PROBE_TIP + 38, "180 (faces the boom)", 11, DIM, "middle", True)
dim_h(tube_end, tx0 - S * PROBE_TIP, ty0 + S * 26, f"clear by {STUB - PROBE_TIP}", ext=ty0 + S * 8, size=11)
dim_h(tube_end, tx0, ty0 + S * 40, f"axis {STUB} ahead of the tube end", ext=ty0 + S * 10)

# =============== G. PITCH HINGE DETAIL (S = 2) ===============
S = 2.0
gx, gy = 1690, 1090
text(1790, 735, "PITCH HINGE on the top edge, 2 : 1", 14, "#111", "middle", True)
def gr(x0, x1, z0, z1, fill, stroke, angle=0, op=1.0, dash=None):
    d = f' stroke-dasharray="{dash}"' if dash else ""
    a(f'<g transform="translate({gx} {gy}) rotate({-angle})" opacity="{op}"><rect x="{S*x0:.1f}" y="{-S*z1:.1f}" width="{S*(x1-x0):.1f}" height="{S*(z1-z0):.1f}" fill="{fill}" stroke="{stroke}" stroke-width="1.2"{d}/></g>')
gr(-45, 0, -BOOM_SECT1, 0, BLUE, BLUE_D)
gr(0, STAGE_L, -BOOM_SECT1, 0, "none", BLUE_D, 0, 1.0, "4 3")
gr(0, STAGE_L, -BOOM_SECT1, 0, "#1565c0", BLUE_D, 90, 0.9)
gr(0, 40, -BOOM_SECT1, 0, "#1565c0", BLUE_D, 45, 0.45)
circ(gx, gy, 6, "#fff", "#000", 2)
text(gx - 40, gy + 20, "first half", 11, "#ffffff", "middle")
text(gx + 140, gy - 6, "0 deg (folded, dashed)", 11, "#555", "middle")
text(gx + 40, gy - 200, "90 deg", 11, DIM, "start", True)
text(gx + 12, gy + 42, "hinge pin on the top edge", 11, "#000", "start")
text(1900, gy + 70, "With the pin on the top edge the second half stands up beside the first half instead of hitting it.", 11, "#555")

# =============== H. PROBE GIMBAL (S = 6) ===============
S = 6.0
px0, py0 = 1700, 1345
text(1790, 1225, f"PROBE GIMBAL (passive, +-{GIMBAL_LIMIT} deg), side view, 6 : 1", 14, "#111", "middle", True)
rect(px0 - S * HEAD_T, py0 - S * HEAD_H / 2, S * HEAD_T, S * HEAD_H, "#263238", "#000", 1)
def probe_at(angle, op, dash=None):
    a(f'<g transform="rotate({-angle} {px0:.1f} {py0:.1f})" opacity="{op}">')
    rect(px0, py0 - S * PROBE_SLEEVE_D / 2, S * PROBE_SLEEVE_L, S * PROBE_SLEEVE_D, "#b0bec5", "#37474f", 1.2, dash=dash)
    rect(px0 + S * (PROBE_SLEEVE_L - 10), py0 - S * PROBE_PLUNGER_D / 2, S * (PROBE_TIP - HEAD_T / 2 - PROBE_SLEEVE_L + 10), S * PROBE_PLUNGER_D, "#455a64", "#111", 1.2)
    a('</g>')
probe_at(GIMBAL_LIMIT, 0.35, "4 3"); probe_at(-GIMBAL_LIMIT, 0.35, "4 3"); probe_at(0, 1.0)
circ(px0, py0, 5, "#4fc3f7", "#0277bd", 1.5)
text(px0 + S * 14, py0 - S * 15, f"+{GIMBAL_LIMIT}", 11, DIM, "start", True)
text(px0 + S * 14, py0 + S * 17, f"-{GIMBAL_LIMIT}", 11, DIM, "start", True)
dim_h(px0 + S * (PROBE_TIP - HEAD_T / 2 - PROBE_STROKE), px0 + S * (PROBE_TIP - HEAD_T / 2), py0 + S * 14, f"spring stroke {PROBE_STROKE}", ext=py0 + S * 3)
text(px0 - S * HEAD_T - 8, py0 + 4, "head", 11, "#333", "end")
text(1900, 1478, "The gimbal lets the probe settle flat on the metal even if the boom is a few degrees off square.", 11, "#555")

# =============== KEY NUMBERS ===============
kx, ky = 40, 1060
text(kx + 400, ky - 24, "KEY NUMBERS", 14, "#111", "middle", True)
rows = [
    ("Folded size", f"{BASE_L} x {OVERALL_W} mm, 75 mm high (the head is the tallest part)"),
    ("Fits under", f"cars with {75 + CLEARANCE_MARGIN} mm or more of real clearance (keeps a {CLEARANCE_MARGIN} mm margin)"),
    ("Drive", f"4 rubber wheels, dia {2*WHEEL_R}, skid-steer, wheelbase {2*WHEEL_X}, track {2*WHEEL_Y}; about 13 kg"),
    ("Yaw", f"turntable at x = {YAW_X}, turns {2*YAW_LIMIT} deg (+-{YAW_LIMIT}), no slip ring"),
    ("Shoulder", f"first half {L1} lifts 0 to {SHOULDER_MAX} deg on its own joint at the turntable"),
    ("Elbow", f"hinge on the top edge, 0 to {PITCH_MAX} deg; software limit shoulder + elbow &lt;= 180 deg"),
    ("Second half", f"telescopes {STAGE_L} to {STAGE_L + STROKE} mm in two coupled stages, plus a {STUB} mm stub"),
    ("Reach", f"head axis {L1 + STAGE_L + STROKE + STUB} from the yaw axis: 368 mm past the wheels sideways, 214 past the front edge"),
    ("Height", "probe tip up to 686 mm above the floor with both halves vertical and fully extended"),
    ("Head", f"{HEAD_W} x {HEAD_H} mm, tilts +-{TILT_LIMIT} deg ({2*TILT_LIMIT} total); probe clears the tube by {STUB - PROBE_TIP} mm even facing back"),
    ("Probe", f"on the head centre line, gimbal +-{GIMBAL_LIMIT} deg, stroke {PROBE_STROKE}; keep the boom near vertical when pressing"),
    ("Sensors", "head: RGB + LED ring, 8 x 8 multi-zone ToF, thickness probe; base: front cam, 2 upward cams (stereo), IMU, encoders; boom: 6 proximity ToF"),
    ("Deferred", "thermal camera and ultrasound mic removed: the engine is off during inspection (kept for a future warm / running-car mode)"),
    ("Pitch-joint load", "elbow, 10 N push: 0 N m vertical, 2.2 at 60 deg, 4.4 level. Shoulder holds about 7.1 N m level, 13 with the push"),
    ("Stability", "centre of mass stays about 150 mm inside the wheels with the boom fully out sideways"),
]
for i, (k, v) in enumerate(rows):
    y = ky + i * 26
    rect(kx - 6, y - 15, 820, 24, "#f4f6f8" if i % 2 == 0 else "#ffffff", "none", 0)
    text(kx, y + 2, k, 12, "#111", "start", True)
    text(kx + 130, y + 2, v, 11.5, "#333", "start")

a('</svg>')
open(os.path.join(ROOT, "outputs", "crawler_v5_drawing.svg"), "w").write("\n".join(o))
print("ok")
