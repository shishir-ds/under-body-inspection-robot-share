from PIL import Image, ImageDraw, ImageFont
S = 1.7                       # px per mm
W, H = 1500, 1330
im = Image.new("RGB", (W, H), "white")
d = ImageDraw.Draw(im)
F = lambda n: ImageFont.truetype("/System/Library/Fonts/Helvetica.ttc", n)
f14, f16, f20, f28 = F(14), F(16), F(20), F(28)
OX, OY = 600, 720             # pixel of plate centre

def P(x, y): return (OX + x * S, OY - y * S)
def box(cx, cy, w, h, fill, outline="#333", label=None, tc="black", font=f14, width=2):
    x0, y0 = P(cx - w / 2, cy + h / 2); x1, y1 = P(cx + w / 2, cy - h / 2)
    d.rectangle([x0, y0, x1, y1], fill=fill, outline=outline, width=width)
    if label:
        lines = label.split("\n")
        th = len(lines) * (font.size + 2)
        for i, ln in enumerate(lines):
            tw = d.textlength(ln, font=font)
            d.text(((x0 + x1) / 2 - tw / 2, (y0 + y1) / 2 - th / 2 + i * (font.size + 2)), ln, fill=tc, font=font)

d.text((40, 24), "Final robot base: top view (front is up)", fill="black", font=f28)
d.text((40, 62), "Plate 600 x 380 mm, wheels 64 x 36 mm, wheelbase 420 mm, track 416 mm. Interior height only 34 mm.", fill="#444", font=f16)

# plate
box(0, 0, 380, 600, "#eef3f8", "#1f3b5c", width=4)
# centre line
x0, y0 = P(0, 300); x1, y1 = P(0, -300)
d.line([x0, y0, x1, y1], fill="#c8d3df", width=1)

# wheels and motors (skid steer: motors lie across the width)
for sx in (-1, 1):
    for sy in (-1, 1):
        box(sx * 208, sy * 210, 36, 64, "#2b2b2b", "black")                       # wheel
        box(sx * 132, sy * 210, 115, 36, "#9aa5b1", "#333", "motor\n36 mm" if sy > 0 else "motor", font=f14)
        box(sx * 62, sy * 210, 22, 30, "#f2c14e", "#333", "enc", font=f14)       # encoder
        # clamp
        box(sx * 150, sy * 210, 14, 50, "#c0392b", "#7b241c")
        box(sx * 110, sy * 210, 14, 50, "#c0392b", "#7b241c")

# motor drivers (IBT-2): ONE PER SIDE, each runs the front+rear motor of its side in parallel
for sx, name in ((-1, "left"), (1, "right")):
    d.line([P(sx * 132, 70)[0], P(sx * 132, 70)[1], P(sx * 132, 192)[0], P(sx * 132, 192)[1]], fill="#2e5aa8", width=2)
    d.line([P(sx * 132, 70)[0], P(sx * 132, 70)[1], P(sx * 132, -192)[0], P(sx * 132, -192)[1]], fill="#2e5aa8", width=2)
    box(sx * 132, 70, 62, 56, "#2e5aa8", "#122a52", "IBT-2\n" + name + "\npair", "white", f14)

# arm base zone (reserved) and folded arm outline
box(0, -80, 112, 112, "#fde8c8", "#d98c2b", None, width=3)
d.ellipse([P(-35, -45)[0], P(-35, -45)[1], P(35, -115)[0], P(35, -115)[1]], outline="#d98c2b", width=3)
t = "ARM BASE\nturntable + yaw +\nshoulder servos\n(reserved zone)"
for i, ln in enumerate(t.split("\n")):
    tw = d.textlength(ln, font=f14); d.text((P(0, -80)[0] - tw / 2, P(0, -80)[1] - 28 + i * 16), ln, fill="#7a4a0a", font=f14)
# battery, GIGA, mux, IMU
box(0, 105, 110, 135, "#7fbf7f", "#2d6a2d", "Battery\n3S Li-ion\n110 x 135 x 20", "black", f14)
box(-132, 158, 101, 44, "#1a8a8a", "#0b4a4a", "Arduino GIGA R1", "white", f14)
box(132, 158, 56, 30, "#8e5bb5", "#4a2a6a", "I2C mux", "white", f14)
box(0, -10, 30, 26, "#d98c2b", "#7a4a0a", "IMU", "black", f14)
# power parts at the rear
box(-50, -275, 45, 30, "#888", "#444", "buck 5 V", "white", f14)
box(0, -275, 45, 30, "#888", "#444", "buck 3.3", "white", f14)
box(52, -275, 40, 30, "#e0a800", "#7a5c00", "30 A fuse", "black", f14)
box(100, -272, 40, 36, "#d62d20", "#7a1710", "E-stop", "white", f14)
box(-100, -272, 40, 30, "#444", "#111", "switch", "white", f14)

# front sensors
for x, lbl in ((-90, "ToF L"), (0, "ToF C"), (90, "ToF R")):
    box(x, 292, 30, 18, "#c0392b", "#7b241c", lbl, "white", f14)
    x0, y0 = P(x, 300)
    d.polygon([P(x, 300), P(x - 30 + (-30 if x < 0 else 30 if x > 0 else 0), 335), P(x + 30 + (-30 if x < 0 else 30 if x > 0 else 0), 335)], outline="#e69f9f")
box(0, 262, 40, 18, "#222", "#000", "cam", "white", f14)
for sx in (-1, 1):
    box(sx * 130, 262, 40, 20, "#222", "#000", "cam up", "white", f14)
    box(sx * 130, 240, 46, 18, "#c0392b", "#7b241c", "ToF up", "white", f14)
    box(sx * 163, 262, 12, 12, "#ffe066", "#7a6500")

# dimensions
x0, y0 = P(-190, -300)
d.line([x0, y0 + 40, P(190, -300)[0], y0 + 40], fill="black", width=2)
d.text((P(-40, -300)[0], y0 + 46), "380 mm", fill="black", font=f16)
xx = P(190, 300)[0] + 85
d.line([xx, P(0, 300)[1], xx, P(0, -300)[1]], fill="black", width=2)
d.text((xx + 8, P(0, 0)[1] - 10), "600 mm", fill="black", font=f16)
# wheelbase
xw = P(-262, 0)[0]
d.line([xw, P(0, 210)[1], xw, P(0, -210)[1]], fill="#777", width=2)
d.text((xw - 10, P(0, 0)[1] + 8), "wheelbase\n420 mm", fill="#555", font=f16)

# legend
lx, ly = 1080, 150
d.text((lx, ly), "Parts and how they are fixed", fill="black", font=f20)
rows = [
    ("#9aa5b1", "OG555 motors x4", "36 mm clamps (red), M3/M4 bolts"),
    ("#f2c14e", "OE-37 encoders x4", "on the rear shaft, 3.3 V"),
    ("#2b2b2b", "Wheels 64 x 36 mm", "hex coupler + M5 screw"),
    ("#2e5aa8", "IBT-2 drivers x2", "one per side (2 motors each); check height"),
    ("#7fbf7f", "Battery 3S Li-ion", "tray + velcro strap, under the folded arm"),
    ("#f3c58a", "Folded arm (orange band)", "lies along the centre line, ON TOP of the deck"),
    ("#fde8c8", "Arm base zone (later)", "yaw bearing + yaw/shoulder servos, through deck"),
    ("#1a8a8a", "GIGA R1", "4 x M3 standoffs"),
    ("#8e5bb5", "Mux + IMU", "standoffs / tape; IMU level"),
    ("#c0392b", "ToF x5", "3 forward (0, +-40 deg), 2 up"),
    ("#222222", "Cameras x3", "printed brackets, M2 screws"),
    ("#888888", "Bucks, fuse, switch", "screws or foam tape, near battery"),
    ("#d62d20", "E-stop", "on rear edge, cuts motor power"),
]
for i, (c, a, b) in enumerate(rows):
    y = ly + 44 + i * 52
    d.rectangle([lx, y, lx + 26, y + 26], fill=c, outline="#333")
    d.text((lx + 40, y - 2), a, fill="black", font=f16)
    d.text((lx + 40, y + 17), b, fill="#555", font=f14)
y = ly + 44 + len(rows) * 52 + 10
d.text((lx, y), "12 V: battery > 30 A fuse > switch/e-stop > 2 drivers", fill="black", font=f14)
d.text((lx, y + 22), "Blue lines: each driver feeds its front+rear motor.", fill="black", font=f14)
d.text((lx, y + 44), "Signal wires (GIGA) kept away from the 12 V wires.", fill="black", font=f14)

d.rectangle([1080, 1040, 1480, 1275], outline="#c0392b", width=2)
d.text((1092, 1050), "Check before cutting the plate:", fill="#c0392b", font=f16)
for i, t in enumerate(["IBT-2 with heat sink may be taller", "than the 34 mm interior (measure it).",
                       "Motor tops reach 50 mm; allow slots.", "Everything else must stay under 46 mm.",
                       "Motor/12 V wires away from I2C wires.", "Arm reach 594 mm, yaw +-270 deg: keep antennas", "and tall parts off the swept area."]):
    d.text((1092, 1076 + i * 22), t, fill="#333", font=f14)
ov = Image.new("RGBA", im.size, (0, 0, 0, 0))
od = ImageDraw.Draw(ov)
def rect(x0m, y0m, x1m, y1m):
    xa, ya = P(x0m, y1m); xb, yb = P(x1m, y0m)
    od.rectangle([xa, ya, xb, yb], fill=(217, 140, 43, 70), outline=(217, 110, 20, 220), width=3)
rect(-30, -80, 30, 215)      # folded boom
rect(-70, 215, 70, 250)      # head and bracket
od.ellipse([P(-35, -45)[0], P(-35, -45)[1], P(35, -115)[0], P(35, -115)[1]], fill=(217, 140, 43, 90), outline=(217, 110, 20, 230), width=3)
im = Image.alpha_composite(im.convert("RGBA"), ov).convert("RGB")
d = ImageDraw.Draw(im)
lx2, ly2 = 1080, 150
d.rectangle([lx2 + 400, ly2 - 4, lx2 + 400, ly2 - 4])
im.save("<local-path>")
print(im.size)
