import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

LIGHT = np.array([0.4, -0.5, 0.75]); LIGHT = LIGHT / np.linalg.norm(LIGHT)

def shade(rgb, n, alpha):
    k = 0.55 + 0.45 * max(0.0, float(np.dot(n, LIGHT)))
    c = np.clip(np.array(matplotlib.colors.to_rgb(rgb)) * k, 0, 1)
    return (*c, alpha)

FACES, FC, EC = [], [], []
def add_faces(ax, faces, color, alpha=1.0, edge="#222"):
    for f in faces:
        f = np.array(f)
        n = np.cross(f[1] - f[0], f[2] - f[0]); n = n / (np.linalg.norm(n) + 1e-9)
        FACES.append(f); FC.append(shade(color, n, alpha)); EC.append(matplotlib.colors.to_rgba(edge, 0.5))

def box(ax, cx, cy, z0, w, l, h, color, alpha=1.0, edge="#222"):
    x0, x1, y0, y1, z1 = cx - w / 2, cx + w / 2, cy - l / 2, cy + l / 2, z0 + h
    v = np.array([[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0], [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]])
    faces = [[v[0], v[1], v[2], v[3]], [v[4], v[5], v[6], v[7]], [v[0], v[1], v[5], v[4]], [v[2], v[3], v[7], v[6]], [v[1], v[2], v[6], v[5]], [v[3], v[0], v[4], v[7]]]
    add_faces(ax, faces, color, alpha, edge)

def cyl_x(ax, xc0, xc1, yc, zc, r, color, n=28, alpha=1.0):
    """cylinder with axis along X from xc0 to xc1"""
    th = np.linspace(0, 2 * np.pi, n + 1)
    for i in range(n):
        a, b = th[i], th[i + 1]
        f = [[xc0, yc + r * np.cos(a), zc + r * np.sin(a)], [xc1, yc + r * np.cos(a), zc + r * np.sin(a)],
             [xc1, yc + r * np.cos(b), zc + r * np.sin(b)], [xc0, yc + r * np.cos(b), zc + r * np.sin(b)]]
        add_faces(ax, [f], color, alpha, edge=color)
    for xc in (xc0, xc1):
        add_faces(ax, [[[xc, yc + r * np.cos(t), zc + r * np.sin(t)] for t in th]], color, alpha, edge=color)

def cyl_z(ax, xc, yc, z0, z1, r, color, n=28, alpha=1.0):
    th = np.linspace(0, 2 * np.pi, n + 1)
    for i in range(n):
        a, b = th[i], th[i + 1]
        f = [[xc + r * np.cos(a), yc + r * np.sin(a), z0], [xc + r * np.cos(a), yc + r * np.sin(a), z1],
             [xc + r * np.cos(b), yc + r * np.sin(b), z1], [xc + r * np.cos(b), yc + r * np.sin(b), z0]]
        add_faces(ax, [f], color, alpha, edge=color)
    for z in (z0, z1):
        add_faces(ax, [[[xc + r * np.cos(t), yc + r * np.sin(t), z] for t in th]], color, alpha, edge=color)

def scene(ax):
    # chassis plate (bottom, z 12-16); lid and walls drawn only as an outline
    for ix in range(19):
        for iy in range(30):
            box(ax, -180 + ix * 20, -290 + iy * 20, 12, 20, 20, 3.4, "#c9d3de", edge="#c9d3de")
    for z in (16, 46):
        xs = [-190, 190, 190, -190, -190]; ys = [-300, -300, 300, 300, -300]
        ax.plot(xs, ys, [z] * 5, color="#6c86a3", lw=1.2)
    for x, y in ((-190, -300), (190, -300), (190, 300), (-190, 300)):
        ax.plot([x, x], [y, y], [16, 46], color="#6c86a3", lw=1.2)
    for sx in (-1, 1):
        for sy in (-1, 1):
            xo = sx * 208
            cyl_x(ax, xo - 18, xo + 18, sy * 210, 32, 32, "#262626")          # wheel
            cyl_x(ax, xo - 8, xo + 8, sy * 210, 32, 12, "#b0b0b0")            # hub
            cyl_x(ax, sx * 190, sx * 75, sy * 210, 32, 18, "#9aa5b1")          # motor + gearbox
            cyl_x(ax, sx * 75, sx * 55, sy * 210, 32, 14, "#f2c14e")           # encoder
            box(ax, sx * 150, sy * 210, 14, 12, 40, 36, "#c0392b")             # clamps
            box(ax, sx * 110, sy * 210, 14, 12, 40, 36, "#c0392b")
    for sx, nm in ((-1, "L"), (1, "R")):
        box(ax, sx * 132, 70, 16, 62, 56, 28, "#2e5aa8")                      # IBT-2
    box(ax, 0, 105, 16, 110, 135, 20, "#6fbf6f")                             # battery
    box(ax, -132, 158, 20, 101, 44, 10, "#1a8a8a")                           # GIGA
    box(ax, 132, 158, 20, 56, 30, 8, "#8e5bb5")                              # mux
    box(ax, 0, -10, 16, 30, 26, 6, "#d98c2b")                                # IMU
    box(ax, -50, -275, 16, 45, 30, 18, "#888")                               # buck
    box(ax, 0, -275, 16, 45, 30, 18, "#888")
    box(ax, 52, -275, 16, 40, 30, 16, "#e0a800")                             # fuse
    box(ax, -100, -272, 16, 40, 30, 28, "#444")                              # switch
    cyl_z(ax, 100, -272, 16, 50, 11, "#d62d20")                              # e-stop
    # arm base + folded arm (on top of deck)
    cyl_z(ax, 0, -80, 46, 50, 35, "#d9a05b")                                 # turntable
    box(ax, 0, 35, 50, 24, 230, 24, "#f0a030")                               # boom (first half + stages)
    box(ax, 0, 232, 50, 100, 36, 26, "#e07b10")                              # head
    # base cameras and sensors
    for sx in (-1, 1):
        box(ax, sx * 130, 262, 46, 22, 12, 22, "#222")                       # up cameras
        box(ax, sx * 130, 240, 46, 12, 10, 4, "#c0392b")                     # up ToF
    box(ax, 0, 296, 22, 20, 12, 20, "#222")                                  # front camera
    for x in (-90, 0, 90):
        box(ax, x, 298, 24, 18, 6, 14, "#c0392b")                            # forward ToF

def make(ax, elev, azim, title):
    FACES.clear(); FC.clear(); EC.clear()
    scene(ax)
    ax.add_collection3d(Poly3DCollection(FACES, facecolors=FC, edgecolors=EC, linewidths=0.3))
    ax.set_xlim(-260, 260); ax.set_ylim(-330, 330); ax.set_zlim(0, 160)
    ax.set_box_aspect((520, 660, 160), zoom=0.95)
    ax.view_init(elev=elev, azim=azim)
    ax.set_axis_off()
    ax.set_title(title, fontsize=14)

fig = plt.figure(figsize=(18, 7.6), dpi=110)
ax1 = fig.add_subplot(121, projection="3d"); make(ax1, 24, -58, "Front-left view (lid and walls shown as outline)")
ax2 = fig.add_subplot(122, projection="3d"); make(ax2, 52, 130, "Rear-right view from above")
fig.suptitle("Final robot base in 3D: 600 x 380 mm plate, 2 drivers, folded arm on top (orange)", fontsize=17)
fig.text(0.5, 0.025, "Orange = folded arm lying on the deck (z 50-74 mm). Blue = IBT-2 drivers (one per side). Green = battery. Red = ToF sensors, e-stop, clamps. Grey = motors and wheels.", ha="center", fontsize=11)
plt.tight_layout(rect=(0, 0.04, 1, 0.95))
plt.savefig("<local-path>", bbox_inches="tight", pad_inches=0.3)
print("saved")
