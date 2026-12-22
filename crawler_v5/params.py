"""Single source of truth for the under-vehicle inspection crawler v5. Lengths in millimetres.
Frame: origin on the floor at chassis centre; +x forward, +y left, +z up.
v5 (2026-11-22): engine-off constraint, so thermal camera and ultrasound mic are removed (deferred); the single laser is replaced by an 8 x 8 multi-zone ToF; 6 proximity ToF sensors added on the boom.
v4 adds a shoulder joint so the first half also rotates up. v3 replaced the telescopic riser with a boom that has a pitch joint in the middle and a telescoping second half."""

# ---- Chassis and wheels (unchanged from v2)
BASE_L, BASE_W = 600, 380
BASE_Z0, BASE_Z1 = 12, 46
WHEEL_R, WHEEL_W = 32, 36
WHEEL_X = 210
WHEEL_Y = BASE_W // 2 + WHEEL_W // 2          # 208
OVERALL_W = 2 * (WHEEL_Y + WHEEL_W // 2)      # 452

# ---- Yaw turntable on the deck
YAW_X = -80                                   # yaw axis x
TURNTABLE_D = 70
TURNTABLE_TOP = 50
YAW_LIMIT = 270                               # degrees each way (540 total, no slip ring)

# ---- Boom: rigid first half, pitch joint at its end, telescoping second half
BOOM_Z = 62                                   # boom centre line height when folded
BOOM_SECT1 = 24                               # first half and stage 1 square section
BOOM_SECT2 = 20                               # stage 2
BOOM_SECT3 = 16                               # stage 3
BOOM_TOP = BOOM_Z + BOOM_SECT1 // 2           # 74: pitch axis sits on the top edge
L1 = 150                                      # rigid first half
STAGE_L = 150                                 # each telescoping stage when folded
STROKE_EACH = 125                             # two stages in series
STROKE = 2 * STROKE_EACH                      # 250 total
BRACKET_Y = 62                                # tilt bracket arm sits this far to the side of the head centre line (head plate is +-50)
STUB = 44                                     # thin arm from stage 3 to the head tilt axis
SHOULDER_MAX = 110                            # first half lifts 0..110 deg about the turntable
PITCH_MAX = 100                               # degrees up from horizontal

# ---- Head (tilts +-270 deg about an axis STUB ahead of the tube end)
TILT_LIMIT = 270
HEAD_W, HEAD_H, HEAD_T = 100, 26, 6
HEAD_SENSORS = {                              # y centre, width, height, depth (mm)
    "rgb": dict(y=-30, w=16, h=16, d=10),     # camera module; LED ring light around it (not modelled)
    "tof": dict(y=30,  w=12, h=12, d=6),      # multi-zone ToF 8 x 8 (VL53L5CX class); centre zone = stand-off distance
}
RING_LED_D = 26                               # LED ring light outer diameter around the RGB lens (drawing only)
# ---- Probe on the head centre line, on a small self-aligning gimbal
PROBE_SLEEVE_D, PROBE_SLEEVE_L = 16, 20
PROBE_PLUNGER_D = 6
PROBE_TIP = 30                                # tip distance from the tilt axis, at rest
PROBE_STROKE = 6
GIMBAL_LIMIT = 10                             # degrees each way, passive

# ---- Proximity ToF sensors on the boom (live backstop for unmapped objects near the arm).
# Mounted flush: centre on the tube face, 2 mm thick, so they protrude 1 mm (folded height stays 75 mm).
# parent link frames: boom_a_link = first-half centre line, x 0..L1; stage1_link = origin at the pitch hinge (top edge), tube z -SECT1..0.
PROX_SIZE = dict(w=8, h=8, t=2)
PROX = {                                      # name: (parent link, x, y, z, face normal)
    "boom_a_top":    ("boom_a_link", L1 / 2, 0, BOOM_SECT1 / 2, "+z"),
    "boom_a_left":   ("boom_a_link", L1 / 2, BOOM_SECT1 / 2, 0, "+y"),
    "boom_a_right":  ("boom_a_link", L1 / 2, -BOOM_SECT1 / 2, 0, "-y"),
    "elbow_top":     ("stage1_link", STAGE_L / 2, 0, 0, "+z"),
    "elbow_left":    ("stage1_link", STAGE_L / 2, BOOM_SECT1 / 2, -BOOM_SECT1 / 2, "+y"),
    "elbow_right":   ("stage1_link", STAGE_L / 2, -BOOM_SECT1 / 2, -BOOM_SECT1 / 2, "-y"),
}

# ---- Base-mounted sensors
FRONT_CAM = dict(x=300, z=30, w=20, h=20, d=12)
UP_CAM = dict(x=250, y=130, z0=BASE_Z1, w=22, h=22, d=12)   # y 75 -> 130 (2026-11-26): at 75 mm the folded boom / head bracket (to y +-70, up to z 74) fills the view of a camera 52 mm high; at 130 mm the view up is clear

# ---- Mass budget (kg, approximate)
MASS = dict(base=8.5, wheels=1.6, turntable=0.8, boom_a=0.25, stage1=0.2, stage2=0.15, stage3=0.12,
            pitch_drive=0.3, telescope_drive=0.4, head=0.35, probe=0.3, cameras=0.2, prox=0.06)

CLEARANCE_MARGIN = 20
