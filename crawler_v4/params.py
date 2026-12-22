"""Single source of truth for the under-vehicle inspection crawler v3. Lengths in millimetres.
Frame: origin on the floor at chassis centre; +x forward, +y left, +z up.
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
    "rgb":     dict(y=-38, w=16, h=16, d=10),
    "thermal": dict(y=-20, w=16, h=16, d=12),
    "laser":   dict(y=20,  w=12, h=10, d=6),
    "mic":     dict(y=36,  w=10, h=10, d=8),
}
# ---- Probe on the head centre line, on a small self-aligning gimbal
PROBE_SLEEVE_D, PROBE_SLEEVE_L = 16, 20
PROBE_PLUNGER_D = 6
PROBE_TIP = 30                                # tip distance from the tilt axis, at rest
PROBE_STROKE = 6
GIMBAL_LIMIT = 10                             # degrees each way, passive

# ---- Base-mounted sensors
FRONT_CAM = dict(x=300, z=30, w=20, h=20, d=12)
UP_CAM = dict(x=250, y=75, z0=BASE_Z1, w=22, h=22, d=12)   # off the boom centre line

# ---- Mass budget (kg, approximate)
MASS = dict(base=8.5, wheels=1.6, turntable=0.8, boom_a=0.25, stage1=0.2, stage2=0.15, stage3=0.12,
            pitch_drive=0.3, telescope_drive=0.4, head=0.35, probe=0.3, cameras=0.2)

CLEARANCE_MARGIN = 20
