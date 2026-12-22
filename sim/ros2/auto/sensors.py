"""Shared sensor + robot definitions for the autonomous mapping / exploration stack (used by the Isaac scene, the local stand-in world and the mapper).
All sensors are VL53L5CX-class 8x8 ToF (45 deg field of view, 1 m range in the dark, ~3 % noise), the part that is being bought. Output: sensor_msgs/Image 32FC1 8x8 = depth along the sensor axis per zone (0 = no return)."""
import math, numpy as np
BASE_Z = 0.06                      # base_link origin above the floor (m)
ROBOT_TOP = 0.075                  # highest point of the folded robot above base_link (URDF collision shapes)
ROBOT_HALF = (0.30, 0.19)          # base footprint half length / half width (m)
Z_FLOOR = -BASE_Z                  # floor height in base_link
LAYER_H, N_LAYERS = 0.02, 8        # vertical layers of the clearance map: floor .. floor + 0.16 m (the robot is 0.135 m tall; the last layers cover the margin)
CLEAR_MARGIN = 0.02                # ceiling must be this much above the robot top
TOF_N, TOF_PX, TOF_F = 8, 128, 128 * 29.0 / 24.0       # 8x8 zones of 16 px in a 128 px image, f = 154.7 px  -> 45 deg field of view
TOF_RANGE, TOF_NOISE = 1.0, 0.03
# name: (position in base_link, forward axis, down axis)   (same conventions as CAMS in scene_ros2.py: right = down x forward)
TOF = {"up_tof_front": ((0.25, 0.13, 0.052), (0, 0, 1), (-1, 0, 0)), "up_tof_rear": ((-0.25, -0.13, 0.052), (0, 0, 1), (1, 0, 0)), "front_tof": ((0.30, 0.0, 0.07), (1, 0, 0), (0, 0, -1)),
       "front_left_tof": ((0.30, 0.15, 0.07), (math.cos(math.radians(40)), math.sin(math.radians(40)), 0), (0, 0, -1)), "front_right_tof": ((0.30, -0.15, 0.07), (math.cos(math.radians(40)), -math.sin(math.radians(40)), 0), (0, 0, -1))}   # three forward ToF on the top edge of the front plate: centre, and +-40 degrees      # on the top edge of the front plate, level with the robot top (0.075)
def zone_dirs(name):
    """(64, 3) vectors in base_link such that hit point = origin + depth * vec (depth = distance along the sensor axis, as distance_to_image_plane)"""
    _, f, d = TOF[name]; f = np.array(f, float); d = np.array(d, float); r = np.cross(d, f); out = []
    for i in range(TOF_N):
        for j in range(TOF_N):
            u = TOF_PX / TOF_N * (j + 0.5); v = TOF_PX / TOF_N * (i + 0.5); out.append(f + r * (u - TOF_PX / 2) / TOF_F + d * (v - TOF_PX / 2) / TOF_F)
    return np.array(out)
def postprocess(depth64, rng):
    """what the sensor reports: no return beyond TOF_RANGE, multiplicative noise"""
    d = np.asarray(depth64, np.float32).copy(); ok = (d > 0.02) & (d <= TOF_RANGE); d[~ok] = 0.0; d[ok] *= (1 + rng.normal(0, TOF_NOISE, ok.sum())).astype(np.float32); return d

def cast(o, D, shapes):
    """first hit distance along unit rays D (N,3) from point o against (kind, centre, R, half): vectorised over rays"""
    best = np.full(len(D), np.inf)
    for kind, c, R, h, *_ in shapes:
        ol = R.T @ (o - c); dl = D @ R                                   # rays in the shape frame (R.T @ d for each row)
        if kind == "box":
            with np.errstate(divide="ignore", invalid="ignore"): t1 = (-h - ol) / dl; t2 = (h - ol) / dl
            par = np.abs(dl) < 1e-12; tn = np.where(par, -np.inf, np.minimum(t1, t2)).max(1); tf = np.where(par, np.inf, np.maximum(t1, t2)).min(1)
            miss = (par & (np.abs(ol) > h)).any(1); hit = (~miss) & (tn <= tf) & (tf >= 0); t = np.where(hit, np.maximum(tn, 0), np.inf)
        else:
            r, hz = h; a = dl[:, 0] ** 2 + dl[:, 1] ** 2; b = 2 * (ol[0] * dl[:, 0] + ol[1] * dl[:, 1]); cc = ol[0] ** 2 + ol[1] ** 2 - r * r; t = np.full(len(D), np.inf)
            with np.errstate(divide="ignore", invalid="ignore"):
                disc = b * b - 4 * a * cc; sq = np.sqrt(np.where(disc >= 0, disc, np.nan))
                for tt in ((-b - sq) / (2 * a), (-b + sq) / (2 * a)):
                    z = ol[2] + tt * dl[:, 2]; ok = (a > 1e-12) & np.isfinite(tt) & (tt >= 0) & (np.abs(z) <= hz); t = np.where(ok & (tt < t), tt, t)
                for zc in (-hz, hz):
                    tt = (zc - ol[2]) / dl[:, 2]; x = ol[0] + tt * dl[:, 0]; y = ol[1] + tt * dl[:, 1]; ok = (np.abs(dl[:, 2]) > 1e-12) & (tt >= 0) & (x * x + y * y <= r * r); t = np.where(ok & (tt < t), tt, t)
        best = np.minimum(best, t)
    return best
