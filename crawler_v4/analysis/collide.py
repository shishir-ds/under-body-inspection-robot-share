"""Self-collision, floor and joint-direction sweep for crawler_v4.urdf (no physics engine: box-vs-box SAT on the URDF visuals).
Each link's visual is treated as an oriented box (a cylinder as its bounding box, which is a little conservative)."""
import io, sys, math, itertools, contextlib, runpy
import numpy as np

here = __file__.rsplit("/", 1)[0]
with contextlib.redirect_stdout(io.StringIO()):
    g = runpy.run_path(here + "/check.py")
fk, links, joints, rpy_to_R = g["fk"], g["links"], g["joints"], g["rpy_to_R"]

# geometry per link: (local centre, local rotation, half extents)
geo = {}
for n, l in links.items():
    v = l.find("visual")
    if v is None: continue
    o = v.find("origin"); off = np.array([float(a) for a in o.get("xyz").split()])
    Rl = rpy_to_R(*[float(a) for a in o.get("rpy").split()]); gm = v.find("geometry")[0]
    if gm.tag == "box": half = np.array([float(a) for a in gm.get("size").split()]) / 2
    else:
        r, L = float(gm.get("radius")), float(gm.get("length")); half = np.array([r, r, L / 2])
    geo[n] = (off, Rl, half)

def obb(poses, n):
    R, p = poses[n]; off, Rl, half = geo[n]
    return p + R @ off, R @ Rl, half

def overlap(a, b, tol=0.0005):
    (ca, Ra, ha), (cb, Rb, hb) = a, b
    t = cb - ca
    axes = [Ra[:, i] for i in range(3)] + [Rb[:, i] for i in range(3)]
    axes += [np.cross(Ra[:, i], Rb[:, j]) for i in range(3) for j in range(3)]
    for ax in axes:
        nn = np.linalg.norm(ax)
        if nn < 1e-9: continue
        ax = ax / nn
        ra = sum(ha[i] * abs(Ra[:, i] @ ax) for i in range(3)); rb = sum(hb[i] * abs(Rb[:, i] @ ax) for i in range(3))
        if abs(t @ ax) > ra + rb - tol: return False
    return True

parent = {j.find("child").get("link"): j.find("parent").get("link") for j in joints.values()}
def group(n):
    if n.startswith("wheel_") or n in ("front_camera_link",) or n.startswith("up_camera"): return "base"
    if n in ("head_link", "rgb_link", "thermal_link", "laser_link", "mic_link") or n.startswith("probe_"): return "head"
    if n in ("stage2_link", "stage3_link", "stage1_link", "tilt_cross_link", "tilt_arm_link"): return "stages"
    return n
skip = set()
for c, p in parent.items():
    skip.add(frozenset((c, p)))
names = list(geo)
pairs = []
for a, b in itertools.combinations(names, 2):
    ga, gb = group(a), group(b)
    if ga == gb: continue                      # same rigid group (head parts, base parts, nested telescoping stages)
    if frozenset((a, b)) in skip: continue
    if {ga, gb} == {"base", "turntable_link"}: continue
    pairs.append((a, b))
# parent-child pairs between different groups are joined, but a bent elbow can still hit: check the elbow neighbours explicitly
extra = [("boom_a_link", "stage2_link"), ("boom_a_link", "stage3_link"), ("stage3_link", "head_link"), ("stage3_link", "probe_sleeve_link"), ("stage3_link", "probe_plunger_link"),
         ("stage2_link", "head_link"), ("tilt_cross_link", "head_link"), ("tilt_cross_link", "probe_sleeve_link"), ("tilt_cross_link", "probe_plunger_link"),
         ("tilt_arm_link", "head_link"), ("tilt_arm_link", "probe_sleeve_link"), ("tilt_arm_link", "probe_plunger_link"), ("tilt_arm_link", "rgb_link"), ("tilt_arm_link", "thermal_link"), ("tilt_arm_link", "laser_link"), ("tilt_arm_link", "mic_link")]
for e in extra:
    if e not in pairs and e[::-1] not in pairs and e[0] in geo and e[1] in geo: pairs.append(e)
# stage1 nests with boom_a at 0 deg by design: skip stage1 vs boom_a (it is the hinge pair)

D = math.radians
shoulders = [0, 30, 60, 90, 110]; elbows = [0, 25, 50, 75, 100]; tels = [0.0, 0.0625, 0.125]; tilts = list(range(-270, 271, 30))
hits, floor_hits, total = {}, [], 0
for sh in shoulders:
    for el in elbows:
        for te in tels:
            for ti in tilts:
                q = {"shoulder_joint": D(sh), "pitch_joint": D(el), "telescope_1_joint": te, "head_tilt_joint": D(ti)}
                P = fk(q); total += 1
                boxes = {n: obb(P, n) for n in geo}
                for a, b in pairs:
                    if overlap(boxes[a], boxes[b]): hits.setdefault((a, b), []).append((sh, el, te * 1000, ti))
                # floor: lowest point of any arm link
                lowest = min(float(np.min([boxes[n][0][2] - sum(boxes[n][2][i] * abs(boxes[n][1][2, i]) for i in range(3))])) for n in geo
                             if n not in ("base_link", "turntable_link") and not n.startswith("wheel") and not n.endswith("camera_front_link"))
                if lowest < -0.0005: floor_hits.append((sh, el, te * 1000, ti, round(lowest * 1000)))
print(f"poses swept: {total}; box pairs tested per pose: {len(pairs)}")
print("\nSelf-collisions (link pair: number of poses, first example shoulder/elbow/telescope mm/tilt):")
if not hits: print("  none")
for k, v in sorted(hits.items(), key=lambda kv: -len(kv[1])):
    print(f"  {k[0]} vs {k[1]}: {len(v)} poses, e.g. {v[0]}")
fl_rule = [h for h in floor_hits if h[0] + h[1] <= 180]
fl_nr = len(floor_hits)
print(f"\nFloor strikes (arm link below z=0): {fl_nr} poses without a coupling rule, {len(fl_rule)} with shoulder + elbow <= 180 deg")
for h in fl_rule[:5]: print("  e.g. shoulder/elbow/telescope mm/tilt/lowest mm", h)

# joint directions
P0 = fk({}); z0 = P0["head_link"][1][2] * 1000; x0 = P0["head_link"][1][0] * 1000
Ps = fk({"shoulder_joint": D(30)}); Pe = fk({"pitch_joint": D(30)}); Pt = fk({"telescope_1_joint": 0.05}); Py = fk({"yaw_joint": D(90)})
print("\nJoint direction checks (head axis, from folded):")
print(f"  shoulder +30 deg: z {Ps['head_link'][1][2]*1000 - z0:+.0f} mm (expect up)")
print(f"  elbow +30 deg:    z {Pe['head_link'][1][2]*1000 - z0:+.0f} mm (expect up)")
print(f"  telescope +50 mm: x {Pt['head_link'][1][0]*1000 - x0:+.0f} mm (expect +100 because two stages move together)")
print(f"  yaw +90 deg:      y {Py['head_link'][1][1]*1000:+.0f} mm (expect positive, counter-clockwise seen from above)")
Phd = fk({"head_tilt_joint": D(90)})
print(f"  tilt +90 deg:     probe tip z {Phd['probe_tcp'][1][2]*1000 - P0['probe_tcp'][1][2]*1000:+.0f} mm (expect up)")

# yaw sweep with the boom low: does it hit the upward cameras or the front camera?
print("\nYaw sweep (turning the whole arm), head tilt 0, checking arm links against the base cameras:")
cams = [n for n in geo if n.endswith("camera_link")]
armlinks = [n for n in geo if n in ("boom_a_link", "stage1_link", "stage2_link", "stage3_link", "tilt_cross_link", "tilt_arm_link", "head_link", "rgb_link", "thermal_link", "laser_link", "mic_link", "probe_sleeve_link", "probe_plunger_link")]
for sh in (0, 5, 10, 15, 20, 30):
    bad = set()
    for yaw in range(-270, 271, 10):
        for te in (0.0, 0.125):
            P = fk({"yaw_joint": D(yaw), "shoulder_joint": D(sh), "telescope_1_joint": te}); boxes = {n: obb(P, n) for n in geo}
            for c in cams:
                for a_ in armlinks:
                    if overlap(boxes[c], boxes[a_]): bad.add((c, a_))
    print(f"  shoulder {sh:>2} deg: {'clear of the cameras at every yaw' if not bad else 'hits ' + ', '.join(sorted({b[0] for b in bad}))}")
