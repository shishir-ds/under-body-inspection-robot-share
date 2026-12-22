"""Export the MuJoCo underbody (crawler_v4/localsim/underbody.py) to JSON so Isaac Sim can rebuild it. Plain Python (no Isaac app).
Run:  sim/container/run_in_container.sh sim/scene/export_underbody.py     -> ~/autovolt_out/underbody_geoms.json (copy into sim/scene/)
Each geom keeps its MuJoCo name, which is the part label for segmentation (Phase B)."""
import json, sys
sys.path.insert(0, "/pylibs_lab_deps"); sys.path.insert(0, "/robot/crawler_v4/localsim")
import mujoco, underbody

TYPES = {mujoco.mjtGeom.mjGEOM_BOX: "box", mujoco.mjtGeom.mjGEOM_CYLINDER: "cylinder", mujoco.mjtGeom.mjGEOM_SPHERE: "sphere",
         mujoco.mjtGeom.mjGEOM_CAPSULE: "capsule", mujoco.mjtGeom.mjGEOM_ELLIPSOID: "ellipsoid"}
spec = mujoco.MjSpec()
spots = underbody.add_underbody(spec)
out, skipped = [], []
for g in spec.worldbody.geoms:
    if g.type not in TYPES: skipped.append((g.name, int(g.type))); continue
    out.append(dict(name=g.name, type=TYPES[g.type], size=[float(v) for v in g.size], pos=[float(v) for v in g.pos],
                    quat=[float(v) for v in g.quat], rgba=[float(v) for v in g.rgba]))
json.dump(dict(geoms=out, rust_spots={k: [float(x) for x in v] for k, v in spots.items()}), open("/output/underbody_geoms.json", "w"), indent=1)
print(f"exported {len(out)} geoms, {len(spots)} rust spots, skipped {skipped}")
print("types:", {t: sum(o['type'] == t for o in out) for t in TYPES.values()})
