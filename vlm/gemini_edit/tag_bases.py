"""Tag each healthy Cosmos base scene with the car parts visible, so edits only target scenes that contain the part. Output: out/base_parts.json"""
import json, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
HERE = Path(__file__).parent; sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, str(HERE))
import gemini_client as g
from edit import healthy_bases
Q = ('Car underbody photo. Which parts are clearly visible AND large enough to show a defect? Return JSON only: {"coil_spring": bool, "shock_absorber": bool, "control_arm": bool, '
     '"cv_joint_or_arm_joint": bool, "real_car_scene": bool (false if it looks like a boat/odd object/unreadable)}')
def tag(p):
    r = g.ask("gemini-3-flash-preview", Q, str(p))
    try: v = json.loads(r["text"]); return p.name, (v[0] if isinstance(v, list) else v)
    except Exception: return p.name, None
bases = healthy_bases()
with ThreadPoolExecutor(6) as ex: res = dict(ex.map(tag, bases))
(HERE / "out" / "base_parts.json").write_text(json.dumps(res, indent=1))
ok = {k: v for k, v in res.items() if v}
for part in ["coil_spring", "shock_absorber", "control_arm", "cv_joint_or_arm_joint", "real_car_scene"]: print(part, sum(bool(v.get(part)) for v in ok.values()), "/", len(res))
