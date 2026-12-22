"""Split the strict-check keepers into a new benchmark (data/bench2/<class>/) and extra training photos (data/train_extra/<class>/).
Classes use vlm/prompts.py names. Rule per class: benchmark = min(20, n // 2) photos, hand-downloaded photos first; the rest go to train_extra. Nothing is in both.
Output: data/bench2/manifest.json (class -> files). Run: python build_bench2.py"""
import json, random, shutil
from pathlib import Path
D = Path(__file__).parent / "data"
MAP = {"bent_strut_arm": "arm_bent", "strut_shock_leak": "strut_leak", "broken_spring": "spring_broken"}
by = {}
for l in open(D / "strict_check.jsonl"):
    r = json.loads(l)
    if r.get("keep") is True: by.setdefault(MAP.get(r["cls"], r["cls"]), []).append(r)
for d in ("bench2", "train_extra"): shutil.rmtree(D / d, ignore_errors=True)
man = {}
for cls, rs in sorted(by.items()):
    random.Random(0).shuffle(rs); rs.sort(key=lambda r: r["set"] != "manual")      # manual first
    nb = min(20, len(rs) // 2); man[cls] = dict(bench=[], train=[])
    for i, r in enumerate(rs):
        part = "bench2" if i < nb else "train_extra"; dst = D / part / cls; dst.mkdir(parents=True, exist_ok=True)
        name = f"{r['set']}_{Path(r['file']).parent.name}_{Path(r['file']).name}"; shutil.copy(r["file"], dst / name); man[cls]["bench" if i < nb else "train"].append(name)
    print(f"{cls:15} total {len(rs):3d}  bench2 {nb:2d} ({sum(r['set']=='manual' for r in rs[:nb])} hand-picked)  train_extra {len(rs) - nb}")
(D / "bench2").mkdir(exist_ok=True); (D / "bench2" / "manifest.json").write_text(json.dumps(man, indent=1))
