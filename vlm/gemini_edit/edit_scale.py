"""Scale reference-based Gemini editing: only scenes that contain the target part, varied reference photos, judged + filtered.
Output: out/scale/<cls>__<k>.jpg, out/scale/verdicts.jsonl (resumable), out/scale/accepted.jsonl (visible & realistic>=4 & box). Run: python edit_scale.py [--target 30]"""
import argparse, json, random, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
HERE = Path(__file__).parent; sys.path.insert(0, str(HERE))
import edit as E
PART = {"strut_leak": "shock_absorber", "arm_bent": "control_arm", "grease": "cv_joint_or_arm_joint"}
OUT = HERE / "out" / "scale"

def pool(cls):
    rs = [json.loads(l) for l in open(E.LABELS)]
    return sorted({r["path"] for r in rs if r["source"] == "bucket" and r["usable"] and cls in r["defects"] and "context" in r["path"]})

def job(a):
    cls, k, base, refs = a; out = OUT / f"{cls}__{k}.jpg"
    if out.exists(): return None
    try:
        im, err = E.edit(base, refs, cls)
        if im is None: return dict(cls=cls, k=k, error=err)
        im.save(out, quality=92); v = E.judge(out, cls)
        return dict(cls=cls, k=k, base=str(base), refs=refs, result=str(out), verdict=v)
    except Exception as e: return dict(cls=cls, k=k, error=str(e)[:100])

def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--target", type=int, default=30); a = ap.parse_args(); OUT.mkdir(parents=True, exist_ok=True)
    tags = json.load(open(HERE / "out" / "base_parts.json")); rng = random.Random(7); jobs = []
    for cls, part in PART.items():
        bs = [E.VLM / "cosmos_data" / "existing" / n for n, v in tags.items() if v and v.get(part) and v.get("real_car_scene")]
        pl = pool(cls); print(cls, len(bs), "scenes,", len(pl), "reference photos")
        for k in range(a.target): jobs.append((cls, k, bs[k % len(bs)], rng.sample(pl, min(2, len(pl)))))
    with open(OUT / "verdicts.jsonl", "a") as f, ThreadPoolExecutor(4) as ex:
        for r in ex.map(job, jobs):
            if r: f.write(json.dumps(r) + "\n"); f.flush(); print(r["cls"], r["k"], r.get("error") or (r["verdict"].get("defect_visible"), r["verdict"].get("realistic")), flush=True)
    rows = [json.loads(l) for l in open(OUT / "verdicts.jsonl")]; acc = [r for r in rows if "verdict" in r and r["verdict"].get("defect_visible") and (r["verdict"].get("realistic") or 0) >= 4 and r["verdict"].get("box_2d")]
    (OUT / "accepted.jsonl").write_text("".join(json.dumps(r) + "\n" for r in acc))
    for c in PART: print(c, "accepted", sum(r["cls"] == c for r in acc), "of", sum(r["cls"] == c for r in rows))
    print("SCALE_DONE")
if __name__ == "__main__": main()
