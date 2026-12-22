"""Build the fine-tuning dataset: image -> which of the 11 defect classes are visible (JSON), the same task the benchmark (local_models/bench.py) scores.

Sources (all under vlm/local_models/data/, not in git):
  data_input/<folder>/{context,texture}   your bucket photos (folder name = hint only, folders are noisy)
  filtered/<folder>                       scraped photos that passed filter_with_gemini.py
  filtered_kaggle/<class>                 Kaggle photos kept by filter_kaggle.py, ONLY those Gemini marked on a real vehicle part (+ healthy parts)
  kaggle/.../Normal                       healthy mechanical parts (negatives)
Labels: Gemini Pro looks at every photo (with the folder as a hint it may overrule) and lists the visible classes, plus whether the photo is usable.
Held out: the exact 120 benchmark photos (bench.testset) are never in train/val, so the benchmark stays a fair test.
Output: train_model/data/{train,val}.jsonl (+ labels.jsonl cache, report.txt). Run: python build_dataset.py [--model gemini-3.1-pro-preview] [--workers 8]"""
import argparse, csv, json, random, sys
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]; VLM = HERE.parent; LM = VLM / "local_models"
sys.path.insert(0, str(VLM)); sys.path.insert(0, str(LM))
from gemini_client import ask
from prompts import CLASSES
import bench

DATA = LM / "data"; OUT = HERE / "work" / "base"; IMG = {".jpg", ".jpeg", ".png"}
FOLDER_HINT = {"rust": ["rust"], "oil_leak": ["oil_leak"], "grease": ["grease"], "worn_tyre": ["tyre_worn"], "tyre_cut_crack": ["tyre_cut"], "tyre_bulge": ["tyre_bulge"],
               "strut_shock_leak": ["strut_leak"], "broken_spring": ["spring_broken"], "bent_strut_arm": ["arm_bent", "strut_bent"], "worn_rotor_brake": ["rotor_worn"]}

def collect():
    held = {str(it["path"].resolve()) for it in bench.testset(10, 20)}
    items = {}
    def add(p, src, hint):
        p = Path(p).resolve()
        if str(p) in held or p.suffix.lower() not in IMG: return
        items.setdefault(str(p), dict(path=str(p), source=src, hint=hint))
    for fol, hint in FOLDER_HINT.items():
        for sub in ("context", "texture"):
            for p in (DATA / "data_input" / fol / sub).glob("*"): add(p, "bucket", hint)
        for p in (DATA / "filtered" / fol).glob("*.jpg"): add(p, "scraped", hint)
    vf = DATA / "filtered_kaggle" / "verdicts.csv"
    if vf.exists():
        for r in csv.DictReader(open(vf)):
            if r["kept_as"] and r["on_vehicle"] == "True":
                p = DATA / "filtered_kaggle" / r["kept_as"] / (r["dataset"] + "__" + Path(r["file"]).name.replace(" ", "_"))
                if p.exists(): add(p, "kaggle", [] if r["kept_as"] == "healthy" else [r["kept_as"]])
    for p in (DATA / "kaggle" / "mechanic-component-images-normal-defected" / "Normal").glob("*"): add(p, "kaggle_normal", [])
    return list(items.values()), len(held)

def prompt(hint):
    lines = "\n".join(f'- "{k}": {v}' for k, v in CLASSES.items())
    h = ", ".join(hint) if hint else "none (probably a healthy part)"
    return ("You are labelling training photos for a car under-body defect detector. Be strict: only list a defect that is clearly visible.\n"
            "Defect types:\n" + lines + f"\n\nThe photo came from a folder suggesting: {h}. The folder is often wrong; trust only what you see.\n"
            'Return JSON only: {"defects": [type names clearly visible, [] if none], "usable": true if this is a sharp photo of a real vehicle part (tyre, brake, suspension, chassis, engine) '
            'and false for drawings, toys, whole cars seen from afar, generic metal / plants / floors or blurry images, "why": max 12 words}')

def label(job):
    it, model = job
    try: r = ask(model, prompt(it["hint"]), it["path"])
    except Exception as e: return it, None, type(e).__name__
    if "error" in r: return it, None, r["error"]
    try:
        v = json.loads(r["text"]); v = v[0] if isinstance(v, list) and v else v
        return it, (v if isinstance(v, dict) else None), "" if isinstance(v, dict) else "bad shape"
    except Exception: return it, None, "bad json"

def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--model", default="gemini-3.1-pro-preview"); ap.add_argument("--workers", type=int, default=8); ap.add_argument("--val", type=float, default=0.1); a = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True); lf = OUT / "labels.jsonl"
    done = {json.loads(l)["path"]: json.loads(l) for l in open(lf)} if lf.exists() else {}
    items, nheld = collect(); todo = [(it, a.model) for it in items if it["path"] not in done]
    print(f"{len(items)} candidate photos ({nheld} benchmark photos held out), {len(todo)} to label", flush=True)
    with open(lf, "a") as f, ThreadPoolExecutor(a.workers) as ex:
        for i, (it, v, err) in enumerate(ex.map(label, todo)):
            if v is None: continue                                   # failed call: retried on the next run
            defects = sorted({d for d in v.get("defects", []) if d in CLASSES})
            rec = dict(it, defects=defects, usable=bool(v.get("usable")), why=v.get("why", "")); done[it["path"]] = rec; f.write(json.dumps(rec) + "\n"); f.flush()
            if i % 50 == 49: print(i + 1, "labelled", flush=True)
    recs = [done[it["path"]] for it in items if it["path"] in done and done[it["path"]]["usable"]]
    random.seed(0); random.shuffle(recs); nv = max(1, int(len(recs) * a.val)); val, train = recs[:nv], recs[nv:]
    for name, rs in (("train", train), ("val", val)):
        with open(OUT / f"{name}.jsonl", "w") as f:
            for r in rs: f.write(json.dumps(dict(image=r["path"], defects=r["defects"], source=r["source"])) + "\n")
    rep = [f"labelled {len(done)} of {len(items)}; usable {len(recs)}; train {len(train)}, val {len(val)}"]
    c = Counter(d for r in train for d in r["defects"]); rep.append("train photos per class: " + ", ".join(f"{k}={c.get(k, 0)}" for k in CLASSES))
    rep.append(f"healthy (no defect) train photos: {sum(1 for r in train if not r['defects'])}")
    agree = [bool(set(r["hint"]) & set(r["defects"])) for r in recs if r["hint"]]
    rep.append(f"folder hint confirmed by Gemini: {sum(agree)} of {len(agree)}")
    rep.append("by source: " + str(dict(Counter(r["source"] for r in recs))))
    (OUT / "report.txt").write_text("\n".join(rep) + "\n"); print("\n".join(rep))

if __name__ == "__main__": main()
