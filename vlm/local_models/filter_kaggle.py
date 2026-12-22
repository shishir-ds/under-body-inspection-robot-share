"""Filter the Kaggle photos with Gemini: keep a photo only if it clearly shows one of our defect classes (or is a clean healthy part).
Input: data/kaggle/<dataset>/... (images). Output: data/filtered_kaggle/<class>/<dataset>__<file>.jpg, data/filtered_kaggle/healthy/..., verdicts.csv.
Gemini picks the class itself (11 classes of vlm/prompts.py or "none"), and says if the photo shows a real vehicle part (on_vehicle) or only generic metal / rubber.
Cached by file, safe to re-run. Run: python filter_kaggle.py [--model gemini-3-flash-preview] [--workers 12] [--cap 400]"""
import argparse, csv, json, random, shutil, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gemini_client import ask
from prompts import CLASSES

D = Path(__file__).parent / "data"; K, DST = D / "kaggle", D / "filtered_kaggle"
IMG = {".jpg", ".jpeg", ".png"}

def candidates(cap):
    """(dataset, path) list. Only folders that can contain defects, capped per dataset so cost stays small."""
    rules = {   # dataset: (folder-name filter, takes whole dataset?)
        "rust-iron-dataset": lambda p: "CORROSION" in p.parts and "NOCORROSION" not in p.parts,
        "corrosion-metal-rustguard": lambda p: True,
        "image-dataset-for-surface-oil-and-water-leakage": lambda p: True,
        "mechanic-component-images-normal-defected": lambda p: True,      # incl. Normal: used for healthy negatives
        "tyre-quality-subset": lambda p: True,
    }
    out = []; random.seed(0)
    for ds, ok in rules.items():
        fs = sorted(p for p in (K / ds).rglob("*") if p.suffix.lower() in IMG and ok(p.relative_to(K / ds)))
        if len(fs) > cap: fs = random.sample(fs, cap)
        out += [(ds, p) for p in fs]
    return out

def prompt():
    lines = "\n".join(f'- "{k}": {v}' for k, v in CLASSES.items())
    return ("You are screening training photos for a car under-body defect detector.\n"
            "Classes:\n" + lines + "\n\nReturn JSON only: {\"label\": one class name above, or \"none\" if no listed defect is clearly visible, "
            "\"on_vehicle\": true if it is a real vehicle part (tyre, brake, suspension, chassis, engine) and false for generic metal / pipes / walls / floors / plants / drawings, "
            "\"sharp\": true if sharp enough to draw a box around the defect, "
            "\"healthy_part\": true if it is a clear photo of an intact, defect-free vehicle part, "
            "\"why\": max 12 words}")

def judge(item):
    ds, p, model = item
    try: r = ask(model, prompt(), str(p))
    except Exception as e: return ds, p, None, type(e).__name__
    if "error" in r: return ds, p, None, r["error"]
    try: v = json.loads(r["text"]); v = v[0] if isinstance(v, list) and v else v; return ds, p, (v if isinstance(v, dict) else None), "" if isinstance(v, dict) else "bad shape"
    except Exception: return ds, p, None, "bad json"

def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--model", default="gemini-3-flash-preview"); ap.add_argument("--workers", type=int, default=12); ap.add_argument("--cap", type=int, default=400); a = ap.parse_args()
    DST.mkdir(parents=True, exist_ok=True); vf = DST / "verdicts.csv"
    done = {r["file"] for r in csv.DictReader(open(vf))} if vf.exists() else set()
    todo = [(ds, p, a.model) for ds, p in candidates(a.cap) if f"{ds}/{p.relative_to(K / ds)}" not in done]
    print(len(todo), "photos to judge", flush=True)
    new = not vf.exists()
    with open(vf, "a", newline="") as f, ThreadPoolExecutor(a.workers) as ex:
        w = csv.writer(f)
        if new: w.writerow(["dataset", "file", "label", "on_vehicle", "sharp", "healthy_part", "kept_as", "why", "error"])
        for i, (ds, p, v, err) in enumerate(ex.map(judge, todo)):
            v = v or {}; lab = v.get("label", "none"); kept = ""
            if lab in CLASSES and v.get("sharp"): kept = lab
            elif lab == "none" and v.get("healthy_part") and v.get("on_vehicle") and v.get("sharp"): kept = "healthy"
            rel = p.relative_to(K / ds)
            w.writerow([ds, f"{ds}/{rel}", lab, v.get("on_vehicle"), v.get("sharp"), v.get("healthy_part"), kept, v.get("why", ""), err]); f.flush()
            if kept: (DST / kept).mkdir(exist_ok=True); shutil.copy(p, DST / kept / f"{ds}__{p.name.replace(' ', '_')}")
            if i % 100 == 99: print(i + 1, "done", flush=True)
    rows = list(csv.DictReader(open(vf))); cnt = {}
    for r in rows:
        if r["kept_as"]: c = cnt.setdefault(r["kept_as"], [0, 0]); c[0] += 1; c[1] += r["on_vehicle"] == "True"
    print("kept per class (total, of which real vehicle parts):")
    for k, (n, v) in sorted(cnt.items()): print(f"  {k}: {n} ({v} on vehicle)")
    print("errors:", sum(1 for r in rows if r["error"]), "of", len(rows))

if __name__ == "__main__": main()
