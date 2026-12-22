"""Keep only scraped photos that really show the defect on a vehicle part.
Reads data/scraped/<class>/*.jpg, asks Gemini (flash) one yes/no question per photo, copies the keepers to data/filtered/<class>/
and writes data/filtered/verdicts.csv (every photo, kept or not, with the reason). Cached: re-running skips photos already judged.
Run: python filter_with_gemini.py [--model gemini-3-flash-preview] [--workers 8]"""
import argparse, csv, json, shutil, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gemini_client import ask
from prompts import CLASSES

import os
D = Path(__file__).parent / "data"; _SET = os.environ.get("FILTER_SET", "scraped"); SRC, DST = D / _SET, D / ("filtered" if _SET == "scraped" else "filtered_" + _SET)   # FILTER_SET=bing -> data/bing -> data/filtered_bing

FOLDER_TO_DESC = {"tyre_cut_crack": "tyre_cut", "worn_tyre": "tyre_worn", "strut_shock_leak": "strut_leak", "broken_spring": "spring_broken",
                  "worn_rotor_brake": "rotor_worn", "bent_strut_arm": ("arm_bent", "strut_bent")}

def prompt(cls):
    k = FOLDER_TO_DESC.get(cls, cls); ks = k if isinstance(k, tuple) else (k,)
    desc = " OR ".join(f"{x}: {CLASSES[x]}" for x in ks)
    return (f"Photo from the internet. Target defect: {desc}.\n"
            "Answer strictly about what is visible. Return JSON only: "
            "{\"shows_defect\": true/false (is this defect clearly visible, on a real car / truck / van part such as chassis, suspension, tyre, brake, engine underside), "
            "\"vehicle_part_closeup\": true/false (a close or medium view of the part, not a whole car seen from afar, not a plane / toy / drawing / building), "
            "\"keep\": true only if both are true and the image is sharp enough to label a box, \"why\": max 12 words}")

def judge(item):
    cls, p, model = item
    try: r = ask(model, prompt(cls), str(p))
    except Exception as e: return cls, p, None, type(e).__name__
    if "error" in r: return cls, p, None, r["error"]
    try: v = json.loads(r["text"]); v = v[0] if isinstance(v, list) and v else v; return cls, p, (v if isinstance(v, dict) else None), "" if isinstance(v, dict) else "bad shape"
    except Exception: return cls, p, None, "bad json"

def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--model", default="gemini-3-flash-preview"); ap.add_argument("--workers", type=int, default=8); a = ap.parse_args()
    DST.mkdir(parents=True, exist_ok=True); vf = DST / "verdicts.csv"
    done = {r["file"]: r for r in csv.DictReader(open(vf))} if vf.exists() else {}
    todo = [(c.name, p, a.model) for c in sorted(SRC.iterdir()) if c.is_dir() for p in sorted(c.glob("*.jpg")) if f"{c.name}/{p.name}" not in done]
    print(len(todo), "photos to judge")
    new = not vf.exists()
    with open(vf, "a", newline="") as f, ThreadPoolExecutor(a.workers) as ex:
        w = csv.writer(f)
        if new: w.writerow(["class", "file", "keep", "shows_defect", "closeup", "why", "error"])
        for cls, p, v, err in ex.map(judge, todo):
            v = v or {}; keep = bool(v.get("keep"))
            w.writerow([cls, f"{cls}/{p.name}", keep, v.get("shows_defect"), v.get("vehicle_part_closeup"), v.get("why", ""), err]); f.flush()
            if keep: (DST / cls).mkdir(exist_ok=True); shutil.copy(p, DST / cls / p.name)
    rows = list(csv.DictReader(open(vf))); by = {}
    for r in rows: by.setdefault(r["class"], [0, 0]); by[r["class"]][1] += 1; by[r["class"]][0] += r["keep"] == "True"
    for c, (k, n) in sorted(by.items()): print(f"{c}: kept {k} of {n}")

if __name__ == "__main__": main()
