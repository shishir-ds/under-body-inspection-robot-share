"""Compare models on the downloaded photos: presence test (no boxes yet).
Test set: N photos per defect from data/data_input/<folder>/context (ground truth = folder name, folders are partly mislabelled) + M healthy part photos
(Kaggle 'Normal' mechanic parts). Each model is asked which of the 11 defect classes are visible (JSON list). Scores: recall of the folder's class,
share of photos with any wrong class, false alarms on healthy photos, seconds per photo.
Models: "ollama:<tag>" (local, needs `ollama serve`) or "gemini:<model>" (Vertex). Cached per photo in results/<model>/.
Run: python bench.py run ollama:qwen2.5vl:3b gemini:gemini-3-flash-preview [--n 10 --healthy 20]
     python bench.py score"""
import argparse, base64, csv, io, json, random, re, sys, time
from pathlib import Path
import requests
from PIL import Image
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from prompts import CLASSES

import os
HERE = Path(__file__).parent; DATA = HERE / "data"; BENCH = os.environ.get("BENCH", "original"); RES = HERE / ("results" if BENCH == "original" else "results_" + BENCH)   # BENCH=bench2 -> new photos from data/bench2 + the same 20 healthy parts
FOLDER_GT = {"rust": {"rust"}, "oil_leak": {"oil_leak"}, "grease": {"grease"}, "worn_tyre": {"tyre_worn"}, "tyre_cut_crack": {"tyre_cut"}, "tyre_bulge": {"tyre_bulge"},
             "strut_shock_leak": {"strut_leak"}, "broken_spring": {"spring_broken"}, "bent_strut_arm": {"arm_bent", "strut_bent"}, "worn_rotor_brake": {"rotor_worn"}}
IMG = {".jpg", ".jpeg", ".png"}

BENCH2_GT = {"arm_bent": {"arm_bent", "strut_bent"}, "strut_bent": {"arm_bent", "strut_bent"}}   # a bent arm/strut photo can be either: accept both

def testset(n, m):
    if BENCH == "bench2":
        items = [dict(id=f"{c.name}/{p.name}", path=p, gt=BENCH2_GT.get(c.name, {c.name}), kind=c.name) for c in sorted((DATA / "bench2").iterdir()) if c.is_dir() for p in sorted(c.glob("*.jpg"))]
        random.seed(0); hs = sorted(p for p in (DATA / "kaggle" / "mechanic-component-images-normal-defected" / "Normal").glob("*") if p.suffix.lower() in IMG)
        return items + [dict(id=f"healthy/{p.name}", path=p, gt=set(), kind="healthy") for p in random.sample(hs, min(m, len(hs)))]
    random.seed(0); items = []
    for fol in FOLDER_GT:
        fs = sorted(p for p in (DATA / "data_input" / fol / "context").glob("*") if p.suffix.lower() in IMG)
        items += [dict(id=f"{fol}/{p.name}", path=p, gt=FOLDER_GT[fol], kind=fol) for p in random.sample(fs, min(n, len(fs)))]
    hs = sorted(p for p in (DATA / "kaggle" / "mechanic-component-images-normal-defected" / "Normal").glob("*") if p.suffix.lower() in IMG)
    items += [dict(id=f"healthy/{p.name}", path=p, gt=set(), kind="healthy") for p in random.sample(hs, min(m, len(hs)))]
    return items

def prompt():
    lines = "\n".join(f'- "{k}": {v}' for k, v in CLASSES.items())
    return ("You are inspecting a photo of a car's underbody, suspension, tyres or brakes for defects.\nDefect types:\n" + lines +
            "\n\nOnly report a defect you can actually see. If the part looks healthy, report nothing.\n"
            'Answer with JSON only: {"defects": [list of the defect type names above that are visible, empty list if none]}')

def b64(path, side=896):
    im = Image.open(path).convert("RGB"); s = side / max(im.size)
    if s < 1: im = im.resize((int(im.width * s), int(im.height * s)))
    b = io.BytesIO(); im.save(b, "JPEG", quality=90); return base64.b64encode(b.getvalue()).decode()

def call(model, path):
    kind, name = model.split(":", 1)
    if kind == "ollama":
        r = requests.post("http://127.0.0.1:11434/api/chat", timeout=600, json=dict(model=name, stream=False, format="json", options=dict(temperature=0),
                          messages=[dict(role="user", content=prompt(), images=[b64(path)])]))
        r.raise_for_status(); return r.json()["message"]["content"]
    if kind == "llamacpp":      # llama-server (OpenAI-compatible) on port 8080; `name` is just a label for the results folder
        r = requests.post("http://127.0.0.1:8080/v1/chat/completions", timeout=600, json=dict(temperature=0, max_tokens=300, messages=[dict(role="user", content=[
            dict(type="image_url", image_url=dict(url="data:image/jpeg;base64," + b64(path))), dict(type="text", text=prompt())])]))
        r.raise_for_status(); return r.json()["choices"][0]["message"]["content"]
    from gemini_client import ask
    r = ask(name, prompt(), str(path))
    if "error" in r: raise RuntimeError(r["error"])
    return r["text"]

def parse(txt):
    try: d = json.loads(txt)
    except Exception:
        m = re.search(r"\{.*\}", txt, re.S); d = json.loads(m.group(0)) if m else {}
    v = d.get("defects", []) if isinstance(d, dict) else d
    return sorted({x for x in v if isinstance(x, str) and x in CLASSES})

def run(models, n, m):
    items = testset(n, m); print(len(items), "photos")
    for model in models:
        d = RES / model.replace(":", "_").replace("/", "_"); d.mkdir(parents=True, exist_ok=True)
        for i, it in enumerate(items):
            f = d / (it["id"].replace("/", "__") + ".json")
            if f.exists(): continue
            t = time.time()
            try: txt = call(model, it["path"]); err = ""
            except Exception as e: txt, err = "", str(e)[:200]
            f.write_text(json.dumps(dict(id=it["id"], raw=txt, pred=parse(txt) if txt else [], sec=round(time.time() - t, 2), error=err)))
            if i % 10 == 9: print(model, i + 1, "/", len(items), flush=True)

def score(n, m):
    items = {it["id"]: it for it in testset(n, m)}; rows = []
    for d in sorted(RES.iterdir()):
        if not d.is_dir(): continue
        hit = tot = wrong = ok = 0; healthy = fa = 0; secs = []; per = {}
        for f in d.glob("*.json"):
            r = json.load(open(f)); it = items.get(r["id"])
            if not it or r["error"]: continue
            pred = set(r["pred"]); secs.append(r["sec"])
            if it["kind"] == "healthy": healthy += 1; fa += bool(pred); continue
            tot += 1; h = bool(pred & it["gt"]); hit += h; wrong += bool(pred - it["gt"]); per.setdefault(it["kind"], []).append(h)
        if tot: rows.append((d.name, tot, hit / tot, wrong / tot, fa / healthy if healthy else float("nan"), sum(secs) / len(secs), per))
    print(f"{'model':36} {'n':>4} {'recall':>7} {'extra-class':>12} {'healthy FA':>11} {'s/photo':>8}")
    for name, tot, rec, wr, fa, sec, per in rows: print(f"{name:36} {tot:4d} {rec:7.2f} {wr:12.2f} {fa:11.2f} {sec:8.1f}")
    print("\nrecall per class:"); cls = sorted({k for r in rows for k in r[6]})
    print(f"{'':36} " + " ".join(f"{c[:9]:>9}" for c in cls))
    for name, *_, per in rows: print(f"{name:36} " + " ".join(f"{sum(per.get(c, [])) }/{len(per.get(c, [])):<7}".rjust(9) for c in cls))

if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("cmd", choices=["run", "score"]); ap.add_argument("models", nargs="*"); ap.add_argument("--n", type=int, default=10); ap.add_argument("--healthy", type=int, default=20)
    a = ap.parse_args(); run(a.models, a.n, a.healthy) if a.cmd == "run" else score(a.n, a.healthy)
