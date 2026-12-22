"""Score predicted boxes against the Claude-drawn boxes (data/claude_boxes/annotations.json) at IoU 0.5.
Predictions: Gemini (run live, cached in results_boxes/gemini/) or a model's saved raw answers (results/<dir>/*.json, 'raw' text with {"defects":[{label, box_2d}]}).
Metrics: class-aware precision / recall / F1 at IoU 0.5, class-agnostic recall (is the defect located at all, ignoring the label), per class recall.
Run: python score_boxes.py [--gemini] [--dirs hf_cosmos2b_v5_boxes ...]"""
import argparse, json, sys, collections
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1])); from gemini_client import ask; from prompts import build_prompt, CLASSES
H = Path(__file__).parent; ANN = json.load(open(H / "data" / "claude_boxes" / "annotations.json"))
def iou(a, b):
    y0, x0, y1, x1 = max(a[0], b[0]), max(a[1], b[1]), min(a[2], b[2]), min(a[3], b[3]); i = max(0, y1 - y0) * max(0, x1 - x0)
    u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - i; return i / u if u > 0 else 0.0
def parse(txt):
    try: v = json.loads(txt[txt.index("{"): txt.rindex("}") + 1]).get("defects", [])
    except Exception:
        try: v = json.loads(txt[txt.index("["): txt.rindex("]") + 1])
        except Exception: return []
    return [b for b in v if isinstance(b, dict) and b.get("label") in CLASSES and isinstance(b.get("box_2d"), list) and len(b["box_2d"]) == 4]
def gemini(a):
    f = H / "results_boxes" / "gemini" / (a["id"].replace("/", "__") + ".json"); f.parent.mkdir(parents=True, exist_ok=True)
    if f.exists(): return json.load(open(f))["raw"]
    r = ask("gemini-3.1-pro-preview", build_prompt(), a["path"]); f.write_text(json.dumps(dict(raw=r.get("text", ""), error=r.get("error", "")))); return r.get("text", "")
def model_raw(d, a):
    f = H / "results" / d / (a["id"].replace("/", "__") + ".json"); return json.load(open(f))["raw"] if f.exists() else None
def score(name, getraw, skip_uncertain):
    tp = fp = fn = tp_any = n_gt = 0; per = collections.defaultdict(lambda: [0, 0]); n = 0; hit_c = n_pred = 0
    for a in ANN:
        if skip_uncertain and a["uncertain"]: continue
        raw = getraw(a)
        if raw is None: continue
        n += 1; pb = parse(raw); gb = a["boxes"]; used = set(); used_any = set(); hit = 0
        for p in pb:
            best = max(((iou(p["box_2d"], g["box_2d"]), j) for j, g in enumerate(gb) if j not in used and g["label"] == p["label"]), default=(0, -1))
            if best[0] >= 0.5: used.add(best[1]); hit += 1
            anyb = max(((iou(p["box_2d"], g["box_2d"]), j) for j, g in enumerate(gb) if j not in used_any), default=(0, -1))
            if anyb[0] >= 0.5: used_any.add(anyb[1])
        for g in gb:        # "lands on the defect": the centre of some predicted box (same label) falls inside the reference box
            if any(p["label"] == g["label"] and g["box_2d"][0] <= (p["box_2d"][0] + p["box_2d"][2]) / 2 <= g["box_2d"][2] and g["box_2d"][1] <= (p["box_2d"][1] + p["box_2d"][3]) / 2 <= g["box_2d"][3] for p in pb): hit_c += 1
        tp += hit; fp += len(pb) - hit; fn += len(gb) - hit; tp_any += len(used_any); n_gt += len(gb)
        for j, g in enumerate(gb): per[g["label"]][1] += 1; per[g["label"]][0] += j in used
    p = tp / max(tp + fp, 1); r = tp / max(tp + fn, 1)
    print(f"{name:28} photos {n:2d}  P {p:.2f}  R {r:.2f}  F1 {2*p*r/max(p+r,1e-9):.2f}  | located (any label) {tp_any/max(n_gt,1):.2f} | centre lands on defect {hit_c/max(n_gt,1):.2f}")
    return per
if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--gemini", action="store_true"); ap.add_argument("--dirs", nargs="*", default=[]); ap.add_argument("--confident-only", action="store_true"); a = ap.parse_args()
    pers = {}
    if a.gemini: pers["gemini-3.1-pro"] = score("gemini-3.1-pro", gemini, a.confident_only)
    for d in a.dirs: pers[d] = score(d, lambda x, d=d: model_raw(d, x), a.confident_only)
    cls = sorted({c for p in pers.values() for c in p}); print("\nrecall per class (boxes found / boxes): " + " ".join(f"{c[:8]:>9}" for c in cls))
    for k, p in pers.items(): print(f"{k:28} " + " ".join(f"{p[c][0]}/{p[c][1]}".rjust(9) for c in cls))
