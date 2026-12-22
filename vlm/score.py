"""Score the VLM answers against the hand labels (same idea as perception/eval_real_boxes.py, so numbers are comparable).
  python vlm/score.py <run_dir> <set>     e.g. isaac_out/vlm_runs/gemini-3.1-pro-preview__real_test real_test
Reports: mAP / mAP50 (torchmetrics), per class AP50, photos found / labelled, photos with a false alarm, recall at IoU 0.3 (labels are rough),
and for healthy photos (no defect) how many got any alarm. The detector's real-box mAP50 for reference: run 2 0.049, run 3 0.035."""
import json, re, sys
from pathlib import Path
import torch
from torchmetrics.detection import MeanAveragePrecision
sys.path.insert(0, str(Path(__file__).parent))
import sets as S, prompts as P
NAMES = list(P.CLASSES); IDX = {n: i for i, n in enumerate(NAMES)}

def parse(path, w, h):
    d = json.load(open(path))
    if "error" in d: return None
    t = re.sub(r"^```(?:json)?|```$", "", d["text"].strip(), flags=re.M).strip()
    try: arr = json.loads(t) if t else []
    except json.JSONDecodeError: return None
    if isinstance(arr, dict): arr = arr.get("detections") or arr.get("defects") or [arr]
    out = []
    for o in arr:
        try:
            y0, x0, y1, x1 = [float(v) for v in o["box_2d"]]; lab = o["label"]
            if lab not in IDX: continue
            out.append((lab, float(o.get("confidence", 0.5)), x0 / 1000 * w, y0 / 1000 * h, x1 / 1000 * w, y1 / 1000 * h))
        except (KeyError, ValueError, TypeError): continue
    return out

def iou(a, b):
    ix = max(0, min(a[2], b[2]) - max(a[0], b[0])); iy = max(0, min(a[3], b[3]) - max(a[1], b[1])); i = ix * iy
    return i / max(1e-9, (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - i)

run = Path(sys.argv[1]); items = S.load(sys.argv[2]); m50 = MeanAveragePrecision(iou_thresholds=[0.5], class_metrics=True); mall = MeanAveragePrecision(class_metrics=True)
found = {c: [0, 0] for c in NAMES}; hit03 = {c: [0, 0] for c in NAMES}; fa = {c: 0 for c in NAMES}; healthy = [0, 0]; failed = 0; boxed = 0
for it in items:
    f = run / f"{it['name']}.json"
    pr = parse(f, it["w"], it["h"]) if f.exists() else None
    if pr is None: failed += 1; pr = []
    gt = [g for g in it["gt"] if g[0] in IDX]
    pb = torch.tensor([p[2:] for p in pr]).reshape(-1, 4).float(); ps = torch.tensor([p[1] for p in pr]).float(); pl = torch.tensor([IDX[p[0]] for p in pr], dtype=torch.long)
    gb = torch.tensor([g[1:] for g in gt]).reshape(-1, 4).float(); gl = torch.tensor([IDX[g[0]] for g in gt], dtype=torch.long)
    for mm in (m50, mall): mm.update([dict(boxes=pb, scores=ps, labels=pl)], [dict(boxes=gb, labels=gl)])
    if it["healthy"]: healthy[1] += 1; healthy[0] += int(len(pr) > 0); continue
    boxed += 1; lab = {g[0] for g in gt}; fired = {p[0] for p in pr}
    for c in lab:
        found[c][1] += 1; found[c][0] += int(c in fired); hit03[c][1] += 1
        hit03[c][0] += int(any(g[0] == c and any(p[0] == c and iou(g[1:], p[2:]) >= 0.3 for p in pr) for g in gt))
    for c in fired - lab: fa[c] += 1
r50, r = m50.compute(), mall.compute(); ap = {NAMES[int(k)]: float(v) for k, v in zip(r50["classes"], r50["map_per_class"])}
print(f"{run.name}: {len(items)} photos ({boxed} with labels, {healthy[1]} healthy), {failed} unreadable answers")
print(f"  mAP {float(r['map']):.3f}   mAP50 {float(r50['map']):.3f}")
print(f"  {'class':14s} AP50   found/labelled   hit@IoU0.3   photos with false alarm")
for c in NAMES:
    if found[c][1] or fa[c]: print(f"  {c:14s} {ap.get(c, float('nan')):.3f}  {found[c][0]:3d} / {found[c][1]:<3d}        {hit03[c][0]:3d} / {hit03[c][1]:<3d}      {fa[c]:3d}")
if healthy[1]: print(f"  healthy photos with any alarm: {healthy[0]} / {healthy[1]}")
json.dump(dict(map=float(r["map"]), map50=float(r50["map"]), ap50=ap, found=found, hit03=hit03, false_alarms=fa, healthy_alarms=healthy), open(run / "score.json", "w"), indent=1)
