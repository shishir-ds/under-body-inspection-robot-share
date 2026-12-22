"""Run the trained detector on real photos and video frames. No real boxes exist, so:
 - photos whose file name says what they show are scored per image (did it find that defect type?)
 - every image is saved with its detections drawn so they can be judged by eye.
Real images are letterboxed to the same 640x480 canvas the model was trained on.
"""
import json, csv
from pathlib import Path
import torch
from PIL import Image, ImageDraw
from common import load_cfg, build_model, letterbox, to_tensor, predict, DEFECTS

cfg = load_cfg(); work = Path(cfg["work_dir"]); out = work / "real"; out.mkdir(exist_ok=True, parents=True)
model, proc = build_model(cfg, str(work / "best")); model.cuda().eval()
H, W = cfg["image_hw"]; th = cfg["score_thresh"]

# file-name keyword -> defect we expect to see (None = not a defect photo, only look at it)
EXPECT = [("oil", "oil_leak"), ("rust", "rust"), ("worn", "tyre_worn"), ("crack", "tyre_cut")]
real = Path(cfg["real_dir"]); photos = [p for p in sorted(real.iterdir()) if p.suffix.lower() in (".jpg", ".jpeg", ".webp", ".png")]
frames = sorted((Path(cfg["real_dir"]).parent / "data_work" / "frames").rglob("*.jpg"))
rows = []
for p in photos + frames:
    kind = "photo" if p in photos else "frame"
    key = p.parent.name if kind == "frame" else p.stem
    exp = next((d for k, d in EXPECT if k in key.lower()), None) if kind == "photo" else None
    img = Image.open(p).convert("RGB")
    arr, (s, px, py) = letterbox(img, cfg["image_hw"])
    with torch.no_grad(), torch.autocast("cuda", dtype=torch.bfloat16, enabled=cfg["bf16"]):
        sc, lab, bx = predict(model, to_tensor(arr, proc)[None].cuda())
    sc, lab, bx = sc[0].float().cpu(), lab[0].cpu(), bx[0].float().cpu()
    keep = sc > th
    b = bx * torch.tensor([W, H, W, H]); b[:, [0, 2]] = (b[:, [0, 2]] - px) / s; b[:, [1, 3]] = (b[:, [1, 3]] - py) / s
    d = ImageDraw.Draw(img)
    found = {}
    for sc_, l, bb in zip(sc[keep], lab[keep], b[keep]):
        n = DEFECTS[int(l)]; found[n] = max(found.get(n, 0), float(sc_))
        d.rectangle(bb.tolist(), outline=(255, 0, 0), width=max(2, img.width // 300))
        d.text((bb[0] + 3, bb[1] + 3), f"{n} {float(sc_):.2f}", fill=(255, 255, 0))
    img.thumbnail((1000, 1000)); img.save(out / f"{kind}_{p.parent.name if kind=='frame' else ''}{p.stem}.jpg")
    rows.append({"kind": kind, "file": f"{p.parent.name}/{p.name}", "expected": exp or "", "found": json.dumps(found),
                 "hit": (exp in found) if exp else ""})
with open(out / "real_results.csv", "w", newline="") as f:
    w = csv.DictWriter(f, rows[0].keys()); w.writeheader(); w.writerows(rows)
sc_rows = [r for r in rows if r["expected"]]
print(f"photos with a named defect: {sum(r['hit'] for r in sc_rows)}/{len(sc_rows)} found the expected type at score>{th}")
for r in sc_rows: print(f"  {r['file']:32s} expected {r['expected']:10s} found {r['found']}")
fr = [r for r in rows if r["kind"] == "frame"]
print(f"video frames: {len(fr)}, with any detection: {sum(1 for r in fr if r['found'] != '{}')}")
