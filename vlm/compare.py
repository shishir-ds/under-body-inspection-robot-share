"""Compare my hand boxes with the VLM's boxes: numbers + side-by-side sheets (mine = green, VLM = red).
  python vlm/compare.py <run_dir> <set> [out_dir]"""
import sys, os, collections
from pathlib import Path
from PIL import Image, ImageDraw
sys.path.insert(0, str(Path(__file__).parent))
import sets as S
sys.argv_save = sys.argv
import importlib.util
spec = importlib.util.spec_from_file_location("score_fns", Path(__file__).parent / "score.py")
src = open(Path(__file__).parent / "score.py").read().split("run = Path(sys.argv[1])")[0]; ns = {"__file__": str(Path(__file__).parent / "score.py")}; exec(src, ns); parse, iou = ns["parse"], ns["iou"]
run = Path(sys.argv[1]); items = S.load(sys.argv[2]); out = Path(sys.argv[3] if len(sys.argv) > 3 else run / "compare"); out.mkdir(exist_ok=True, parents=True)
best = collections.defaultdict(list); extra = collections.Counter(); n_g = collections.Counter(); tiles = []
for it in items:
    pr = parse(run / f"{it['name']}.json", it["w"], it["h"]) or []; gt = it["gt"]
    for g in gt:
        n_g[g[0]] += 1; c = [iou(g[1:], p[2:]) for p in pr if p[0] == g[0]]; best[g[0]].append(max(c) if c else 0.0)
    for p in pr:
        if not any(g[0] == p[0] and iou(g[1:], p[2:]) >= 0.3 for g in gt): extra[p[0]] += 1
    im = Image.open(it["path"]).convert("RGB"); s = 480 / max(im.size); im = im.resize((int(im.width * s), int(im.height * s))); d = ImageDraw.Draw(im)
    for g in gt: d.rectangle([v * s for v in g[1:]], outline=(0, 220, 0), width=3); d.text((g[1] * s + 4, g[2] * s + 3), "me:" + g[0], fill=(0, 220, 0))
    for p in pr: d.rectangle([v * s for v in p[2:]], outline=(255, 30, 30), width=3); d.text((p[2] * s + 4, p[5] * s - 12), "VLM:" + p[0], fill=(255, 30, 30))
    d.text((4, 2), it["name"] + (" (healthy)" if it["healthy"] else ""), fill=(255, 255, 0)); tiles.append(im)
for k in range(0, len(tiles), 6):
    sheet = Image.new("RGB", (480 * 3, 360 * 2), "black")
    for j, t in enumerate(tiles[k:k + 6]): sheet.paste(t.crop((0, 0, 480, 360)), ((j % 3) * 480, (j // 3) * 360))
    sheet.save(out / f"compare_{k // 6:02d}.jpg", quality=88)
print(f"{run.name}: my boxes {sum(n_g.values())}, VLM boxes matched at IoU>=0.3 / 0.5:")
for c in n_g:
    b = best[c]; print(f"  {c:14s} mine {n_g[c]:2d} | IoU>=0.3: {sum(x >= .3 for x in b):2d}  IoU>=0.5: {sum(x >= .5 for x in b):2d}  mean best IoU {sum(b) / len(b):.2f} | VLM boxes with no match of mine: {extra[c]}")
print("  VLM boxes with no match, other classes:", {c: n for c, n in extra.items() if c not in n_g})
print("sheets ->", out)
