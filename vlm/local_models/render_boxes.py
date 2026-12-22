"""Render model boxes (red) next to the reference boxes (green, drawn by Claude) on the annotated photos. Output: data/claude_boxes/render_<model>_<k>.jpg
Run: python render_boxes.py hf_cosmos2b_v6a_boxes [--per-sheet 6]"""
import json, sys
from pathlib import Path
from PIL import Image, ImageDraw
sys.path.insert(0, str(Path(__file__).parent)); import score_boxes as S
H = S.H; model = sys.argv[1]; per = 6; W = 440
def draw(path, boxes, color, title):
    im = Image.open(path).convert("RGB"); im = im.resize((W, int(im.height * W / im.width))); d = ImageDraw.Draw(im)
    for b in boxes:
        y0, x0, y1, x1 = [v / 1000 for v in b["box_2d"]]; d.rectangle([x0 * W, y0 * im.height, x1 * W, y1 * im.height], outline=color, width=3); d.text((x0 * W + 3, y0 * im.height + 2), b["label"], fill=(255, 255, 0))
    d.rectangle([0, 0, W, 14], fill=(0, 0, 0)); d.text((3, 1), title, fill=color); return im
pairs = []
for a in S.ANN:
    raw = S.model_raw(model, a); pb = S.parse(raw) if raw else []
    pairs.append((draw(a["path"], a["boxes"], (60, 255, 60), f"REFERENCE {a['id'].split('/')[0]}" + (" (uncertain)" if a["uncertain"] else "")), draw(a["path"], pb, (255, 60, 60), f"{model[:22]} ({len(pb)} boxes)")))
for k in range(0, len(pairs), per):
    chunk = pairs[k: k + per]; rh = [max(l.height, r.height) for l, r in chunk]; sh = Image.new("RGB", (W * 2, sum(rh)), "white"); y = 0
    for (l, r), h in zip(chunk, rh): sh.paste(l, (0, y)); sh.paste(r, (W, y)); y += h
    sh.save(H / "data" / "claude_boxes" / f"render_{model}_{k // per}.jpg", quality=85)
print(len(pairs), "photos,", (len(pairs) + per - 1) // per, "sheets")
