"""Contact sheets with a 0-1000 coordinate grid, so boxes can be read off by eye. 4 photos per sheet. Photos = first N per class of the held-out benchmark (never trained on).
Output: data/claude_boxes/sheets/sheet_XX.jpg and data/claude_boxes/items.json (index -> id, path, folder). Run: python make_label_sheets.py [--per-class 4]"""
import argparse, json
from pathlib import Path
from PIL import Image, ImageDraw
import bench
OUT = Path(__file__).parent / "data" / "claude_boxes"
ap = argparse.ArgumentParser(); ap.add_argument("--per-class", type=int, default=4); a = ap.parse_args()
items = [it for it in bench.testset(10, 20) if it["kind"] != "healthy"]; by = {}
for it in items: by.setdefault(it["kind"], []).append(it)
sel = [it for k in sorted(by) for it in by[k][: a.per_class]]; json.dump([dict(i=i, id=it["id"], path=str(it["path"]), kind=it["kind"]) for i, it in enumerate(sel)], open(OUT / "items.json", "w"), indent=1)
W = 700
def tile(i, it):
    im = Image.open(it["path"]).convert("RGB"); im = im.resize((W, max(1, int(im.height * W / im.width)))); d = ImageDraw.Draw(im, "RGBA")
    for g in range(100, 1000, 100):
        x, y = g / 1000 * im.width, g / 1000 * im.height; c = (255, 255, 0, 110) if g % 500 else (255, 80, 80, 170)
        d.line([(x, 0), (x, im.height)], fill=c, width=1); d.line([(0, y), (im.width, y)], fill=c, width=1)
        d.text((x + 2, 2), str(g), fill=(255, 255, 0, 255)); d.text((2, y + 2), str(g), fill=(255, 255, 0, 255))
    d.rectangle([0, im.height - 16, 330, im.height], fill=(0, 0, 0, 200)); d.text((3, im.height - 14), f"#{i} {it['kind']}  (x right, y down, 0-1000)", fill=(120, 255, 120, 255)); return im
for s in range(0, len(sel), 4):
    ims = [tile(s + j, it) for j, it in enumerate(sel[s: s + 4])]; H = max(i.height for i in ims); sh = Image.new("RGB", (W * 2, H * 2), "white")
    for j, im in enumerate(ims): sh.paste(im, ((j % 2) * W, (j // 2) * H))
    sh.save(OUT / "sheets" / f"sheet_{s // 4:02d}.jpg", quality=88)
print(len(sel), "photos,", (len(sel) + 3) // 4, "sheets")
