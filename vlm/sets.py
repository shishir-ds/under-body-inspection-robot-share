"""Loads the real photo sets with their hand labels: real_test (41 photos) and real_train (15 boxed + 12 healthy). Boxes are pixel [x0, y0, x1, y1]."""
import json
from pathlib import Path
R = Path.home() / "under_chassis_inspection_robot"

def load(name):
    d = R / name; a = json.load(open(d / "annotations.json")); cat = {c["id"]: c["name"] for c in a["categories"]}; by = {}
    for x in a["annotations"]: b = x["bbox"]; by.setdefault(x["image_id"], []).append((cat[x["category_id"]], b[0], b[1], b[0] + b[2], b[1] + b[3]))
    out = []
    for im in a["images"]:
        p = Path(im["file_name"]); p = p if p.is_absolute() else d / p
        out.append(dict(name=im["name"], path=str(p), w=im["width"], h=im["height"], gt=by.get(im["id"], []), healthy=False))
    for n in a.get("negatives", []):
        p = d / n["file_name"]; w, h = __import__("PIL.Image", fromlist=["x"]).open(p).size
        out.append(dict(name=n["name"], path=str(p), w=w, h=h, gt=[], healthy=True, part=n.get("part")))
    return out
