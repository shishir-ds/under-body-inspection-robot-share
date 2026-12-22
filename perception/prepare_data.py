"""Make defect-only train/val/test COCO files from dataset_v2.

dataset_v2 labels 78 classes: 67 car parts plus the 11 defects. The detector only
learns the defects, so part boxes are dropped. Images with no defect stay as
background examples. The split is random with a fixed seed, balanced so each
defect type appears in every split.
"""
import json, random, collections
from common import load_cfg, DEFECTS

cfg = load_cfg()
from pathlib import Path
src = Path(cfg["data_dir"]); out = Path(cfg["work_dir"]); out.mkdir(parents=True, exist_ok=True)
d = json.load(open(src / "annotations.json"))
name = {c["id"]: c["name"] for c in d["categories"]}
cid = {n: i for i, n in enumerate(DEFECTS)}

boxes = collections.defaultdict(list)
for a in d["annotations"]:
    n = name[a["category_id"]]
    x, y, w, h = a["bbox"]
    if n in cid and w >= 4 and h >= 4:
        boxes[a["image_id"]].append({"bbox": [x, y, w, h], "category_id": cid[n]})

imgs = d["images"]
rng = random.Random(cfg["seed"])
# group images by their rarest defect type so every split sees every type
def key(im):
    cs = [b["category_id"] for b in boxes[im["id"]]]
    return min(cs, key=lambda c: sum(1 for i in imgs for b in boxes[i["id"]] if b["category_id"] == c)) if cs else -1
groups = collections.defaultdict(list)
for im in imgs:
    groups[key(im)].append(im)
split = {"train": [], "val": [], "test": []}
for g, items in groups.items():
    rng.shuffle(items)
    nv, nt = round(len(items) * cfg["val_frac"]), round(len(items) * cfg["test_frac"])
    split["val"] += items[:nv]; split["test"] += items[nv:nv + nt]; split["train"] += items[nv + nt:]

for s, items in split.items():
    coco = {"images": [], "annotations": [], "categories": [{"id": i, "name": n} for i, n in enumerate(DEFECTS)]}
    for im in items:
        coco["images"].append({"id": im["id"], "file_name": str(src / im["file_name"]),
                               "width": im["width"], "height": im["height"]})
        for b in boxes[im["id"]]:
            coco["annotations"].append({"id": len(coco["annotations"]), "image_id": im["id"],
                                        "iscrowd": 0, "area": b["bbox"][2] * b["bbox"][3], **b})
    json.dump(coco, open(out / f"{s}.json", "w"))
    c = collections.Counter(DEFECTS[a["category_id"]] for a in coco["annotations"])
    neg = sum(1 for im in items if not boxes[im["id"]])
    print(f"{s}: {len(items)} images, {len(coco['annotations'])} boxes, {neg} without defects")
    print("   ", dict(c))
