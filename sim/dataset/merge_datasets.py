"""Merge dataset folders into one, renumbering images and annotations.
  python3 sim/dataset/merge_datasets.py [--dry] <out_dir> <dir>[:<keep first N images>] ...
Glitch filter: in every block of 25 consecutive images, if fewer than 40% of the images that had defects placed show a visible one, the images of that block
with placed-but-not-visible defects are dropped (the defect may be in the picture without a label). --dry only reports. Copies images/ and masks/, rewrites annotations.json (image ids, file names, annotation ids). Only needs the standard library."""
import json, shutil, sys
from pathlib import Path

args = sys.argv[1:]; dry = "--dry" in args; args = [a for a in args if a != "--dry"]
out = Path(args[0])
if not dry: (out / "images").mkdir(parents=True, exist_ok=True); (out / "masks").mkdir(exist_ok=True)


def bad_images(images, block=25, thresh=0.4):
    """ids of images to drop: placed-but-not-visible images inside blocks where defects mostly went unseen."""
    drop = set(); ims = sorted(images, key=lambda i: i["id"])
    for lo in range(0, len(ims), block):
        sl = ims[lo:lo + block]; placed = [i for i in sl if i.get("defects_placed")]
        if len(placed) >= 5 and sum(1 for i in placed if i["defects"]) < thresh * len(placed): drop |= {i["id"] for i in placed if not i["defects"]}
    return drop
merged = None; n = 0; aid = 1
for spec in args[1:]:
    path, _, keep = spec.partition(":"); d = Path(path); coco = json.load(open(d / "annotations.json"))
    if merged is None:
        merged = dict(images=[], annotations=[], categories=coco["categories"])
        if not dry: shutil.copy(d / "classes.json", out / "classes.json")
    ids = {im["id"]: im for im in sorted(coco["images"], key=lambda i: i["id"])}
    chosen = list(ids.values())[: int(keep)] if keep else list(ids.values()); remap = {}
    bad = bad_images(chosen); chosen = [im for im in chosen if im["id"] not in bad]; print(f"{spec}: glitch filter drops {len(bad)} images")
    for im in chosen:
        if not (d / im["file_name"]).exists() or not (d / im["mask"]).exists(): continue
        remap[im["id"]] = n
        if dry: n += 1; continue
        new = dict(im, id=n, file_name=f"images/{n:06d}.jpg", mask=f"masks/{n:06d}.png")
        shutil.copy(d / im["file_name"], out / new["file_name"]); shutil.copy(d / im["mask"], out / new["mask"]); merged["images"].append(new); n += 1
    for a in coco["annotations"]:
        if a["image_id"] in remap: merged["annotations"].append(dict(a, id=aid, image_id=remap[a["image_id"]])); aid += 1
    print(f"{spec}: kept {len(remap)} images")
if not dry: json.dump(merged, open(out / "annotations.json", "w"))
print(f"{'(dry run) ' if dry else ''}merged: {n} images, {aid - 1} annotations -> {out}")
