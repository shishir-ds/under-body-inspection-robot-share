"""Score a trained detector on the hand-labelled real test set (real_test/annotations.json, 41 photos, boxes drawn by looking at the photos).
  python eval_real_boxes.py <work_dir>        e.g. isaac_out/perception_v3 (uses <work_dir>/best)
Boxes are approximate (about +-5-10% of the image), so read AP50 / recall as rough numbers, not exact."""
import json, sys
from pathlib import Path
import torch
from PIL import Image
from torchmetrics.detection import MeanAveragePrecision
from common import load_cfg, build_model, letterbox, to_tensor, predict, DEFECTS

cfg = load_cfg(); work = Path(sys.argv[1]); ann = Path(cfg.get("real_test", str(Path.home() / "under_chassis_inspection_robot/real_test/annotations.json")))
coco = json.load(open(ann)); by = {}
for a in coco["annotations"]: by.setdefault(a["image_id"], []).append(a)
model, proc = build_model(cfg, str(work / "best")); model.cuda().eval(); H, W = cfg["image_hw"]; th = cfg["score_thresh"]
m50 = MeanAveragePrecision(iou_thresholds=[0.5], class_metrics=True); m = MeanAveragePrecision(class_metrics=True)
found = {c: [0, 0] for c in DEFECTS}      # per class: [photos where the class is labelled and detected (any box, score>th), photos labelled]
false_alarms = {c: 0 for c in DEFECTS}    # photos where the class fires but is not labelled
for im in coco["images"]:
    img = Image.open(im["file_name"]).convert("RGB"); arr, (s, px, py) = letterbox(img, cfg["image_hw"])
    with torch.no_grad(), torch.autocast("cuda", dtype=torch.bfloat16, enabled=cfg["bf16"]):
        sc, lab, bx = predict(model, to_tensor(arr, proc)[None].cuda())
    sc, lab, bx = sc[0].float().cpu(), lab[0].cpu(), bx[0].float().cpu()
    b = bx * torch.tensor([W, H, W, H]); b[:, [0, 2]] = (b[:, [0, 2]] - px) / s; b[:, [1, 3]] = (b[:, [1, 3]] - py) / s
    gt = by.get(im["id"], []); gb = torch.tensor([[a["bbox"][0], a["bbox"][1], a["bbox"][0] + a["bbox"][2], a["bbox"][1] + a["bbox"][3]] for a in gt]).reshape(-1, 4).float()
    gl = torch.tensor([a["category_id"] for a in gt], dtype=torch.long)
    for mm in (m, m50): mm.update([{"boxes": b, "scores": sc, "labels": lab}], [{"boxes": gb, "labels": gl}])
    labelled = {a["category_id"] for a in gt}; fired = {int(l) for l, s_ in zip(lab, sc) if s_ > th}
    for c in labelled: found[DEFECTS[c]][1] += 1; found[DEFECTS[c]][0] += int(c in fired)
    for c in fired - labelled: false_alarms[DEFECTS[c]] += 1
r, r50 = m.compute(), m50.compute()
print(f"{work.name}: real test set, {len(coco['images'])} photos, {len(coco['annotations'])} boxes")
print(f"  mAP {float(r['map']):.3f}   mAP50 {float(r50['map']):.3f}")
print(f"  {'class':14s} AP50   photos found / labelled   photos with false alarm (of {len(coco['images'])})")
ap = {DEFECTS[int(k)]: float(v) for k, v in zip(r50['classes'], r50['map_per_class'])}
for c in DEFECTS:
    if found[c][1] or false_alarms[c]: print(f"  {c:14s} {ap.get(c, float('nan')):.3f}  {found[c][0]:3d} / {found[c][1]:<3d}                {false_alarms[c]:3d}")
json.dump(dict(map=float(r['map']), map50=float(r50['map']), ap50=ap, found=found, false_alarms=false_alarms), open(work / "eval_real_boxes.json", "w"), indent=1)
