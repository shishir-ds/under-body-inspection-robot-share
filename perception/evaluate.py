"""Score on a simulated split: COCO mAP, per-class AP, and image-level detect/no-detect rates."""
import json, sys
from pathlib import Path
import numpy as np, torch
from PIL import Image
from torchmetrics.detection import MeanAveragePrecision
from common import load_cfg, build_model, letterbox, to_tensor, predict, DEFECTS


@torch.no_grad()
def run_map(model, proc, split, cfg, bs=16, return_preds=False):
    work = Path(cfg["work_dir"]); c = json.load(open(work / f"{split}.json"))
    by = {}
    for a in c["annotations"]:
        by.setdefault(a["image_id"], []).append(a)
    H, W = cfg["image_hw"]; model.eval()
    met = MeanAveragePrecision(class_metrics=True); preds_out = {}
    for i in range(0, len(c["images"]), bs):
        ims = c["images"][i:i + bs]; xs = []; meta = []
        for im in ims:
            arr, m = letterbox(Image.open(im["file_name"]).convert("RGB"), cfg["image_hw"])
            xs.append(to_tensor(arr, proc)); meta.append(m)
        with torch.autocast("cuda", dtype=torch.bfloat16, enabled=cfg["bf16"]):
            sc, lab, bx = predict(model, torch.stack(xs).cuda())
        for im, (s, px, py), sc_, lab_, bx_ in zip(ims, meta, sc.float().cpu(), lab.cpu(), bx.float().cpu()):
            b = bx_ * torch.tensor([W, H, W, H]); b[:, [0, 2]] = (b[:, [0, 2]] - px) / s; b[:, [1, 3]] = (b[:, [1, 3]] - py) / s
            gt = by.get(im["id"], [])
            gb = torch.tensor([[a["bbox"][0], a["bbox"][1], a["bbox"][0] + a["bbox"][2], a["bbox"][1] + a["bbox"][3]] for a in gt]).reshape(-1, 4).float()
            met.update([{"boxes": b, "scores": sc_, "labels": lab_}],
                       [{"boxes": gb, "labels": torch.tensor([a["category_id"] for a in gt], dtype=torch.long)}])
            preds_out[im["id"]] = (sc_, lab_, b)
    r = met.compute()
    out = {k: float(v) for k, v in r.items() if v.numel() == 1}
    out["per_class_ap"] = {DEFECTS[int(k)]: float(v) for k, v in zip(r["classes"], r["map_per_class"])}
    return (out, preds_out) if return_preds else out


if __name__ == "__main__":
    cfg = load_cfg(); split = sys.argv[1] if len(sys.argv) > 1 else "test"
    model, proc = build_model(cfg, str(Path(cfg["work_dir"]) / "best")); model.cuda()
    r, preds = run_map(model, proc, split, cfg, return_preds=True)
    c = json.load(open(Path(cfg["work_dir"]) / f"{split}.json"))
    have = {}
    for a in c["annotations"]:
        have.setdefault(a["image_id"], set()).add(a["category_id"])
    th = cfg["score_thresh"]; tp = fn = fp = tn = 0
    for im in c["images"]:
        sc, lab, _ = preds[im["id"]]; found = set(lab[sc > th].tolist()); g = have.get(im["id"], set())
        if g:
            tp += len(found & g); fn += len(g - found); fp += len(found - g)
        else:
            fp += len(found); tn += int(not found)
    r["image_level"] = {"score_thresh": th, "defect_types_found": tp, "defect_types_missed": fn,
                        "false_types": fp, "clean_images_with_no_alarm": tn,
                        "clean_images": sum(1 for im in c["images"] if im["id"] not in have)}
    json.dump(r, open(Path(cfg["work_dir"]) / f"eval_{split}.json", "w"), indent=1)
    print(json.dumps(r, indent=1))
