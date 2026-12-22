"""Fine-tune RT-DETR on the defect train split. Saves best weights by val mAP."""
import json, random, time, sys
from pathlib import Path
import numpy as np, torch
from PIL import Image
from torch.utils.data import Dataset, DataLoader
from common import load_cfg, build_model, letterbox, to_tensor, predict, DEFECTS
from evaluate import run_map

cfg = load_cfg()
work = Path(cfg["work_dir"])
torch.manual_seed(cfg["seed"]); random.seed(cfg["seed"]); np.random.seed(cfg["seed"])
dev = "cuda"

# Weights & Biases: live curves in the browser. Needs WANDB_API_KEY in the environment.
import os
wb = None
if cfg.get("wandb", {}).get("enabled") and os.environ.get("WANDB_API_KEY"):
    import wandb
    wb = wandb.init(project=cfg["wandb"]["project"], name=cfg["wandb"].get("run_name"), config=cfg,
                    dir=str(work), settings=wandb.Settings(console="off"))
elif cfg.get("wandb", {}).get("enabled"):
    print("WANDB_API_KEY not set: training without W&B", flush=True)
model, proc = build_model(cfg)
model.to(dev)


class DS(Dataset):
    def __init__(self, split, train):
        c = json.load(open(work / f"{split}.json"))
        self.imgs = c["images"]; self.train = train
        self.by = {}
        for a in c["annotations"]:
            self.by.setdefault(a["image_id"], []).append(a)

    def __len__(self): return len(self.imgs)

    def __getitem__(self, i):
        im = self.imgs[i]
        img = Image.open(im["file_name"]).convert("RGB")
        arr, (s, px, py) = letterbox(img, cfg["image_hw"])
        H, W = cfg["image_hw"]
        boxes, labels = [], []
        for a in self.by.get(im["id"], []):
            x, y, w, h = a["bbox"]
            boxes.append([(x + w / 2) * s + px, (y + h / 2) * s + py, w * s, h * s]); labels.append(a["category_id"])
        boxes = np.array(boxes, dtype=np.float32).reshape(-1, 4)
        if self.train:
            if random.random() < 0.5:                       # horizontal flip
                arr = arr[:, ::-1].copy(); boxes[:, 0] = W - boxes[:, 0]
            arr = np.clip(arr * random.uniform(0.75, 1.25) + random.uniform(-0.05, 0.05), 0, 1)  # brightness
        boxes[:, [0, 2]] /= W; boxes[:, [1, 3]] /= H
        return to_tensor(arr.astype(np.float32), proc), {"class_labels": torch.tensor(labels, dtype=torch.long),
                                                          "boxes": torch.from_numpy(boxes)}


def collate(b): return torch.stack([x[0] for x in b]), [x[1] for x in b]


tr = DataLoader(DS("train", True), batch_size=cfg["batch_size"], shuffle=True, num_workers=4, collate_fn=collate, drop_last=True)
backbone = [p for n, p in model.named_parameters() if "backbone" in n]
rest = [p for n, p in model.named_parameters() if "backbone" not in n]
opt = torch.optim.AdamW([{"params": rest, "lr": cfg["lr"]}, {"params": backbone, "lr": cfg["lr_backbone"]}],
                        weight_decay=cfg["weight_decay"])
sched = torch.optim.lr_scheduler.OneCycleLR(opt, max_lr=[cfg["lr"], cfg["lr_backbone"]],
                                            total_steps=cfg["epochs"] * len(tr), pct_start=0.05)
best = -1; log = []; step = 0
for ep in range(cfg["epochs"]):
    model.train(); t0 = time.time(); tot = 0
    for x, lab in tr:
        x = x.to(dev); lab = [{k: v.to(dev) for k, v in l.items()} for l in lab]
        with torch.autocast("cuda", dtype=torch.bfloat16, enabled=cfg["bf16"]):
            loss = model(pixel_values=x, labels=lab).loss
        opt.zero_grad(); loss.backward()
        torch.nn.utils.clip_grad_norm_(model.parameters(), 0.1)
        opt.step(); sched.step(); tot += loss.item(); step += 1
        if wb and step % 20 == 0:
            wb.log({"train/loss_step": loss.item(), "train/lr": sched.get_last_lr()[0]}, step=step)
    m = run_map(model, proc, "val", cfg)
    log.append({"epoch": ep, "loss": tot / len(tr), "val_map": m["map"], "val_map50": m["map_50"]})
    print(f"ep {ep:2d} loss {tot/len(tr):.3f} val mAP {m['map']:.3f} mAP50 {m['map_50']:.3f} ({time.time()-t0:.0f}s)", flush=True)
    if wb:
        wb.log({"epoch": ep, "train/loss": tot / len(tr), "val/mAP": m["map"], "val/mAP50": m["map_50"],
                **{f"val_AP/{k}": v for k, v in m["per_class_ap"].items()}}, step=step)
    if m["map"] > best:
        best = m["map"]; model.save_pretrained(work / "best")
    json.dump(log, open(work / "train_log.json", "w"), indent=1)
print("best val mAP", best)
if wb: wb.finish()
