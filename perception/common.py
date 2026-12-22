"""Shared helpers: config, defect class list, letterboxed image loading, model construction."""
import json, yaml
from pathlib import Path
import numpy as np
from PIL import Image
import torch

HERE = Path(__file__).parent
DEFECTS = ["rust", "oil_leak", "grease", "tyre_cut", "tyre_bulge", "tyre_worn",
           "strut_leak", "strut_bent", "spring_broken", "arm_bent", "rotor_worn"]


def load_cfg():
    return yaml.safe_load(open(HERE / "config.yaml"))


def letterbox(img, hw):
    """Fit PIL image into an (h,w) canvas keeping aspect; returns array HxWx3 float 0-1 and (scale, padx, pady)."""
    H, W = hw
    w, h = img.size
    s = min(W / w, H / h)
    nw, nh = round(w * s), round(h * s)
    canvas = Image.new("RGB", (W, H), (114, 114, 114))
    px, py = (W - nw) // 2, (H - nh) // 2
    canvas.paste(img.resize((nw, nh), Image.BILINEAR), (px, py))
    return np.asarray(canvas, dtype=np.float32) / 255.0, (s, px, py)


def to_tensor(arr, proc):
    t = torch.from_numpy(arr).permute(2, 0, 1)
    if getattr(proc, "do_normalize", False):
        mean = torch.tensor(proc.image_mean).view(3, 1, 1)
        std = torch.tensor(proc.image_std).view(3, 1, 1)
        t = (t - mean) / std
    return t


def build_model(cfg, weights=None):
    from transformers import RTDetrForObjectDetection, RTDetrImageProcessor
    id2label = {i: n for i, n in enumerate(DEFECTS)}
    src = weights or cfg["model"]
    model = RTDetrForObjectDetection.from_pretrained(
        src, num_labels=len(DEFECTS), id2label=id2label,
        label2id={n: i for i, n in id2label.items()}, ignore_mismatched_sizes=True)
    proc = RTDetrImageProcessor.from_pretrained(cfg["model"])
    return model, proc


@torch.no_grad()
def predict(model, x, topk=100):
    """x: (B,3,H,W). Returns per image (scores, labels, boxes_xyxy_normalised)."""
    out = model(pixel_values=x)
    prob = out.logits.sigmoid()                      # B,Q,C
    B, Q, C = prob.shape
    sc, idx = prob.flatten(1).topk(topk, dim=1)
    q, lab = idx // C, idx % C
    cxcywh = out.pred_boxes.gather(1, q.unsqueeze(-1).expand(-1, -1, 4))
    cx, cy, w, h = cxcywh.unbind(-1)
    xyxy = torch.stack([cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2], -1).clamp(0, 1)
    return sc, lab, xyxy
