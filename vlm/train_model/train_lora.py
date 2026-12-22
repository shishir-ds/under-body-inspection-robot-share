"""LoRA fine-tune a Qwen3-VL-family model (Cosmos-Reason2-2B or Qwen3-VL-2B) to answer: which of the 11 defect classes are visible? -> {"defects": [...]}.
Vision tower frozen; LoRA on the language model's attention + MLP. Runs on one NVIDIA GPU (2B model in bf16 needs ~12-16 GB with gradient checkpointing).
Data: bundle made by pack_bundle.py (images/ + train.jsonl + val.jsonl with relative paths).
Run (on the GPU VM):  python train_lora.py --bundle bundle --base nvidia/Cosmos-Reason2-2B --out runs/cosmos2b_v1 [--epochs 3] [--smoke]
Outputs: <out>/adapter (LoRA), <out>/merged (full model for GGUF conversion), <out>/log.txt, per-epoch val scores."""
import argparse, json, math, os, random, sys, time
from pathlib import Path
import torch
from PIL import Image, ImageEnhance
from peft import LoraConfig, get_peft_model
from transformers import AutoModelForImageTextToText, AutoProcessor, get_cosine_schedule_with_warmup

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from prompts import CLASSES

def prompt():          # identical to local_models/bench.py so the fine-tuned model is scored on the same question
    lines = "\n".join(f'- "{k}": {v}' for k, v in CLASSES.items())
    return ("You are inspecting a photo of a car's underbody, suspension, tyres or brakes for defects.\nDefect types:\n" + lines +
            "\n\nOnly report a defect you can actually see. If the part looks healthy, report nothing.\n"
            'Answer with JSON only: {"defects": [list of the defect type names above that are visible, empty list if none]}')
PROMPT = prompt()
def prompt_box():
    lines = "\n".join(f'- "{k}": {v}' for k, v in CLASSES.items())
    return ("You are inspecting a photo of a car's underbody, suspension, tyres or brakes for defects.\nDefect types:\n" + lines +
            "\n\nOnly report a defect you can actually see. If the part looks healthy, report nothing.\n"
            'Answer with JSON only: {"defects": [{"label": defect type name above, "box_2d": [ymin, xmin, ymax, xmax]}, ...]} with integer box coordinates 0-1000 relative to the image; empty list if none.')
PROMPT_BOX = prompt_box()
BOX = False        # set by --boxes: the model answers with labels + boxes

def load_jsonl(p): return [json.loads(l) for l in open(p)]

def load_image(path, side, train, ret_flip=False):
    im = Image.open(path).convert("RGB"); s = side / max(im.size); flip = False
    if s < 1: im = im.resize((int(im.width * s), int(im.height * s)), Image.BICUBIC)
    if train:
        if random.random() < 0.5: im = im.transpose(Image.FLIP_LEFT_RIGHT); flip = True
        im = ImageEnhance.Brightness(im).enhance(random.uniform(0.8, 1.2)); im = ImageEnhance.Contrast(im).enhance(random.uniform(0.8, 1.2))
    return (im, flip) if ret_flip else im

class _LinearPatchProj(torch.nn.Module):
    """Conv3d with kernel == stride is a matrix multiply. The Conv3d path runs ~100x slower here (slow_conv_dilated3d fallback), so use a Linear."""
    def __init__(self, conv):
        super().__init__(); w = conv.weight.detach(); self.weight = torch.nn.Parameter(w.reshape(w.shape[0], -1), requires_grad=False)
        self.bias = None if conv.bias is None else torch.nn.Parameter(conv.bias.detach(), requires_grad=False)
    def forward(self, x): return torch.nn.functional.linear(x.reshape(x.shape[0], -1), self.weight, self.bias)

def fast_patch_embed(model):
    pe = model.model.visual.patch_embed
    if isinstance(pe.proj, torch.nn.Conv3d): pe.proj = _LinearPatchProj(pe.proj).to(pe.proj.weight.device, pe.proj.weight.dtype)
    return model

def answer(defects): return json.dumps({"defects": sorted(defects)})

def answer_boxes(boxes, flip=False):
    out = []
    for b in sorted(boxes, key=lambda b: (b["label"], b["box_2d"][0], b["box_2d"][1])):
        y0, x0, y1, x1 = b["box_2d"]
        if flip: x0, x1 = 1000 - x1, 1000 - x0
        out.append({"label": b["label"], "box_2d": [y0, x0, y1, x1]})
    return json.dumps({"defects": out})

def encode(proc, im, defects, device, boxes=None, flip=False):
    """one training example: tokens for [user: image + prompt][assistant: JSON]; loss only on the assistant JSON."""
    user = [{"role": "user", "content": [{"type": "image"}, {"type": "text", "text": PROMPT_BOX if BOX else PROMPT}]}]
    p_text = proc.apply_chat_template(user, tokenize=False, add_generation_prompt=True)
    full_text = p_text + (answer_boxes(boxes or [], flip) if BOX else answer(defects)) + "<|im_end|>\n"
    full = proc(text=[full_text], images=[im], return_tensors="pt"); pr = proc(text=[p_text], images=[im], return_tensors="pt")
    labels = full["input_ids"].clone(); labels[:, : pr["input_ids"].shape[1]] = -100
    full["labels"] = labels
    return {k: v.to(device) for k, v in full.items()}

@torch.no_grad()
def iou(a, b):
    y0, x0, y1, x1 = max(a[0], b[0]), max(a[1], b[1]), min(a[2], b[2]), min(a[3], b[3]); i = max(0, y1 - y0) * max(0, x1 - x0)
    u = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - i; return i / u if u > 0 else 0.0

def parse_boxes(s):
    try: v = json.loads(s[s.index("{"): s.rindex("}") + 1]).get("defects", [])
    except Exception: return []
    return [b for b in v if isinstance(b, dict) and b.get("label") in CLASSES and isinstance(b.get("box_2d"), list) and len(b["box_2d"]) == 4 and all(isinstance(t, (int, float)) for t in b["box_2d"])]

@torch.no_grad()
def evaluate(model, proc, rows, root, side, device, n=None):
    model.eval(); rows = rows[:n] if n else rows; tp = fp = fn = exact = 0; healthy_fa = healthy_n = 0
    for r in rows:
        im = load_image(root / r["image"], side, False)
        user = [{"role": "user", "content": [{"type": "image"}, {"type": "text", "text": PROMPT_BOX if BOX else PROMPT}]}]
        txt = proc.apply_chat_template(user, tokenize=False, add_generation_prompt=True)
        inp = {k: v.to(device) for k, v in proc(text=[txt], images=[im], return_tensors="pt").items()}
        out = model.generate(**inp, max_new_tokens=300 if BOX else 60, do_sample=False)
        s = proc.batch_decode(out[:, inp["input_ids"].shape[1]:], skip_special_tokens=True)[0]
        if BOX:     # a predicted box is correct if it overlaps a not-yet-matched ground-truth box of the same class at IoU >= 0.5
            pb = parse_boxes(s); gb = list(r.get("boxes", [])); used = set(); hit = 0
            for p_ in pb:
                best = max(((iou(p_["box_2d"], g["box_2d"]), j) for j, g in enumerate(gb) if j not in used and g["label"] == p_["label"]), default=(0, -1))
                if best[0] >= 0.5: used.add(best[1]); hit += 1
            tp += hit; fp += len(pb) - hit; fn += len(gb) - hit; exact += (len(pb) == len(gb) == hit)
            if not gb: healthy_n += 1; healthy_fa += bool(pb)
            continue
        try: pred = {d for d in json.loads(s[s.index("{"): s.rindex("}") + 1]).get("defects", []) if d in CLASSES}
        except Exception: pred = set()
        gt = set(r["defects"]); tp += len(pred & gt); fp += len(pred - gt); fn += len(gt - pred); exact += pred == gt
        if not gt: healthy_n += 1; healthy_fa += bool(pred)
    model.train(); p = tp / max(tp + fp, 1); rc = tp / max(tp + fn, 1)
    return dict(precision=round(p, 3), recall=round(rc, 3), f1=round(2 * p * rc / max(p + rc, 1e-9), 3), exact=round(exact / max(len(rows), 1), 3), healthy_false_alarm=f"{healthy_fa}/{healthy_n}")

def oversample(rows, cap=4):
    """repeat photos of rare classes so every class is seen about equally often (capped)."""
    from collections import Counter
    c = Counter(d for r in rows for d in r["defects"]); med = sorted(c.values())[len(c) // 2] if c else 1
    out = []
    for r in rows:
        k = max([math.ceil(med / c[d]) for d in r["defects"]] or [1]); out += [r] * min(max(k, 1), cap)
    return out

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bundle", default="bundle"); ap.add_argument("--base", default="nvidia/Cosmos-Reason2-2B"); ap.add_argument("--out", default="runs/run1")
    ap.add_argument("--epochs", type=int, default=3); ap.add_argument("--lr", type=float, default=1e-4); ap.add_argument("--rank", type=int, default=16)
    ap.add_argument("--accum", type=int, default=8); ap.add_argument("--side", type=int, default=896); ap.add_argument("--wandb-project", default="underbody-vlm"); ap.add_argument("--no-wandb", action="store_true")
    ap.add_argument("--multitask", action="store_true", help="joint model: each step randomly asks the presence question or the box question (rows without complete boxes: presence only); keeps the best epoch by val presence-F1 + box-F1"); ap.add_argument("--boxes", action="store_true", help="train to answer with labels + boxes (needs boxes in train.jsonl)"); ap.add_argument("--vision", action="store_true", help="also put LoRA on the vision tower (attn qkv/proj + mlp)"); ap.add_argument("--smoke", action="store_true", help="8 steps, 8 val photos: check the pipeline")
    a = ap.parse_args(); random.seed(0); torch.manual_seed(0)
    root = Path(a.bundle); out = Path(a.out); out.mkdir(parents=True, exist_ok=True); log = open(out / "log.txt", "a")
    def P(*x):
        s = " ".join(str(i) for i in x); print(s, flush=True); log.write(s + "\n"); log.flush()
    wb = None
    if not a.no_wandb and os.environ.get("WANDB_API_KEY"):
        import wandb; wb = wandb.init(project=a.wandb_project, name=out.name + ("-smoke" if a.smoke else ""), config=vars(a))
    def W(d):
        if wb is not None: wb.log(d)
    global BOX; BOX = a.boxes
    device = "cuda"; proc = AutoProcessor.from_pretrained(a.base)
    model = fast_patch_embed(AutoModelForImageTextToText.from_pretrained(a.base, dtype=torch.bfloat16).to(device))
    for p_ in model.parameters(): p_.requires_grad = False
    cfg = LoraConfig(r=a.rank, lora_alpha=2 * a.rank, lora_dropout=0.05, task_type="CAUSAL_LM",
                     target_modules=(r".*(language_model.*\.(q_proj|k_proj|v_proj|o_proj|gate_proj|up_proj|down_proj)|visual\.blocks\.\d+\.(attn\.(qkv|proj)|mlp\.linear_fc[12]))" if a.vision else r".*language_model.*\.(q_proj|k_proj|v_proj|o_proj|gate_proj|up_proj|down_proj)"))
    model = get_peft_model(model, cfg); model.print_trainable_parameters(); model.gradient_checkpointing_enable(); model.enable_input_require_grads(); model.train()
    train, val = load_jsonl(root / "train.jsonl"), load_jsonl(root / "val.jsonl")
    if a.smoke: train, val, a.epochs = train[:64], val[:8], 1
    P(f"train {len(train)} photos, val {len(val)}, base {a.base}")
    params = [p_ for p_ in model.parameters() if p_.requires_grad]; opt = torch.optim.AdamW(params, lr=a.lr, weight_decay=0.0)
    steps_per_epoch = math.ceil(len(oversample(train)) / a.accum); total = steps_per_epoch * a.epochs
    sched = get_cosine_schedule_with_warmup(opt, max(1, int(0.05 * total)), total); step = 0; t0 = time.time()
    if a.multitask: BOX = False
    m0 = evaluate(model, proc, val, root, a.side, device, 40); P("before training:", m0); best = (-1.0, 0)
    W({"epoch": 0, **{f"val/{k}": v for k, v in m0.items() if isinstance(v, float)}})
    for ep in range(a.epochs):
        rows = oversample(train); random.shuffle(rows); run = 0.0; k = 0
        for i, r in enumerate(rows):
            if a.multitask: BOX = bool(r.get("boxes_ok", True)) and random.random() < 0.5
            im_, fl_ = load_image(root / r["image"], a.side, True, True); batch = encode(proc, im_, r["defects"], device, r.get("boxes"), fl_)
            loss = model(**batch).loss / a.accum; loss.backward(); run += loss.item() * a.accum; k += 1
            if (i + 1) % a.accum == 0 or i == len(rows) - 1:
                gn = torch.nn.utils.clip_grad_norm_(params, 1.0); opt.step(); sched.step(); opt.zero_grad(); step += 1
                W({"train/loss": run / k, "train/lr": sched.get_last_lr()[0], "train/grad_norm": float(gn), "train/epoch": ep + (i + 1) / len(rows), "step": step})
                if step % 10 == 0 or a.smoke: P(f"epoch {ep + 1} step {step}/{total} loss {run / k:.4f} lr {sched.get_last_lr()[0]:.2e} {time.time() - t0:.0f}s"); run = 0.0; k = 0
            if a.smoke and step >= 8: break
        if a.multitask:
            BOX = False; mp = evaluate(model, proc, val, root, a.side, device); BOX = True; mb = evaluate(model, proc, [r for r in val if r.get("boxes_ok", True)], root, a.side, device); BOX = False
            P(f"epoch {ep + 1} val presence:", mp, "| val boxes:", mb); sc = mp["f1"] + mb["f1"]
            W({"epoch": ep + 1, **{f"val/presence_{k}": v for k, v in mp.items() if isinstance(v, float)}, **{f"val/box_{k}": v for k, v in mb.items() if isinstance(v, float)}, "val/score": sc})
            model.save_pretrained(out / "adapter")
            if sc > best[0]: best = (sc, ep + 1); model.save_pretrained(out / "adapter_best"); P(f"  new best epoch {ep + 1} (score {sc:.3f})")
            continue
        mv = evaluate(model, proc, val, root, a.side, device); P(f"epoch {ep + 1} val:", mv); model.save_pretrained(out / "adapter")
        W({"epoch": ep + 1, **{f"val/{k}": v for k, v in mv.items() if isinstance(v, float)}, "val/healthy_false_alarm_rate": int(mv["healthy_false_alarm"].split("/")[0]) / max(int(mv["healthy_false_alarm"].split("/")[1]), 1)})
    if a.multitask:
        from peft import set_peft_model_state_dict; from safetensors.torch import load_file
        set_peft_model_state_dict(model, load_file(str(out / "adapter_best" / "adapter_model.safetensors"))); P("loaded best adapter, epoch", best[1])
        sub = random.Random(0).sample(train, min(40, len(train))); BOX = False; P("TRAIN-SET presence (40):", evaluate(model, proc, sub, root, a.side, device)); BOX = True; P("TRAIN-SET boxes (40):", evaluate(model, proc, [r for r in sub if r.get("boxes_ok", True)], root, a.side, device)); BOX = False
    else:
        mt = evaluate(model, proc, random.Random(0).sample(train, min(80, len(train))), root, a.side, device); P("TRAIN-SET (80 photos):", mt)
    merged = model.merge_and_unload(); merged.save_pretrained(out / "merged"); proc.save_pretrained(out / "merged")
    from safetensors import safe_open; from safetensors.torch import save_file       # patch-embed was swapped to a 2-D Linear: store it as the original 5-D conv weight so the model reloads
    for f in (out / "merged").glob("*.safetensors"):
        with safe_open(str(f), "pt") as sf: t = {k: sf.get_tensor(k) for k in sf.keys()}
        ks = [k for k in t if "patch_embed.proj.weight" in k and t[k].dim() == 2]
        if ks:
            for k in ks: t[k] = t[k].reshape(-1, 3, 2, 16, 16).contiguous()
            save_file(t, str(f), metadata={"format": "pt"})
    P("saved", out)
    if wb is not None: wb.finish()

if __name__ == "__main__": main()
