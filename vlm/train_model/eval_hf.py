"""Evaluate a model in Hugging Face (the same pipeline used for training) on the 120 benchmark photos, writing results in bench.py's format.
Purpose: tell apart "the fine-tune is bad" from "the GGUF / llama.cpp serving changed the behaviour".
Run on the GPU VM:  python eval_hf.py --bundle evalbundle --model runs/cosmos2b_v1/merged --label hf_cosmos2b_v1 --out results
Then copy results/<label>/ into vlm/local_models/results/ and run `python bench.py score`."""
import argparse, json, re, sys, time
from pathlib import Path
import torch
sys.path.insert(0, str(Path(__file__).resolve().parent)); sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import train_lora as T
from prompts import CLASSES
from transformers import AutoModelForImageTextToText, AutoProcessor

def parse(txt):
    try: d = json.loads(txt)
    except Exception:
        m = re.search(r"\{.*\}", txt, re.S)
        try: d = json.loads(m.group(0)) if m else {}
        except Exception: d = {"defects": re.findall(r'"([a-z_]+)"', txt)}      # truncated / malformed JSON: take any quoted class names
    v = d.get("defects", []) if isinstance(d, dict) else d
    v = [x.get("label") if isinstance(x, dict) else x for x in v]      # box answers: list of {label, box_2d}
    return sorted({x for x in v if isinstance(x, str) and x in CLASSES})

def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--bundle", default="evalbundle"); ap.add_argument("--model", required=True); ap.add_argument("--label", required=True)
    ap.add_argument("--out", default="results"); ap.add_argument("--side", type=int, default=896); ap.add_argument("--boxes", action="store_true", help="ask for labels + boxes (box-trained model); presence is read from the labels"); a = ap.parse_args()
    root = Path(a.bundle); meta = json.load(open(root / "meta.json")); out = Path(a.out) / a.label; out.mkdir(parents=True, exist_ok=True)
    proc = AutoProcessor.from_pretrained(a.model)
    model = T.fast_patch_embed(AutoModelForImageTextToText.from_pretrained(a.model, dtype=torch.bfloat16).to("cuda")).eval()
    for i, m in enumerate(meta):
        f = out / (m["id"].replace("/", "__") + ".json")
        if f.exists(): continue
        t = time.time(); err = ""; txt = ""
        try:
            im = T.load_image(root / m["image"], a.side, False)
            user = [{"role": "user", "content": [{"type": "image"}, {"type": "text", "text": T.PROMPT_BOX if a.boxes else T.PROMPT}]}]
            prompt = proc.apply_chat_template(user, tokenize=False, add_generation_prompt=True)
            inp = {k: v.to("cuda") for k, v in proc(text=[prompt], images=[im], return_tensors="pt").items()}
            with torch.no_grad(): o = model.generate(**inp, max_new_tokens=300 if a.boxes else 60, do_sample=False)
            txt = proc.batch_decode(o[:, inp["input_ids"].shape[1]:], skip_special_tokens=True)[0]
        except Exception as e: err = str(e)[:200]
        f.write_text(json.dumps(dict(id=m["id"], raw=txt, pred=parse(txt) if txt else [], sec=round(time.time() - t, 2), error=err)))
        if i % 20 == 19: print(a.label, i + 1, "/", len(meta), flush=True)
    print("EVAL_DONE", a.label, flush=True)

if __name__ == "__main__": main()
