"""Draw boxes with Gemini Pro on every training/val photo (data_v4/{train,val}.jsonl). A box is kept only if its class is one of the photo's confirmed labels (presence labels).
Output: data_v4/boxes.jsonl (image, defects, boxes=[{label, box_2d [ymin,xmin,ymax,xmax] 0-1000, confidence}], missing = labels with no box), report. Cached/resumable.
Run: python label_boxes.py [--workers 8]"""
import argparse, json, sys, collections
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
HERE = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(HERE.parent))
from gemini_client import ask
from prompts import build_prompt, CLASSES

OUT = HERE / "work" / "extra" / "boxes.jsonl"
def job(r):
    try:
        x = ask("gemini-3.1-pro-preview", build_prompt(), r["image"]); v = json.loads(x["text"]); v = v.get("defects", v) if isinstance(v, dict) else v
        bs = [b for b in v if isinstance(b, dict) and b.get("label") in r["defects"] and isinstance(b.get("box_2d"), list) and len(b["box_2d"]) == 4]
        return dict(image=r["image"], defects=r["defects"], source=r.get("source"), boxes=[dict(label=b["label"], box_2d=[int(t) for t in b["box_2d"]], confidence=b.get("confidence")) for b in bs],
                    missing=[d for d in r["defects"] if d not in {b["label"] for b in bs}])
    except Exception as e: return dict(image=r["image"], error=str(e)[:80])
def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--workers", type=int, default=8); a = ap.parse_args()
    rows = [json.loads(l) for n in ("train", "val") for l in open(HERE / "work" / "extra" / f"{n}.jsonl")]; rows = [r for r in rows if r["defects"]]
    done = {json.loads(l)["image"] for l in open(OUT)} if OUT.exists() else set(); todo = [r for r in rows if r["image"] not in done]; print(len(todo), "photos to box", flush=True)
    with open(OUT, "a") as f, ThreadPoolExecutor(a.workers) as ex:
        for i, r in enumerate(ex.map(job, todo)):
            if "error" not in r: f.write(json.dumps(r) + "\n"); f.flush()
            if i % 50 == 49: print(i + 1, "/", len(todo), flush=True)
    rs = [json.loads(l) for l in open(OUT)]; c = collections.Counter(); m = collections.Counter()
    for r in rs:
        for b in r["boxes"]: c[b["label"]] += 1
        for d in r["missing"]: m[d] += 1
    print("photos", len(rs), "| boxes per class", dict(c), "| labelled-but-no-box", dict(m))
if __name__ == "__main__": main()
