"""work/joint for the joint (presence + boxes) model. Every photo of work/extra is kept for the presence question; boxes_ok = every labelled class got a Gemini box (then the photo is also used for the box question).
Output: work/joint/{train,val}.jsonl rows: image, defects, boxes, boxes_ok. Run: python prepare/build_joint.py"""
import json, collections
from pathlib import Path
HERE = Path(__file__).resolve().parents[1]; D = HERE / "work" / "extra"; O = HERE / "work" / "joint"; O.mkdir(exist_ok=True)
rd = lambda p: [json.loads(l) for l in open(p)]
boxed = {r["image"]: r for r in rd(D / "boxes.jsonl")}
for name in ("train", "val"):
    rows = []
    for r in rd(D / f"{name}.jsonl"):
        if not r["defects"]: rows.append(dict(image=r["image"], defects=[], boxes=[], boxes_ok=True, source=r.get("source"))); continue
        b = boxed.get(r["image"]); ok = bool(b and b["boxes"] and not b["missing"])
        rows.append(dict(image=r["image"], defects=r["defects"], boxes=b["boxes"] if ok else [], boxes_ok=ok, source=r.get("source")))
    (O / f"{name}.jsonl").write_text("".join(json.dumps(x) + "\n" for x in rows))
    print(name, len(rows), "| with boxes", sum(x["boxes_ok"] and bool(x["boxes"]) for x in rows), "| presence only", sum(not x["boxes_ok"] for x in rows), "| healthy", sum(not x["defects"] for x in rows))
