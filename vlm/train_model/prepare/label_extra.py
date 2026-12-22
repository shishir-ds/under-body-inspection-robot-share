"""Label data/train_extra photos (Bing + hand-downloaded, from check_strict) with Gemini Pro like build_dataset.py, then build data_v4 = v1 train (minus dirt-only grease) + extras. Val unchanged.
Run: python label_extra.py"""
import json, sys, collections
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
HERE = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(Path(__file__).parent)); sys.path.insert(0, str(HERE.parent / "local_models"))
import build_dataset as B
EX = HERE.parent / "local_models" / "data" / "train_extra"; OUT = HERE / "work" / "extra"; OUT.mkdir(exist_ok=True)
items = [dict(path=str(p.resolve()), source="extra", hint=[c.name]) for c in sorted(EX.iterdir()) if c.is_dir() for p in sorted(c.glob("*.jpg"))]; print(len(items), "extra photos", flush=True)
with ThreadPoolExecutor(8) as ex: res = list(ex.map(B.label, [(it, "gemini-3.1-pro-preview") for it in items]))
rows = []
for it, v, err in res:
    if v and v.get("usable") and v.get("defects"): rows.append(dict(image=it["path"], defects=[d for d in v["defects"] if d in B.CLASSES], source="extra"))
    else: print("dropped", Path(it["path"]).name, err or (v or {}).get("why"))
(OUT / "extra_labels.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
bad = {r["path"] for r in map(json.loads, open(HERE / "work" / "base" / "dirt_check.jsonl")) if r["verdict"] == "dirt_only"}
train = [r for r in map(json.loads, open(HERE / "work" / "base" / "train.jsonl")) if r["image"] not in bad] + rows
(OUT / "train.jsonl").write_text("".join(json.dumps(r) + "\n" for r in train)); (OUT / "val.jsonl").write_text(open(HERE / "work" / "base" / "val.jsonl").read())
print("extras kept", len(rows), "of", len(items), "| train total", len(train)); print(dict(collections.Counter(d for r in rows for d in r["defects"])))
