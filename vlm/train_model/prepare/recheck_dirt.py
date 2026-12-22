"""Re-check rust/grease/oil_leak training labels with a strict question: real defect or just ordinary dirt/mud/dust? Output: data/dirt_check.jsonl, prints per-source counts."""
import json, sys, collections
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
HERE = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(HERE.parent)); import gemini_client as g
CHK = {"rust": "real corrosion: orange/brown flaking, pitting or scale on bare metal", "grease": "thick dark grease smear or build-up", "oil_leak": "wet dark oil film, drips or streaks"}
def q(cls): return (f'This photo is labelled "{cls}" ({CHK[cls]}). Ordinary dirt, mud, dust, road grime and light staining are NOT this defect. '
                    'Return JSON only: {"verdict": "real" | "dirt_only" | "unclear", "why": max 12 words}')
def job(a):
    r, cls = a
    try:
        x = g.ask("gemini-3.1-pro-preview", q(cls), r["path"]); v = json.loads(x["text"]); v = v[0] if isinstance(v, list) else v
    except Exception as e: v = {"verdict": "error", "why": str(e)[:60]}
    return dict(path=r["path"], source=r["source"], cls=cls, **v)
rs = [json.loads(l) for l in open(HERE / "work" / "base" / "labels.jsonl")]
jobs = [(r, c) for r in rs if r["usable"] for c in r["defects"] if c in CHK]; print(len(jobs), "checks", flush=True)
with ThreadPoolExecutor(8) as ex: out = list(ex.map(job, jobs))
(HERE / "work" / "base" / "dirt_check.jsonl").write_text("".join(json.dumps(o) + "\n" for o in out))
c = collections.Counter((o["cls"], o["source"], o["verdict"]) for o in out)
for k, v in sorted(c.items()): print(k, v)
