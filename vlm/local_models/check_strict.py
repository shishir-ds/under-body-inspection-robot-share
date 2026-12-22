"""Dedupe (dHash) the Gemini-kept Bing photos, then re-check them and the hand-downloaded photos with a strict Gemini Pro question.
Output: data/strict_check.jsonl (set, class, file, dup, verdict...), printed summary per set/class. Run: python check_strict.py"""
import json, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from PIL import Image
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gemini_client import ask
from prompts import CLASSES
D = Path(__file__).parent / "data"
TARGET = {"bent_strut_arm": ["arm_bent"], "strut_bent": ["strut_bent"], "strut_shock_leak": ["strut_leak"], "grease": ["grease"], "broken_spring": ["spring_broken"],
          "arm_bent": ["arm_bent"], "strut_leak": ["strut_leak"], "spring_broken": ["spring_broken"], "oil_leak": ["oil_leak"], "_unsure": ["strut_leak", "strut_bent"]}
def dh(p):
    im = Image.open(p).convert("L").resize((9, 8)); px = list(im.getdata()); return sum((px[r * 9 + c] > px[r * 9 + c + 1]) << (r * 8 + c) for r in range(8) for c in range(8))
def prompt(ks):
    t = " OR ".join(f"{k}: {CLASSES[k]}" for k in ks)
    return (f"Be strict. Target defect: {t}.\nReturn JSON only: {{\"real_photo\": true/false (a real photograph of a real car part, not a drawing, render, catalogue shot, diagram or collage), "
            "\"defect_clear\": true/false (the defect itself is clearly visible - an intact, healthy, new or merely dirty part is false), \"keep\": true only if both, \"why\": max 12 words}")
def job(a):
    st, cls, p = a
    try:
        r = ask("gemini-3.1-pro-preview", prompt(TARGET[cls]), str(p)); v = json.loads(r["text"]); v = v[0] if isinstance(v, list) else v
    except Exception as e: v = {"keep": None, "why": "error " + str(e)[:50]}
    return dict(set=st, cls=cls, file=str(p), **v)
items = []; seen = []
for st, root in (("manual", D / "manual"), ("bing", D / "filtered_bing")):
    for c in sorted(root.iterdir()):
        for p in sorted(c.glob("*.jpg")):
            h = dh(p)
            if any(bin(h ^ x).count("1") <= 4 for x in seen): continue
            seen.append(h); items.append((st, c.name, p))
print(len(items), "unique photos to check (after dedupe)", flush=True)
with ThreadPoolExecutor(8) as ex: out = list(ex.map(job, items))
(D / "strict_check.jsonl").write_text("".join(json.dumps(o) + "\n" for o in out))
import collections; c = collections.Counter((o["set"], o["cls"], o.get("keep")) for o in out)
for k in sorted(c, key=str): print(k, c[k])
