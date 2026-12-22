"""Ask a Gemini model to find defects in each real photo (no training). Results are cached one JSON per photo.
  python vlm/run_zero_shot.py --set real_test [--model gemini-3.1-pro-preview] [--limit 3]
Output: ~/under_chassis_inspection_robot/isaac_out/vlm_runs/<model>__<set>/<photo>.json  (outside git)."""
import argparse, json, sys, time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
sys.path.insert(0, str(Path(__file__).parent))
import gemini_client as G, sets as S, prompts as P
ap = argparse.ArgumentParser(); ap.add_argument("--set", required=True); ap.add_argument("--model", default="gemini-3.1-pro-preview"); ap.add_argument("--limit", type=int, default=0); ap.add_argument("--workers", type=int, default=4)
a = ap.parse_args()
out = S.R / "isaac_out" / "vlm_runs" / f"{a.model}__{a.set}"; out.mkdir(parents=True, exist_ok=True); items = S.load(a.set)[: a.limit or None]; prompt = P.build_prompt()
def one(it):
    f = out / f"{it['name']}.json"
    if f.exists() and "error" not in json.load(open(f)): return it["name"], "cached"
    t = time.time(); r = G.ask(a.model, prompt, it["path"]); r["seconds"] = round(time.time() - t, 1); json.dump(r, open(f, "w"), indent=1); return it["name"], r.get("error", "ok")
with ThreadPoolExecutor(a.workers) as ex:
    res = list(ex.map(one, items))
bad = [n for n, s in res if s not in ("ok", "cached")]
print(f"{a.model} on {a.set}: {len(items)} photos, {len(items) - len(bad)} ok, {len(bad)} failed {bad[:5]} -> {out}")
tok = [json.load(open(out / f"{it['name']}.json")) for it in items if (out / f"{it['name']}.json").exists()]
print("tokens in/out:", sum(t.get("tokens_in") or 0 for t in tok), sum(t.get("tokens_out") or 0 for t in tok))
