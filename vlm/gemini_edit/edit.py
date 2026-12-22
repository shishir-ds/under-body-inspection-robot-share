"""Reference-based defect editing with Gemini image editing (gemini-2.5-flash-image on Vertex).
For each rare class: base scene = a healthy, realistic Cosmos 'neutral' render; references = 2 real photos of the defect (bucket photos Gemini confirmed).
Prompt: add that defect to the base scene, keep everything else identical. Then Gemini Pro checks the result: is the defect visible, is it realistic, where is it (box).
Output: out/<class>__<n>.jpg, out/verdicts.jsonl, out/sheet_<class>.jpg (refs | base | result with box). Run: python edit.py [--per-class 3]"""
import argparse, base64, io, json, random, sys
from pathlib import Path
import requests
from PIL import Image, ImageDraw

HERE = Path(__file__).parent; VLM = HERE.parent; sys.path.insert(0, str(VLM))
import gemini_client as g
from prompts import CLASSES

OUT = HERE / "out"; EDIT_MODEL, JUDGE_MODEL = "gemini-2.5-flash-image", "gemini-3.1-pro-preview"
BASES = sorted((VLM / "cosmos_data" / "existing").glob("v[45]_*_neutral__*.jpg"))
LABELS = VLM / "train_model" / "data" / "labels.jsonl"
SPEC = {   # class -> (what to add, where)
    "spring_broken": "a coil spring with one turn clearly fractured and broken, with a jagged rusty fracture surface and a gap between the broken ends",
    "arm_bent": "a suspension control arm that is clearly bent and bowed, visibly deformed out of its straight shape",
    "strut_leak": "a shock absorber with oil leaking, wet dark oil film and streaks running down its body",
    "grease": "thick, dark, dirty grease smeared and built up on a joint or arm",
}

def healthy_bases():
    done = {json.loads(l)["file"]: json.loads(l) for l in open(VLM / "cosmos_data" / "out" / "labels.jsonl")}
    return [p for p in BASES if p.name in done and not done[p.name]["boxes"]]

def refs(cls, n=2):
    rs = [json.loads(l) for l in open(LABELS)]
    rs = [r for r in rs if r["source"] == "bucket" and r["usable"] and cls in r["defects"] and "context" in r["path"]]
    random.Random(1).shuffle(rs); return [r["path"] for r in rs[:n]]

def edit(base, ref_paths, cls):
    parts = [{"inline_data": {"mime_type": "image/jpeg", "data": g.jpeg_b64(base, 1024)}}] + [{"inline_data": {"mime_type": "image/jpeg", "data": g.jpeg_b64(p, 768)}} for p in ref_paths]
    parts.append({"text": f"The FIRST image is a clean, healthy car underbody photo. The other images are REAL photos of this defect: {SPEC[cls]}.\n"
                  f"Edit the FIRST image so that it realistically shows {SPEC[cls]}, on the matching part of the car, looking like the real examples (same material, wear, lighting and dirt). "
                  "Keep the camera view, the lighting, and everything else in the first image unchanged. Do not add text or arrows. Output only the edited photo."})
    url = f"https://aiplatform.googleapis.com/v1/projects/{g.PROJECT}/locations/global/publishers/google/models/{EDIT_MODEL}:generateContent"
    r = requests.post(url, headers={"Authorization": f"Bearer {g._token()}"}, json={"contents": [{"role": "user", "parts": parts}], "generationConfig": {"responseModalities": ["IMAGE", "TEXT"]}}, timeout=240)
    if r.status_code != 200: return None, f"HTTP {r.status_code}"
    for p in r.json()["candidates"][0]["content"]["parts"]:
        d = p.get("inlineData") or p.get("inline_data")
        if d: return Image.open(io.BytesIO(base64.b64decode(d["data"]))).convert("RGB"), ""
    return None, "no image returned"

def judge(path, cls):
    q = (f'Look at this car underbody photo. Target defect: "{cls}" = {CLASSES[cls]}.\nReturn JSON only: {{"defect_visible": true/false, "realistic": 1-5 (5 = indistinguishable from a real photo; 1 = obviously fake or '
         f'cartoonish), "box_2d": [ymin, xmin, ymax, xmax] 0-1000 around the defect or null, "why": max 14 words}}')
    r = g.ask(JUDGE_MODEL, q, str(path))
    try:
        v = json.loads(r["text"]); return v[0] if isinstance(v, list) else v
    except Exception: return {"defect_visible": None, "realistic": None, "box_2d": None, "why": r.get("error", "bad json")}

def sheet(cls, rows, W=330):
    cells = []
    for r in rows:
        ims = [Image.open(p).convert("RGB") for p in r["refs"]] + [Image.open(r["base"]).convert("RGB"), Image.open(r["result"]).convert("RGB")]; tags = ["ref", "ref", "clean base", "EDITED"]
        row = []
        for im, t in zip(ims, tags):
            im = im.resize((W, int(im.height * W / im.width))); d = ImageDraw.Draw(im); d.rectangle([0, 0, W, 14], fill=(0, 0, 0)); d.text((3, 1), t, fill=(120, 255, 120))
            if t == "EDITED" and r["verdict"].get("box_2d"):
                y0, x0, y1, x1 = [v / 1000 for v in r["verdict"]["box_2d"]]; d.rectangle([x0 * W, y0 * im.height, x1 * W, y1 * im.height], outline=(255, 40, 40), width=3)
            if t == "EDITED": d.rectangle([0, im.height - 16, W, im.height], fill=(0, 0, 0)); d.text((3, im.height - 14), f'visible={r["verdict"].get("defect_visible")} realistic={r["verdict"].get("realistic")}', fill=(255, 255, 0))
            row.append(im)
        cells.append(row)
    H = max(i.height for row in cells for i in row); sh = Image.new("RGB", (W * 4, H * len(cells)), "white")
    for y, row in enumerate(cells):
        for x, im in enumerate(row): sh.paste(im, (x * W, y * H))
    sh.save(OUT / f"sheet_{cls}.jpg", quality=88)

def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--per-class", type=int, default=3); a = ap.parse_args(); OUT.mkdir(exist_ok=True)
    bases = healthy_bases(); print(len(bases), "healthy base scenes"); random.Random(5).shuffle(bases); log = open(OUT / "verdicts.jsonl", "a")
    for cls in SPEC:
        rp = refs(cls); rows = []
        for i, base in enumerate(bases[: a.per_class]):
            im, err = edit(base, rp, cls)
            if im is None: print(cls, i, "failed:", err); continue
            out = OUT / f"{cls}__{i}.jpg"; im.save(out, quality=92); v = judge(out, cls)
            rec = dict(cls=cls, base=str(base), refs=rp, result=str(out), verdict=v); rows.append(rec); log.write(json.dumps(rec) + "\n"); log.flush()
            print(cls, i, "visible", v.get("defect_visible"), "realistic", v.get("realistic"), "|", v.get("why"), flush=True)
        if rows: sheet(cls, rows)

if __name__ == "__main__": main()
