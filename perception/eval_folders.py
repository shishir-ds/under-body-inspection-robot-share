"""Score the detector on real photos sorted into folders: data_input/<folder>/context/*.
A photo counts as a hit when the detector finds the folder's defect type at score > score_thresh.
The folder name is only a weak label (a photo may show other things, and not every web photo truly shows the defect)."""
import csv, json
from pathlib import Path
import torch
from PIL import Image
from common import load_cfg, build_model, letterbox, to_tensor, predict, DEFECTS

FOLDER = {"rust": ["rust"], "oil_leak": ["oil_leak"], "grease": ["grease"], "worn_tyre": ["tyre_worn"], "tyre_cut_crack": ["tyre_cut"],
          "tyre_bulge": ["tyre_bulge"], "strut_shock_leak": ["strut_leak"], "bent_strut_arm": ["arm_bent", "strut_bent"],
          "broken_spring": ["spring_broken"], "worn_rotor_brake": ["rotor_worn"]}
cfg = load_cfg(); work = Path(cfg["work_dir"]); real = Path(cfg["real_dir"]); th = cfg["score_thresh"]
model, proc = build_model(cfg, str(work / "best")); model.cuda().eval(); H, W = cfg["image_hw"]
rows = []
for folder, want in FOLDER.items():
    for p in sorted((real / folder / "context").glob("*")):
        if p.suffix.lower() not in (".jpg", ".jpeg", ".png", ".webp"): continue
        arr, _ = letterbox(Image.open(p).convert("RGB"), cfg["image_hw"])
        with torch.no_grad(), torch.autocast("cuda", dtype=torch.bfloat16, enabled=cfg["bf16"]):
            sc, lab, _ = predict(model, to_tensor(arr, proc)[None].cuda())
        sc, lab = sc[0].float().cpu(), lab[0].cpu(); found = {}
        for s, l in zip(sc, lab):
            if s > th: found[DEFECTS[int(l)]] = max(found.get(DEFECTS[int(l)], 0), float(s))
        rows.append({"folder": folder, "file": p.name, "hit": any(w in found for w in want), "n_types": len(found), "found": json.dumps(found)})
with open(work / "real_folders.csv", "w", newline="") as f:
    w = csv.DictWriter(f, rows[0].keys()); w.writeheader(); w.writerows(rows)
print(f"{'folder':18s} photos  hit  any-alarm  (score > {th})")
for folder in FOLDER:
    r = [x for x in rows if x["folder"] == folder]
    print(f"{folder:18s} {len(r):5d} {sum(x['hit'] for x in r):4d}  {sum(x['n_types'] > 0 for x in r):5d}")
print(f"TOTAL {len(rows)} photos, hit {sum(x['hit'] for x in rows)}, any alarm {sum(x['n_types'] > 0 for x in rows)}")
