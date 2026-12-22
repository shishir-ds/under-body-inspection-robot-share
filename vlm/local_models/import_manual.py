"""Copy the photos the user downloaded by hand (~/Downloads, after 11:30 on 2026-11-24) into data/manual/<class>/ as jpg. Class comes from the filename (user's own naming). Unclear names go to data/manual/_unsure/."""
import re, shutil, subprocess
from pathlib import Path
from PIL import Image
OUT = Path(__file__).parent / "data" / "manual"; SRC = Path.home() / "Downloads"
RULES = [(r"oil_leak(_\d)?\.", "oil_leak"), (r"leaking|oil_leak_strut", "strut_leak"), (r"bent_shock|bent_stru", "strut_bent"), (r"arm_bent|bent_wishbone|bent_control|wishbone_arm|bent_suspension|fractured_control", "arm_bent"),
         (r"broken_|coil_spring", "spring_broken")]
files = subprocess.run(["find", str(SRC), "-maxdepth", "1", "-type", "f", "-newermt", "2026-11-24 11:30"], capture_output=True, text=True).stdout.split("\n")
n = {}
for f in sorted(x for x in files if x):
    p = Path(f)
    if p.suffix.lower() not in {".jpg", ".jpeg", ".png", ".webp"}: print("skip", p.name); continue
    cls = next((c for r, c in RULES if re.search(r, p.name, re.I)), "_unsure"); d = OUT / cls; d.mkdir(parents=True, exist_ok=True)
    try: Image.open(p).convert("RGB").save(d / (re.sub(r"[^A-Za-z0-9_]+", "_", p.stem) + ".jpg"), quality=95); n[cls] = n.get(cls, 0) + 1
    except Exception as e: print("fail", p.name, e)
print(n)
