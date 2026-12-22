"""Turn the real defect close-ups in data_input/<folder>/texture/ into texture sets the Isaac scene can read.
For each photo: crop the middle (drops stock-site banners and corners), resize to 1024 and write
Real_<kind>_<NN>/Real_<kind>_<NN>_1K-JPG_{Color,Roughness,NormalGL}.jpg into <OUT>/textures (same layout as the ambientCG sets).
Roughness and the normal map are derived from the photo's brightness (no real maps exist). Runs on the host: needs numpy and Pillow.
  python sim/dataset/textures_real.py [data_input_dir] [textures_dir]"""
import sys, os
from pathlib import Path
import numpy as np
from PIL import Image, ImageFilter

SRC = {"rust": "rust", "tyre_worn": "worn_tyre", "tyre_cut": "tyre_cut_crack", "tyre_bulge": "tyre_bulge", "rotor_worn": "worn_rotor_brake"}
ROUGH = {"rust": 0.75, "tyre_worn": 0.9, "tyre_cut": 0.9, "tyre_bulge": 0.9, "rotor_worn": 0.5}
NORMAL_STRENGTH = {"rust": 3.0, "tyre_worn": 1.5, "tyre_cut": 3.0, "tyre_bulge": 1.5, "rotor_worn": 2.0}


def tile(img, margin=0.15, size=1024):
    w, h = img.size; img = img.crop((int(w * margin), int(h * margin), int(w * (1 - margin)), int(h * (1 - margin)))); w, h = img.size
    s = min(w, h); l, t = (w - s) // 2, (h - s) // 2; return img.crop((l, t, l + s, t + s)).resize((size, size), Image.LANCZOS)       # no mirroring: it shows as a kaleidoscope on big surfaces; the tile is large enough that a defect sees one copy


def main(inp, out):
    inp, out = Path(inp), Path(out); made = {}
    for kind, folder in SRC.items():
        files = sorted(p for p in (inp / folder / "texture").glob("*") if p.suffix.lower() in (".jpg", ".jpeg", ".png", ".webp"))
        for i, p in enumerate(files):
            name = f"Real_{kind}_{i:02d}"; d = out / name; d.mkdir(parents=True, exist_ok=True)
            col = tile(Image.open(p).convert("RGB")); lum = np.asarray(col.convert("L"), dtype=np.float32) / 255.0
            hgt = np.asarray(col.convert("L").filter(ImageFilter.GaussianBlur(1.2)), dtype=np.float32) / 255.0
            dx = np.roll(hgt, -1, 1) - np.roll(hgt, 1, 1); dy = np.roll(hgt, -1, 0) - np.roll(hgt, 1, 0); k = NORMAL_STRENGTH[kind] * 8
            n = np.stack([-dx * k, -dy * k, np.ones_like(dx)], -1); n /= np.linalg.norm(n, axis=-1, keepdims=True)
            rough = np.clip(ROUGH[kind] + (0.5 - lum) * 0.25, 0.2, 1.0)
            col.save(d / f"{name}_1K-JPG_Color.jpg", quality=92)
            Image.fromarray(((n * 0.5 + 0.5) * 255).astype(np.uint8)).save(d / f"{name}_1K-JPG_NormalGL.jpg", quality=92)
            Image.fromarray((rough * 255).astype(np.uint8)).convert("RGB").save(d / f"{name}_1K-JPG_Roughness.jpg", quality=92)
        made[kind] = len(files)
    print("texture sets written:", made, "->", out)


if __name__ == "__main__":
    home = Path.home() / "under_chassis_inspection_robot"
    main(sys.argv[1] if len(sys.argv) > 1 else home / "data_input", sys.argv[2] if len(sys.argv) > 2 else home / "isaac_out" / "textures")
