"""Pack a dataset folder into one self-contained bundle (images copied, relative paths) for the GPU machine.
Usage: python prepare/pack_bundle.py joint      reads work/joint/{train,val}.jsonl, writes work/bundle_joint/ and work/bundle_joint.tar.gz (inside the tar the folder is called "bundle")
       python prepare/pack_bundle.py base       the older presence-only set (work/base)"""
import json, shutil, sys, tarfile
from pathlib import Path
W = Path(__file__).resolve().parents[1] / "work"

def main():
    name = sys.argv[1] if len(sys.argv) > 1 else "joint"; B = W / f"bundle_{name}"
    if B.exists(): shutil.rmtree(B)
    (B / "images").mkdir(parents=True); n = 0
    for part in ("train", "val"):
        rows = []
        for l in open(W / name / f"{part}.jsonl"):
            r = json.loads(l); src = Path(r["image"]); dst = f"images/{n:05d}{src.suffix.lower()}"; n += 1
            shutil.copy(src, B / dst); rows.append(dict(r, image=dst))
        with open(B / f"{part}.jsonl", "w") as f:
            for r in rows: f.write(json.dumps(r) + "\n")
        print(part, len(rows))
    tgz = W / f"bundle_{name}.tar.gz"
    with tarfile.open(tgz, "w:gz") as t: t.add(B, arcname="bundle")
    shutil.rmtree(B); print(tgz.name, round(tgz.stat().st_size / 1e6), "MB")

if __name__ == "__main__": main()
