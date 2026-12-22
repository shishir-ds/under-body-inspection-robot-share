"""Build an evaluation bundle (images + meta.json, same format as evalbundle) for BENCH=bench2. Run: BENCH=bench2 python prepare/make_evalbundle.py -> evalbundle2.tar.gz"""
import json, shutil, sys, tarfile
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "local_models")); import bench
B = Path(__file__).resolve().parents[1] / "work" / "evalbundle2"; shutil.rmtree(B, ignore_errors=True); (B / "images").mkdir(parents=True); meta = []
for i, it in enumerate(bench.testset(10, 20)):
    dst = f"images/{i:03d}{it['path'].suffix.lower()}"; shutil.copy(it["path"], B / dst); meta.append(dict(id=it["id"], image=dst))
(B / "meta.json").write_text(json.dumps(meta)); print(len(meta), "photos")
with tarfile.open(B.parent / "evalbundle2.tar.gz", "w:gz") as t: t.add(B, arcname="evalbundle2")
