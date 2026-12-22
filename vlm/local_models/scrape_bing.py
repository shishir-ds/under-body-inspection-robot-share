"""Bing image search crawl for the five weak classes. NO licence information: photos go to data/bing/ (git-ignored), for benchmark/experiments only, not for a product model until licensing is cleared.
Output: data/bing/<folder>/<qidx>_<n>.jpg (converted to jpg), data/bing/manifest.csv (class, file, query). Needs icrawler (see bingvenv). Run: python scrape_bing.py [--per-query 60]"""
import argparse, csv, shutil, tempfile
from pathlib import Path
from icrawler.builtin import BingImageCrawler
from PIL import Image
OUT = Path(__file__).parent / "data" / "bing"
Q = {   # folder names as used by filter_with_gemini.py
 "bent_strut_arm": ["bent lower control arm on car", "bent wishbone suspension under car", "damaged control arm vs straight", "bent suspension arm curb damage", "car undercarriage bent control arm", "bent control arm after accident photo", "bent trailing arm car", "bent tie rod car"],
 "strut_bent": ["bent shock absorber car", "bent strut after accident", "bent damper rod shock", "kinked shock absorber", "bent macpherson strut photo", "bent strut tube damaged car suspension"],
 "strut_shock_leak": ["leaking shock absorber oil", "shock absorber oil leak car", "leaking strut oil on spring", "blown shock absorber leaking", "oily leaking strut rear shock", "strut leaking fluid under car", "failed shock absorber oil wet"],
 "grease": ["grease on CV joint boot torn", "torn CV boot grease splattered", "grease leaking from ball joint", "greasy tie rod end car", "dirty grease suspension arm", "grease flung from CV boot under car", "grease on wheel hub car underside"],
 "broken_spring": ["broken coil spring car", "snapped coil spring suspension", "broken coil spring on vehicle photo", "fractured coil spring", "broken rear coil spring", "broken leaf spring truck", "coil spring broken in half car"],
}
def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--per-query", type=int, default=60); a = ap.parse_args(); OUT.mkdir(parents=True, exist_ok=True)
    mf = OUT / "manifest.csv"; new = not mf.exists()
    with open(mf, "a", newline="") as f:
        w = csv.writer(f)
        if new: w.writerow(["class", "file", "query"])
        for cls, qs in Q.items():
            (OUT / cls).mkdir(exist_ok=True)
            for qi, q in enumerate(qs):
                if list((OUT / cls).glob(f"q{qi}_*.jpg")): continue
                tmp = Path(tempfile.mkdtemp())
                try: BingImageCrawler(storage={"root_dir": str(tmp)}, log_level=40).crawl(keyword=q, max_num=a.per_query)
                except Exception as e: print("crawl failed", cls, q, e)
                n = 0
                for p in sorted(tmp.iterdir()):
                    try:
                        im = Image.open(p).convert("RGB")
                        if min(im.size) < 300: continue
                        d = OUT / cls / f"q{qi}_{n:03d}.jpg"; im.save(d, quality=92); w.writerow([cls, d.name, q]); n += 1
                    except Exception: pass
                shutil.rmtree(tmp, ignore_errors=True); f.flush(); print(cls, repr(q), n, flush=True)
if __name__ == "__main__": main()
