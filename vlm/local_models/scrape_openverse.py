"""Second scraping source: Openverse (CC-licensed photos from Flickr etc.), same queries / folders / manifest as scrape_commons.py.
Anonymous limits: 20 searches/min, 200 searches/day (photo downloads do not count). Stops cleanly when the daily budget is used; re-run tomorrow to continue (resumable).
Output: data/scraped/<class>/<class>_ov###.jpg and a row in data/scraped/manifest.csv (licence, author, source url).
Run: python scrape_openverse.py [--per-class 300] [--max-searches 190] [--pages 3]"""
import argparse, csv, time, requests
from pathlib import Path
from scrape_commons import QUERIES, OUT, HEAD

API = "https://api.openverse.org/v1/images/"
STATE = OUT / "openverse_state.txt"        # remembers which (query, page) pairs were already searched

def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--per-class", type=int, default=300); ap.add_argument("--max-searches", type=int, default=190); ap.add_argument("--pages", type=int, default=3)
    a = ap.parse_args(); OUT.mkdir(parents=True, exist_ok=True)
    mf = OUT / "manifest.csv"; new = not mf.exists()
    seen = {r["source_url"] for r in csv.DictReader(open(mf))} if not new else set()
    doneq = set(STATE.read_text().splitlines()) if STATE.exists() else set()
    searches = 0
    with open(mf, "a", newline="") as f, open(STATE, "a") as st:
        w = csv.writer(f)
        if new: w.writerow(["class", "file", "title", "licence", "author", "source_url"])
        for page in range(1, a.pages + 1):
            for rnd in range(max(len(q) for q in QUERIES.values())):            # round robin so every class progresses
                for cls, qs in QUERIES.items():
                    if rnd >= len(qs): continue
                    key = f"{cls}|{qs[rnd]}|{page}"
                    d = OUT / cls; d.mkdir(exist_ok=True); got = len(list(d.glob("*.jpg")))
                    if key in doneq or got >= a.per_class: continue
                    if searches >= a.max_searches: print("daily search budget used; re-run later to continue"); return
                    time.sleep(3.5); searches += 1
                    try: r = requests.get(API, headers=HEAD, timeout=45, params=dict(q=qs[rnd], page=page, page_size=20, license_type="all-cc", extension="jpg"))
                    except requests.RequestException as e: print("search error, skipping:", qs[rnd], type(e).__name__); continue
                    if r.status_code == 429: print("rate limited, stopping:", r.text[:120]); return
                    if r.status_code != 200: print("search failed", r.status_code, qs[rnd]); continue
                    st.write(key + "\n"); st.flush()
                    for it in r.json().get("results", []):
                        src = it.get("foreign_landing_url") or it["url"]
                        if src in seen or min(it.get("width") or 0, it.get("height") or 0) < 400: continue
                        try:
                            img = requests.get(it["url"], headers=HEAD, timeout=40); img.raise_for_status()
                            if len(img.content) < 15000: continue
                        except Exception: continue
                        fn = f"{cls}_ov{got:03d}.jpg"; (d / fn).write_bytes(img.content); got += 1; seen.add(src)
                        w.writerow([cls, f"{cls}/{fn}", it.get("title") or "", f"{it['license'].upper()} {it.get('license_version') or ''}".strip(), it.get("creator") or "", src]); f.flush()
                    print(f"{cls} p{page} '{qs[rnd]}': {got}", flush=True)

if __name__ == "__main__": main()
