"""Download extra defect photos from Wikimedia Commons, with licence + author recorded.
Output: data/scraped/<class>/*.jpg and data/scraped/manifest.csv (class, file, title, licence, author, source url).
Only free licences are kept (CC, public domain). Results are CANDIDATES: many will not show the defect; review before use.
Run: python scrape_commons.py [--per-class 40]"""
import argparse, csv, re, time, requests
from pathlib import Path

OUT = Path(__file__).parent / "data" / "scraped"
API = "https://commons.wikimedia.org/w/api.php"
HEAD = {"User-Agent": "defect-photo-research/1.0 (internal research)"}
QUERIES = {   # same class names as data_input/ and vlm/prompts.py
    "rust": ["rusty car chassis", "rusted vehicle underbody", "corroded car frame", "rusty suspension arm", "rusted exhaust car", "rust perforation car floor", "corroded subframe", "rusty truck frame", "rusted car sill", "rust car wheel arch", "rusty axle", "corroded leaf spring", "rusty brake line", "old car rust underneath", "rusted trailer chassis"],
    "oil_leak": ["oil leak under car", "engine oil leak", "leaking gearbox oil", "oil drip car underside", "oil stain parking", "oil leak engine block", "leaking differential", "oil pan leak", "oily engine bay", "hydraulic oil leak vehicle", "oil puddle under vehicle"],
    "grease": ["greasy car chassis", "dirty grease suspension", "grease driveshaft joint", "grease nipple chassis", "greasy axle", "grease on suspension ball joint", "dirty undercarriage grease", "greased leaf spring", "CV joint grease", "greasy truck chassis"],
    "worn_tyre": ["worn tyre tread", "bald tyre", "worn tire tread wear", "tyre wear indicator", "uneven tyre wear", "tire tread depth", "old worn tires", "smooth tyre tread", "tyre tread wear bar"],
    "tyre_cut_crack": ["cracked tyre sidewall", "damaged tire cut", "tire dry rot cracks", "tyre sidewall damage", "cut tyre", "tire cracking rubber", "punctured tyre", "damaged tire", "torn tyre", "perished tyre", "old tyre cracks"],
    "tyre_bulge": ["tyre bulge sidewall", "tire bubble sidewall", "tire blister", "bulging tyre", "tyre sidewall bubble", "tire bulge damage", "tyre deformation", "blown tire", "tire failure"],
    "strut_shock_leak": ["leaking shock absorber", "oil leaking strut", "damper oil leak", "shock absorber", "car shock absorber", "strut assembly", "suspension strut", "MacPherson strut", "shock absorber oil", "rear shock absorber", "rusty shock absorber", "damaged shock absorber"],
    "broken_spring": ["broken coil spring car", "snapped suspension spring", "broken leaf spring", "coil spring suspension", "suspension coil spring", "broken spring vehicle", "leaf spring suspension truck", "coil spring fracture", "damaged coil spring", "rusty coil spring", "car suspension spring"],
    "bent_strut_arm": ["bent control arm", "damaged suspension arm", "bent wishbone car", "control arm", "suspension wishbone", "damaged car suspension accident", "bent axle", "wishbone suspension", "car suspension arm", "crash damaged suspension", "bent tie rod", "suspension components vehicle"],
    "worn_rotor_brake": ["worn brake disc", "scored brake rotor", "corroded brake disc rust", "brake disc", "brake rotor", "rusty brake disc", "brake disc wear", "ventilated brake disc", "car brake caliper disc", "brake disk grooves", "brake rotor damage", "warped brake disc"],
}
OK_LIC = re.compile(r"^(CC[ -]BY|CC[ -]BY[ -]SA|CC0|Public domain|PD)", re.I)

def get(url, **kw):
    for i in range(6):
        r = requests.get(url, headers=HEAD, timeout=60, **kw)
        if r.status_code != 429: r.raise_for_status(); return r
        time.sleep(min(int(r.headers.get("Retry-After", 0)) or 10 * (i + 1), 90))
    r.raise_for_status(); return r

def search(q, limit, offset=0):
    time.sleep(3)
    r = get(API, params=dict(
        action="query", generator="search", gsrnamespace=6, gsrsearch=q + " filetype:bitmap", gsrlimit=limit, gsroffset=offset,
        prop="imageinfo", iiprop="url|extmetadata|mime|size", iiurlwidth=1280, format="json"))
    r.raise_for_status()
    return list(r.json().get("query", {}).get("pages", {}).values())

def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--per-class", type=int, default=40); n = ap.parse_args().per_class
    OUT.mkdir(parents=True, exist_ok=True)
    mf = OUT / "manifest.csv"; new = not mf.exists()
    seen = set(); rows = []
    if not new: seen = {r["title"] for r in csv.DictReader(open(mf))}
    with open(mf, "a", newline="") as f:
        w = csv.writer(f)
        if new: w.writerow(["class", "file", "title", "licence", "author", "source_url"])
        for rnd in range(max(len(q) for q in QUERIES.values())):          # round robin: every class progresses, not one class at a time
            for cls, qs in QUERIES.items():
                if rnd >= len(qs): continue
                d = OUT / cls; d.mkdir(exist_ok=True); got = len(list(d.glob("*.jpg")))
                for off in (0, 50, 100):
                    if got >= n: break
                    try: pages = search(qs[rnd], 50, off)
                    except Exception as e: print("search failed", qs[rnd], e); break
                    if not pages: break
                    for p in pages:
                        if got >= n: break
                        ii = (p.get("imageinfo") or [{}])[0]; md = ii.get("extmetadata", {}); title = p["title"]
                        lic = md.get("LicenseShortName", {}).get("value", "")
                        if title in seen or not OK_LIC.match(lic) or not ii.get("mime", "").startswith("image/jpeg"): continue
                        if min(ii.get("width", 0), ii.get("height", 0)) < 400: continue
                        url = ii.get("thumburl") or ii["url"]
                        try: img = get(url)
                        except Exception as e: print("skip", title, e); continue
                        fn = f"{cls}_{got:03d}.jpg"; (d / fn).write_bytes(img.content); got += 1; seen.add(title)
                        author = re.sub(r"<[^>]+>", "", md.get("Artist", {}).get("value", "")).strip()
                        w.writerow([cls, f"{cls}/{fn}", title, lic, author, ii.get("descriptionurl", "")]); f.flush()
                        time.sleep(1)
                print(f"round {rnd} {cls}: {got}", flush=True)

if __name__ == "__main__": main()
