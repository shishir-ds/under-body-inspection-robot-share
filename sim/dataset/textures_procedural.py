"""Download a small set of free CC0 PBR textures (ambientCG, 1K JPG) used by sim/dataset/materials.py.
Run on the host (not in the container): python3 sim/dataset/textures_procedural.py   -> ~/under_chassis_inspection_robot/isaac_out/textures/<id>/<id>_1K-JPG_{Color,Roughness,NormalGL,Metalness}.jpg
Licence: CC0 (https://docs.ambientcg.com/license/)."""
import os, io, sys, zipfile, urllib.request
OUT = os.path.expanduser(os.environ.get("OUT_HOST", "~/under_chassis_inspection_robot/isaac_out")) + "/textures"
SETS = {   # id -> use
    "Metal063": "aged dark steel (floor pan, shields)", "Metal055A": "bare iron (arms, crossmembers)", "Metal046B": "black dirty metal (subframe, tank)",
    "Metal049A": "clean silver metal (exhaust, rotors)", "Metal041B": "rusted iron (rust patches, corroded parts)", "MetalWalkway014": "heavily rusted metal",
    "Metal021": "old leaking metal (oil-stained parts)", "Rubber001": "rubber (tyres, hoses)", "Rubber003": "rubber (bushings, mounts)", "Ground110": "dry dirt (road grime)",
    "Concrete034": "grey concrete (garage floor)", "Concrete048": "clean beige concrete (garage floor)", "Asphalt031": "grey asphalt floor", "Concrete046": "plain grey concrete (garage walls)"}
for aid, use in SETS.items():
    d = f"{OUT}/{aid}"
    if os.path.exists(f"{d}/{aid}_1K-JPG_Color.jpg"): print("have", aid); continue
    os.makedirs(d, exist_ok=True); url = f"https://ambientcg.com/get?file={aid}_1K-JPG.zip"
    print("downloading", aid, "-", use, flush=True)
    data = urllib.request.urlopen(urllib.request.Request(url, headers={"User-Agent": "Mozilla/5.0"}), timeout=60).read()
    zipfile.ZipFile(io.BytesIO(data)).extractall(d)
print("done ->", OUT)

# NOTE: needs numpy + PIL, so run this part inside the Isaac container:  docker exec -e OUT_HOST=/output crawler-dev /isaac-sim/python.sh /robot/sim/dataset/textures_procedural.py
# ---- procedural 'RotorScored': concentric deep scoring + rust rim, periodic around the texture corner (0,0) so it works as a centred disc pattern
try:
    import numpy as np; from PIL import Image
    d = f"{OUT}/RotorScored"; os.makedirs(d, exist_ok=True); n = 1024; TILE = 0.5
    x = np.arange(n) / n; xx, yy = np.meshgrid(np.minimum(x, 1 - x), np.minimum(x, 1 - x)); r = np.hypot(xx, yy) * TILE     # metres from the disc centre
    rng = np.random.default_rng(3); rings = np.sin(r * 2 * np.pi / 0.0035) * 0.5 + 0.5; rings = rings * (0.6 + 0.4 * rng.random(n)[:, None])
    rim = np.clip((r - 0.138) / 0.014, 0, 1); grain = rng.random((n, n)) * 0.12
    base = 0.30 + 0.25 * rings + grain; col = np.stack([base, base * 0.96, base * 0.92], -1)
    rust = np.array([0.42, 0.18, 0.07]); col = col * (1 - rim[..., None]) + rust * rim[..., None] * (0.7 + 0.5 * rng.random((n, n, 1)))
    Image.fromarray((np.clip(col, 0, 1) * 255).astype(np.uint8)).save(f"{d}/RotorScored_1K-JPG_Color.jpg", quality=95)
    Image.fromarray((np.clip(0.35 + 0.35 * rings + 0.4 * rim, 0, 1) * 255).astype(np.uint8)).convert("RGB").save(f"{d}/RotorScored_1K-JPG_Roughness.jpg", quality=95)
    gy, gx = np.gradient(rings); nv = np.stack([-gx * 12, -gy * 12, np.ones_like(gx)], -1); nv /= np.linalg.norm(nv, axis=-1, keepdims=True); nrm = nv * 0.5 + 0.5
    Image.fromarray((nrm * 255).astype(np.uint8)).save(f"{d}/RotorScored_1K-JPG_NormalGL.jpg", quality=95)
    Image.fromarray((np.clip(0.9 - 0.8 * rim, 0, 1) * 255).astype(np.uint8)).convert("RGB").save(f"{d}/RotorScored_1K-JPG_Metalness.jpg", quality=95); print("generated RotorScored")
except Exception as e: print("RotorScored not generated:", e)

# ---- procedural 'RustProc': mottled orange-brown rust with dark pits (the free 'rust' sets read as perforated plate)
try:
    import numpy as np; from PIL import Image
    d = f"{OUT}/RustProc"; os.makedirs(d, exist_ok=True); n = 1024; rng = np.random.default_rng(11)
    def fbm():
        acc = np.zeros((n, n)); amp = 1.0
        for sz in (4, 8, 16, 32, 64, 128, 256):
            g = Image.fromarray((rng.random((sz, sz)) * 255).astype(np.uint8)).resize((n, n), Image.BICUBIC); acc += amp * np.asarray(g) / 255.0; amp *= 0.55
        return (acc - acc.min()) / (acc.max() - acc.min())
    a, b = fbm(), fbm(); pits = (fbm() > 0.78).astype(float)
    dark, mid, light = np.array([0.12, 0.055, 0.03]), np.array([0.27, 0.13, 0.065]), np.array([0.40, 0.22, 0.11])
    t = a[..., None]; col = np.where(t < 0.5, dark + (mid - dark) * (t / 0.5), mid + (light - mid) * ((t - 0.5) / 0.5)); col = col * (0.75 + 0.5 * b[..., None]); col = col * (1 - 0.6 * pits[..., None])
    Image.fromarray((np.clip(col, 0, 1) * 255).astype(np.uint8)).save(f"{d}/RustProc_1K-JPG_Color.jpg", quality=95)
    Image.fromarray((np.clip(0.75 + 0.2 * b, 0, 1) * 255).astype(np.uint8)).convert("RGB").save(f"{d}/RustProc_1K-JPG_Roughness.jpg", quality=95)
    gy, gx = np.gradient(a + 0.6 * b); nv = np.stack([-gx * 25, -gy * 25, np.ones_like(gx)], -1); nv /= np.linalg.norm(nv, axis=-1, keepdims=True)
    Image.fromarray(((nv * 0.5 + 0.5) * 255).astype(np.uint8)).save(f"{d}/RustProc_1K-JPG_NormalGL.jpg", quality=95)
    Image.fromarray((np.full((n, n), 30, np.uint8))).convert("RGB").save(f"{d}/RustProc_1K-JPG_Metalness.jpg", quality=95); print("generated RustProc")
except Exception as e: print("RustProc not generated:", e)

# ---- LOOK 2 textures, modelled on real reference photos (rusted subframe, grimy underbody, dusty cracked tyres). Procedural; run inside the Isaac container.
try:
    import numpy as np; from PIL import Image
    n = 1024
    def fbm(rng, octaves=(4, 8, 16, 32, 64, 128, 256), decay=0.55):
        acc = np.zeros((n, n)); amp = 1.0
        for sz in octaves:
            g = Image.fromarray((rng.random((sz, sz)) * 255).astype(np.uint8)).resize((n, n), Image.BICUBIC); acc += amp * np.asarray(g) / 255.0; amp *= decay
        return (acc - acc.min()) / (acc.max() - acc.min())
    def save_set(name, col, rough, normal_h, metal):
        d = f"{OUT}/{name}"; os.makedirs(d, exist_ok=True)
        Image.fromarray((np.clip(col, 0, 1) * 255).astype(np.uint8)).save(f"{d}/{name}_1K-JPG_Color.jpg", quality=95)
        Image.fromarray((np.clip(rough, 0, 1) * 255).astype(np.uint8)).convert("RGB").save(f"{d}/{name}_1K-JPG_Roughness.jpg", quality=95)
        gy, gx = np.gradient(normal_h); nv = np.stack([-gx * 30, -gy * 30, np.ones_like(gx)], -1); nv /= np.linalg.norm(nv, axis=-1, keepdims=True)
        Image.fromarray(((nv * 0.5 + 0.5) * 255).astype(np.uint8)).save(f"{d}/{name}_1K-JPG_NormalGL.jpg", quality=95)
        Image.fromarray((np.clip(metal, 0, 1) * 255).astype(np.uint8)).convert("RGB").save(f"{d}/{name}_1K-JPG_Metalness.jpg", quality=95); print("generated", name)
    # RustCrust: crusty orange-brown rust, dark pits, bright flaky specks, layered mottling
    rng = np.random.default_rng(21); a, b, c = fbm(rng), fbm(rng, (8, 16, 32, 64, 128, 256, 512), 0.7), fbm(rng)
    dark, mid, orange, bright = np.array([0.13, 0.06, 0.035]), np.array([0.36, 0.17, 0.07]), np.array([0.62, 0.30, 0.11]), np.array([0.78, 0.46, 0.20])
    t = np.clip(a * 1.25 - 0.1, 0, 1)[..., None]; col = np.where(t < 0.5, dark + (mid - dark) * (t / 0.5), mid + (orange - mid) * ((t - 0.5) / 0.5))
    col = np.where((b > 0.72)[..., None], col * 0.55 + bright * 0.45, col); col = col * (0.8 + 0.35 * c[..., None]); col = np.where((fbm(rng, (64, 128, 256, 512), 0.8) > 0.8)[..., None], dark * 0.6, col)
    save_set("RustCrust", col, 0.8 + 0.2 * b, a + 0.8 * b, np.full((n, n), 0.15))
    # UnderCoat: grey dusty underbody coating with brown road grime and fine scratches
    rng = np.random.default_rng(22); a, b = fbm(rng), fbm(rng, (4, 8, 16, 32)); grey = np.array([0.30, 0.30, 0.31]); brown = np.array([0.30, 0.22, 0.15]); dark = np.array([0.11, 0.105, 0.10])
    sm = lambda x, lo, hi: np.clip((x - lo) / (hi - lo), 0, 1) ** 2 * (3 - 2 * np.clip((x - lo) / (hi - lo), 0, 1))       # smoothstep: soft transitions, no hard blotch edges
    grain = fbm(rng, (128, 256, 512), 0.9)
    col = grey * (0.8 + 0.4 * a[..., None]) * (0.9 + 0.2 * grain[..., None]); w_b = sm(b, 0.45, 0.8)[..., None] * 0.7; col = col * (1 - w_b) + brown * (0.8 + 0.4 * a[..., None]) * w_b
    w_d = sm(fbm(rng, (8, 16, 32, 64)), 0.7, 0.95)[..., None] * 0.8; col = col * (1 - w_d) + dark * w_d
    sc = (rng.random((n, n)) > 0.9995).astype(float); col = col + 0.15 * np.asarray(Image.fromarray((sc * 255).astype(np.uint8)).resize((n, n))).astype(float)[..., None] / 255
    save_set("UnderCoat", col, 0.55 + 0.35 * a, a * 0.5, np.full((n, n), 0.25))
    # TyreDust: faded dusty grey rubber with fine cracks (tread / sidewall wear)
    rng = np.random.default_rng(23); a, b = fbm(rng), fbm(rng, (8, 16, 32, 64, 128)); base = np.array([0.075, 0.075, 0.08]); dust = np.array([0.30, 0.30, 0.31])
    col = base + (dust - base) * (np.clip(b * 1.4 - 0.45, 0, 1) * 0.8)[..., None] * (0.7 + 0.5 * a[..., None])
    crack = np.zeros((n, n))
    for _ in range(90):
        x, y = rng.integers(0, n), rng.integers(0, n); ang = rng.uniform(-0.4, 0.4) + (0 if rng.random() < 0.7 else 1.5); L = rng.integers(60, 260)
        for s_ in range(L):
            xx, yy = int(x + s_ * np.cos(ang) + 3 * np.sin(s_ * 0.2)) % n, int(y + s_ * np.sin(ang)) % n; crack[yy, xx] = 1; crack[(yy + 1) % n, xx] = 1
    col = np.where(crack[..., None] > 0, np.array([0.015, 0.015, 0.015]), col)
    save_set("TyreDust", col, 0.8 + 0.2 * a, a * 0.4 + crack * -0.6, np.zeros((n, n)))
except Exception as e: print("LOOK2 textures not generated:", e)

# ---- LOOK 2b textures: TyreWorn (faded grey rubber, dense cracking, bald patches - like the worn tyre photos) and OilStreak (dark wet streaks running along a shock absorber body)
try:
    import numpy as np; from PIL import Image
    n = 1024
    def fbm2(rng, octaves=(4, 8, 16, 32, 64, 128, 256), decay=0.55):
        acc = np.zeros((n, n)); amp = 1.0
        for sz in octaves:
            g = Image.fromarray((rng.random((sz, sz)) * 255).astype(np.uint8)).resize((n, n), Image.BICUBIC); acc += amp * np.asarray(g) / 255.0; amp *= decay
        return (acc - acc.min()) / (acc.max() - acc.min())
    def save2(name, col, rough, h, metal):
        d = f"{OUT}/{name}"; os.makedirs(d, exist_ok=True)
        Image.fromarray((np.clip(col, 0, 1) * 255).astype(np.uint8)).save(f"{d}/{name}_1K-JPG_Color.jpg", quality=95)
        Image.fromarray((np.clip(rough, 0, 1) * 255).astype(np.uint8)).convert("RGB").save(f"{d}/{name}_1K-JPG_Roughness.jpg", quality=95)
        gy, gx = np.gradient(h); nv = np.stack([-gx * 30, -gy * 30, np.ones_like(gx)], -1); nv /= np.linalg.norm(nv, axis=-1, keepdims=True)
        Image.fromarray(((nv * 0.5 + 0.5) * 255).astype(np.uint8)).save(f"{d}/{name}_1K-JPG_NormalGL.jpg", quality=95)
        Image.fromarray((np.clip(metal, 0, 1) * 255).astype(np.uint8)).convert("RGB").save(f"{d}/{name}_1K-JPG_Metalness.jpg", quality=95); print("generated", name)
    rng = np.random.default_rng(31); a, b = fbm2(rng), fbm2(rng, (8, 16, 32, 64, 128))
    base = np.array([0.20, 0.20, 0.21]); dark = np.array([0.07, 0.07, 0.075]); fade = np.clip(b * 1.5 - 0.35, 0, 1)[..., None]; col = dark + (base - dark) * fade * (0.7 + 0.6 * a[..., None]); col = col + 0.06 * fbm2(rng, (128, 256, 512), 0.9)[..., None]
    crack = np.zeros((n, n))
    for _ in range(260):          # dense, branching cracks
        x, y = rng.integers(0, n), rng.integers(0, n); ang = rng.uniform(0, np.pi); L = rng.integers(40, 220)
        for s_ in range(L):
            ang += rng.normal(0, 0.06); xx, yy = int(x + s_ * np.cos(ang)) % n, int(y + s_ * np.sin(ang)) % n; crack[yy, xx] = 1; crack[yy, (xx + 1) % n] = 1
    col = np.where(crack[..., None] > 0, np.array([0.012, 0.012, 0.012]), col)
    save2("TyreWorn", col, 0.85 + 0.15 * a, a * 0.5 - crack * 0.8, np.zeros((n, n)))
    # OilStreak: grey shock-absorber steel with dark wet vertical streaks (long axis = texture v), brownish grime halo around them
    rng = np.random.default_rng(32); xs = np.arange(n)[None, :].repeat(n, 0); streak = np.zeros((n, n))
    for _ in range(9):
        cx = rng.integers(0, n); w = rng.integers(4, 14); prof = np.exp(-((np.arange(n) - cx) ** 2) / (2 * w * w)); drip = np.clip(rng.random(n) * 0.5 + 0.55 + 0.3 * np.sin(np.arange(n) * rng.uniform(0.004, 0.02)), 0, 1)
        streak += prof[None, :] * drip[:, None]
    streak = np.clip(streak, 0, 1); steel = np.array([0.30, 0.30, 0.32]) * (0.8 + 0.4 * fbm2(rng, (4, 8, 16, 128, 256), 0.8)[..., None]); wet = np.array([0.02, 0.015, 0.01]); halo = np.array([0.20, 0.14, 0.09])
    hs = np.clip(streak * 1.6 - 0.1, 0, 1)[..., None] * 0.5; col = steel * (1 - hs) + halo * hs; ws = np.clip(streak * 2.2 - 1.2, 0, 1)[..., None] * 0.85; col = col * (1 - ws) + wet * ws
    save2("OilStreak", col, 0.55 - 0.45 * np.clip(streak * 2.5 - 1.0, 0, 1), streak * 0.3, np.full((n, n), 0.4) - 0.3 * streak)
except Exception as e: print("LOOK2b textures not generated:", e)

# ---- LOOK 2c: TyreCut (deep gouges with raised lips) and TyreBulge (blister-like domes, via normal map) - used as whole-tyre material swaps
try:
    import numpy as np; from PIL import Image
    n = 1024
    def fb(rng, octaves=(4, 8, 16, 32, 64, 128), decay=0.55):
        acc = np.zeros((n, n)); amp = 1.0
        for sz in octaves:
            g = Image.fromarray((rng.random((sz, sz)) * 255).astype(np.uint8)).resize((n, n), Image.BICUBIC); acc += amp * np.asarray(g) / 255.0; amp *= decay
        return (acc - acc.min()) / (acc.max() - acc.min())
    def save3(name, col, rough, h):
        d = f"{OUT}/{name}"; os.makedirs(d, exist_ok=True)
        Image.fromarray((np.clip(col, 0, 1) * 255).astype(np.uint8)).save(f"{d}/{name}_1K-JPG_Color.jpg", quality=95)
        Image.fromarray((np.clip(rough, 0, 1) * 255).astype(np.uint8)).convert("RGB").save(f"{d}/{name}_1K-JPG_Roughness.jpg", quality=95)
        gy, gx = np.gradient(h); nv = np.stack([-gx * 60, -gy * 60, np.ones_like(gx)], -1); nv /= np.linalg.norm(nv, axis=-1, keepdims=True)
        Image.fromarray(((nv * 0.5 + 0.5) * 255).astype(np.uint8)).save(f"{d}/{name}_1K-JPG_NormalGL.jpg", quality=95)
        Image.fromarray(np.zeros((n, n, 3), np.uint8)).save(f"{d}/{name}_1K-JPG_Metalness.jpg", quality=95); print("generated", name)
    rng = np.random.default_rng(41); a = fb(rng); col = np.array([0.17, 0.17, 0.18]) * (0.75 + 0.5 * a[..., None]); h = a * 0.2
    cut = np.zeros((n, n)); yy, xx = np.mgrid[0:n, 0:n]
    for _ in range(5):          # long gouges: dark interior, light raised lips
        x0, y0 = rng.integers(100, n - 100), rng.integers(100, n - 100); ang = rng.uniform(0, np.pi); L = rng.integers(180, 420); px, py = np.cos(ang), np.sin(ang)
        t = np.clip(((xx - x0) * px + (yy - y0) * py), -L / 2, L / 2); dist = np.hypot(xx - (x0 + t * px), yy - (y0 + t * py)); w = rng.uniform(6, 11)
        cut = np.maximum(cut, np.exp(-(dist / w) ** 2) * (np.abs((xx - x0) * px + (yy - y0) * py) < L / 2))
    lip = np.clip(np.exp(-((np.hypot(0, 1) * 0 + 0) ** 2)), 0, 1)
    lipm = np.clip(np.hypot(*np.gradient(cut)) * 9, 0, 1); col = col * (1 - 0.97 * cut[..., None]) + 0.16 * lipm[..., None]
    save3("TyreCut", col, 0.85 - 0.2 * cut, h - cut * 0.6 + 0.3 * np.clip(np.hypot(*np.gradient(cut)), 0, 1))
    rng = np.random.default_rng(42); a = fb(rng); col = np.array([0.15, 0.15, 0.16]) * (0.75 + 0.5 * a[..., None]); h = np.zeros((n, n))
    for _ in range(9):          # blister domes (big, smooth) with a slightly stretched, lighter skin on top
        cx, cy, r = rng.integers(150, n - 150), rng.integers(150, n - 150), rng.integers(40, 95); d2 = ((xx - cx) ** 2 + (yy - cy) ** 2) / (r * r); h += np.clip(1 - d2, 0, 1) ** 0.7 * 6
    gy_, gx_ = np.gradient(h); shade = np.clip(-gx_ * 3.0 + 0.2 * h / 6, -0.5, 0.6); col = col + 0.14 * shade[..., None] + 0.03 * np.clip(h / 6, 0, 1)[..., None]
    save3("TyreBulge", col, 0.85 - 0.25 * np.clip(h / 6, 0, 1), h)
except Exception as e: print("LOOK2c textures not generated:", e)
