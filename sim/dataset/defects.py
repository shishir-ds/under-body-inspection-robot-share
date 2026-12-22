"""Defect library for the synthetic dataset (runs inside Isaac Sim's Python; needs pxr).

Each defect is real geometry or a different surface, not a flat sticker, and carries its own semantic label so it becomes its own
instance in the masks / COCO file:

  oil_leak     dark glossy blob (+ drip streaks) on a part's underside or side
  grease       dark brown matte smear on arms, joints, driveshaft
  rust         irregular patches with real rust texture (Metal041B / MetalWalkway014)
  tyre_cut     thin dark slit in a sidewall
  tyre_bulge   rubber bump on a sidewall
  tyre_worn    bald tread: grooves hidden and a smooth light wear band shown (healthy tyres have dark groove rings)
  strut_leak   oil streak running down a shock absorber
  strut_bent   shock absorber tilted off its mounting axis
  spring_broken coil spring with a coil missing and the neighbours skewed
  arm_bent     control / trailing arm rotated out of line
  rotor_worn   brake rotor with deep concentric scoring and a rust rim (healthy rotor: smooth silver)

Pad wear is not modelled (the underbody has calipers but no pads).
Usage: D = Defects(stage, G, bbox, rotors_material=...); D.build() once before sim.reset(); D.apply(rng, lo_z_limit) every frame -> {prim path: class}.
"""
import math, os
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, UsdSemantics
import materials as M

REAL = os.environ.get("REAL", "1") != "0"      # use the real-photo texture sets (sim/dataset/textures_real.py) for rust, worn / cut / bulged tyres and worn rotors; REAL=0 = procedural look
LOOK2 = bool(os.environ.get("LOOK2"))      # version 2 look (reference-photo based): crusty ragged rust clusters, oil with grime halo + drips, cracked dusty tyres
TYPES = ["oil_leak", "grease", "rust", "tyre_cut", "tyre_bulge", "tyre_worn", "strut_leak", "strut_bent", "spring_broken", "arm_bent", "rotor_worn"]


def _label(prim, cls): UsdSemantics.LabelsAPI.Apply(prim, "class").CreateLabelsAttr().Set([cls])


def _align(n):
    """Rotation taking local +z to direction n."""
    n = Gf.Vec3d(*n).GetNormalized()
    return Gf.Rotation(Gf.Vec3d(0, 0, 1), n) if abs(n[2] + 1) > 1e-6 else Gf.Rotation(Gf.Vec3d(1, 0, 0), 180)


class Defects:
    def __init__(self, stage, G, bbox, rng, rubber_set="Rubber001"):
        self.stage, self.G, self.bbox, self.rng = stage, G, bbox, rng
        self.pools = {t: [] for t in TYPES}; self.pools["oil_halo"] = []          # each entry: (prim, translate_op, orient_op, scale_op, vis_attr)
        self.rest = {}                                # part path -> (prim, orient_op, original quat)  for bendable parts
        self.groove = {}                              # tyre name -> (groove prims, wear band prim)
        self.active = {}                              # prim path -> class (this frame)
        self.focus = {}                               # prim path -> (world point, outward normal) where to look at it
        self.base, self.used = {}, {}                 # pool prim path -> its built radius; kind -> pool entries used this frame

    # ---------------------------------------------------------------- build (once, before sim.reset)
    def _pool_blob(self, kind, i, cls, mat, radius, elong, ragged=False):
        path = f"/World/defects/{kind}_{i}"
        m = M.blob_mesh(self.stage, path, self.rng, radius, elong, ragged=ragged); self.base[path] = radius
        x = UsdGeom.Xformable(m); t = x.AddTranslateOp(); o = x.AddOrientOp(UsdGeom.XformOp.PrecisionDouble); s = x.AddScaleOp()
        t.Set(Gf.Vec3d(0, 0, -5)); o.Set(Gf.Quatd(1)); s.Set(Gf.Vec3d(1, 1, 1))
        UsdShade.MaterialBindingAPI.Apply(m.GetPrim()).Bind(mat); _label(m.GetPrim(), cls)
        self.pools[kind].append((m.GetPrim(), t, o, s, m.GetVisibilityAttr()))

    def build(self):
        st = self.stage; UsdGeom.Xform.Define(st, "/World/defects")
        oil, self.h_oil = M.plain_material(st, "/World/Looks/oil", (0.003, 0.0025, 0.0015), metallic=0.0, roughness=0.3)
        grease, self.h_grease = M.plain_material(st, "/World/Looks/grease", (0.02, 0.013, 0.006), metallic=0.0, roughness=0.9)
        rust1, self.h_rust1 = M.textured_material(st, "/World/Looks/rustA", "RustProc", tile_m=0.15, tint=(0.55, 0.55, 0.55), metallic=0.1)
        rust2, self.h_rust2 = M.textured_material(st, "/World/Looks/rustB", "RustProc", tile_m=0.08, tint=(0.6, 0.5, 0.45), metallic=0.1)
        rubber, self.h_rubber = M.plain_material(st, "/World/Looks/rubberD", (0.03, 0.03, 0.032), roughness=0.85)
        slit, _ = M.plain_material(st, "/World/Looks/slit", (0.005, 0.005, 0.005), roughness=0.9)
        wear, self.h_wear = M.plain_material(st, "/World/Looks/wear", (0.10, 0.095, 0.09), roughness=0.5)
        gr, _ = M.plain_material(st, "/World/Looks/groove", (0.012, 0.012, 0.012), roughness=0.95)
        self.handles = [self.h_rust1, self.h_rust2]
        self.real = {}
        if REAL and os.path.isdir(M.TEX_ROOT):
            for kind, (tile_m, met, br) in {"rust": (0.22, 0.15, 0.45), "tyre_worn": (0.7, 0.0, 0.5), "tyre_cut": (0.7, 0.0, 0.5), "tyre_bulge": (0.7, 0.0, 0.5), "rotor_worn": (0.4, 0.6, 0.6)}.items():       # tile size m (a defect sees about one copy), metallic, brightness
                for nm in sorted(os.listdir(M.TEX_ROOT)):
                    if nm.startswith(f"Real_{kind}_"): self.real.setdefault(kind, []).append(M.textured_material(st, f"/World/Looks/{nm}", nm, tile_m=tile_m, tint=(br, br, br), metallic=met)[0])
            print("[defects] real texture sets:", {k: len(v) for k, v in self.real.items()}, flush=True)
        if LOOK2:
            rustc, self.h_rustc = M.textured_material(st, "/World/Looks/rustC", "RustCrust", tile_m=0.10, tint=(0.72, 0.70, 0.70), metallic=0.15); self.handles.append(self.h_rustc)
            dusty, self.h_dusty = M.textured_material(st, "/World/Looks/tyreDust", "TyreDust", tile_m=0.5, tint=(2.2, 2.2, 2.2), metallic=0.0); wear = dusty
            for i in range(40): self._pool_blob("rust", i, "rust", self._rmat("rust", rustc), self.rng.uniform(0.02, 0.07), self.rng.choice([1.0, 1.4, 2.0]), ragged=True)
            for i in range(30): self._pool_blob("oil_leak", i, "oil_leak", oil, self.rng.uniform(0.02, 0.06), self.rng.choice([1.0, 1.3, 4.0]))
            for i in range(14): self._pool_blob("oil_halo", i, "oil_leak", grease, self.rng.uniform(0.04, 0.09), 1.0, ragged=True)
            for i in range(24): self._pool_blob("tyre_cut", i, "tyre_cut", slit, 0.008, 6.0, ragged=True)
        for i in range(0 if LOOK2 else 14): self._pool_blob("oil_leak", i, "oil_leak", oil, self.rng.uniform(0.025, 0.08), self.rng.choice([1.0, 1.3, 3.0]))
        for i in range(10): self._pool_blob("grease", i, "grease", grease, self.rng.uniform(0.03, 0.09), self.rng.choice([1.0, 1.6]))
        for i in range(0 if LOOK2 else 18): self._pool_blob("rust", i, "rust", rust1 if i % 2 else rust2, self.rng.uniform(0.02, 0.08), self.rng.choice([1.0, 1.5, 2.2]))
        for i in range(0 if LOOK2 else 6): self._pool_blob("tyre_cut", i, "tyre_cut", slit, 0.008, 5.0)
        for i in range(8): self._pool_blob("strut_leak", i, "strut_leak", oil, self.rng.uniform(0.012, 0.025), 4.0)
        for i in range(4):                                   # bulges: flattened spheres
            sp = M.sphere_mesh(st, f"/World/defects/tyre_bulge_{i}")
            x = UsdGeom.Xformable(sp); t = x.AddTranslateOp(); o = x.AddOrientOp(UsdGeom.XformOp.PrecisionDouble); s = x.AddScaleOp()
            t.Set(Gf.Vec3d(0, 0, -5)); o.Set(Gf.Quatd(1)); s.Set(Gf.Vec3d(0.05, 0.05, 0.02)); UsdShade.MaterialBindingAPI.Apply(sp.GetPrim()).Bind(rubber); _label(sp.GetPrim(), "tyre_bulge")
            self.pools["tyre_bulge"].append((sp.GetPrim(), t, o, s, sp.GetVisibilityAttr()))
        for n, g in self.G.items():                          # tyre groove rings + wear band (children of the tyre prim)
            if not n.startswith("wheel_"): continue
            r, hw = g["size"][0], g["size"][1]; gp = []
            for k, zc in enumerate((-hw * 0.5, 0.0, hw * 0.5)):
                ring = M.cylinder_mesh(st, f"/World/car/{n}/groove{k}", r + 0.0006, 0.006); UsdGeom.Xformable(ring).AddTranslateOp().Set(Gf.Vec3d(0, 0, zc))
                UsdShade.MaterialBindingAPI.Apply(ring.GetPrim()).Bind(gr); _label(ring.GetPrim(), "tyre_groove"); gp.append(ring.GetPrim())
            band = M.cylinder_mesh(st, f"/World/car/{n}/wearband", r + 0.0009, hw * 0.85); UsdShade.MaterialBindingAPI.Apply(band.GetPrim()).Bind(wear); _label(band.GetPrim(), "tyre_worn")
            caps = []
            for sgn in (-1, 1):       # faded, dusty, cracked sidewall: the part of a worn tyre you actually see from under the car
                cap = M.cylinder_mesh(st, f"/World/car/{n}/wearcap{'p' if sgn > 0 else 'm'}", r * 0.97, 0.0006); UsdGeom.Xformable(cap).AddTranslateOp().Set(Gf.Vec3d(0, 0, sgn * (hw + 0.0009)))
                UsdShade.MaterialBindingAPI.Apply(cap.GetPrim()).Bind(wear); _label(cap.GetPrim(), "tyre_worn"); UsdGeom.Imageable(cap.GetPrim()).MakeInvisible(); caps.append(cap.GetPrim())
            UsdGeom.Imageable(band.GetPrim()).MakeInvisible(); self.groove[n] = (gp, band.GetPrim(), caps)
        for n, g in self.G.items():                          # bendable parts + worn rotor materials
            if n.startswith(("shock_", "coil_", "lower_arm", "trailing_arm", "front_arm", "rotor_")):
                p = self.stage.GetPrimAtPath(f"/World/car/{n.replace('-', '_')}")
                if p and p.IsValid():
                    ops = UsdGeom.Xformable(p).GetOrderedXformOps(); self.rest[str(p.GetPath())] = (p, ops[1], ops[1].Get(), g)
        # material-swap defects: the PART ITSELF changes look (cannot be hidden if the part is visible)
        self.mat_tyre_worn, self.h_tw = M.textured_material(st, "/World/Looks/tyreWorn", "TyreWorn", tile_m=0.35, tint=(2.4, 2.4, 2.4), metallic=0.0)
        self.mat_oily, self.h_oily = M.textured_material(st, "/World/Looks/oilyShock", "OilStreak", tile_m=0.12, metallic=0.6)
        self.mat_tyre_cut, self.h_tc = M.textured_material(st, "/World/Looks/tyreCut", "TyreCut", tile_m=0.5, tint=(2.2, 2.2, 2.2), metallic=0.0)
        self.mat_tyre_bulge, self.h_tb = M.textured_material(st, "/World/Looks/tyreBulge", "TyreBulge", tile_m=0.4, tint=(2.2, 2.2, 2.2), metallic=0.0)
        self.handles += [self.h_tw, self.h_tc, self.h_tb]; self.orig_mat = {}
        for n_ in self.G:
            if n_.startswith(("wheel_", "shock_")):
                pp = st.GetPrimAtPath(f"/World/car/{n_.replace('-', '_')}")
                if pp and pp.IsValid(): self.orig_mat[str(pp.GetPath())] = UsdShade.MaterialBindingAPI(pp).ComputeBoundMaterial()[0]
        scored, self.h_scored = M.textured_material(st, "/World/Looks/rotorScored", "RotorScored", tile_m=0.5, metallic=0.9)
        smooth, self.h_smooth = M.textured_material(st, "/World/Looks/rotorSmooth", "Metal049A", tile_m=0.3, metallic=None)
        self.mat_scored, self.mat_smooth = scored, smooth
        self.handles += [self.h_scored]

    # ---------------------------------------------------------------- surface sampling
    def _surface(self, g, prefer_bottom=0.7):
        """Random point on a box/cylinder geom surface -> (point, outward normal)."""
        rng = self.rng; lo, hi = self.bbox(g); R = Gf.Rotation(Gf.Quatd(*g["quat"]))
        if g["type"] == "box":
            if rng.random() < prefer_bottom:
                return (rng.uniform(lo[0], hi[0]), rng.uniform(lo[1], hi[1]), lo[2] - 0.0012), (0, 0, -1)
            sx, sy = rng.choice([(1, 0), (-1, 0), (0, 1), (0, -1)])
            if sx: x, y = (hi[0] if sx > 0 else lo[0]) + sx * 0.0012, rng.uniform(lo[1], hi[1])
            else: x, y = rng.uniform(lo[0], hi[0]), (hi[1] if sy > 0 else lo[1]) + sy * 0.0012
            return (x, y, rng.uniform(lo[2], hi[2])), (sx, sy, 0)
        ax = R.TransformDir(Gf.Vec3d(0, 0, 1)); u = Gf.Cross(ax, Gf.Vec3d(0, 0, 1)); u = u.GetNormalized() if u.GetLength() > 1e-3 else Gf.Vec3d(1, 0, 0)
        v = Gf.Cross(ax, u).GetNormalized(); a = rng.uniform(math.pi * 0.6, math.pi * 1.4) if rng.random() < prefer_bottom else rng.uniform(0, 2 * math.pi)
        nrm = u * math.cos(a) + v * math.sin(a); c = Gf.Vec3d(*g["pos"]) + ax * rng.uniform(-g["size"][1], g["size"][1]) * 0.8 + nrm * (g["size"][0] + 0.0012)
        return (c[0], c[1], c[2]), (nrm[0], nrm[1], nrm[2])

    def _put(self, entry, point, normal, cls, spin=True, size=None, gravity=False):
        prim, t, o, s, vis = entry; n = Gf.Vec3d(*normal).GetNormalized(); rot = _align(normal)
        if gravity:        # rotate about the normal so the streak's long axis (local x) runs down the surface
            dn = Gf.Vec3d(0, 0, -1) - n * Gf.Dot(Gf.Vec3d(0, 0, -1), n); lx = rot.TransformDir(Gf.Vec3d(1, 0, 0))
            if dn.GetLength() > 1e-3:
                dn = dn.GetNormalized(); ang = math.degrees(math.atan2(Gf.Dot(Gf.Cross(lx, dn), n), Gf.Dot(lx, dn))); rot = rot * Gf.Rotation(n, ang)
        elif spin: rot = rot * Gf.Rotation(n, self.rng.uniform(0, 360))
        t.Set(Gf.Vec3d(*point)); o.Set(Gf.Quatd(rot.GetQuat())); vis.Set(UsdGeom.Tokens.inherited)
        if size is not None: s.Set(Gf.Vec3d(*size))
        self.active[str(prim.GetPath())] = cls; self.focus[str(prim.GetPath())] = (tuple(point), tuple(normal))

    # ---------------------------------------------------------------- per frame
    def clear(self):
        for pool in self.pools.values():
            for prim, t, o, s, vis in pool: t.Set(Gf.Vec3d(0, 0, -5)); vis.Set(UsdGeom.Tokens.invisible)
        for path, (p, op, q0, g) in self.rest.items(): op.Set(q0)
        for n, (gp, band, caps) in self.groove.items():
            for p in gp: UsdGeom.Imageable(p).MakeVisible()
            UsdGeom.Imageable(band).MakeInvisible()
            for c_ in caps: UsdGeom.Imageable(c_).MakeInvisible()
        for n, g in self.G.items():
            if n.startswith("coil_"):
                p = self.stage.GetPrimAtPath(f"/World/car/{n.replace('-', '_')}")
                if p and p.IsValid(): UsdGeom.Imageable(p).MakeVisible()
            if n.startswith("rotor_"):
                p = self.stage.GetPrimAtPath(f"/World/car/{n}")
                if p and p.IsValid(): UsdShade.MaterialBindingAPI(p).Bind(self.mat_smooth)
        for pth_, m_ in self.orig_mat.items():
            UsdShade.MaterialBindingAPI(self.stage.GetPrimAtPath(pth_)).Bind(m_)
        self.active = {}; self.focus = {}; self.used = {}

    def place(self, kind, name=None, point=None, normal=None, radius=0.03):
        """Place one defect where the camera can see it. Blob kinds / tyre_cut / tyre_bulge / strut_leak: at `point` (world) with surface `normal`, size ~`radius` m.
        tyre_worn / strut_bent / spring_broken / arm_bent / rotor_worn: on the part called `name` (car prim name). Returns True if placed."""
        rng = self.rng
        if point is not None: point = [float(v) for v in point]
        if normal is not None: normal = [float(v) for v in normal]
        radius = float(radius)
        if LOOK2 and point is not None and kind in ("rust", "oil_leak", "tyre_cut") and self._place_look2(kind, point, normal, radius): return True
        if kind in ("oil_leak", "grease", "rust", "tyre_cut", "strut_leak") and point is not None:
            k = self.used.get(kind, 0)
            if k >= len(self.pools[kind]): return False
            self.used[kind] = k + 1; entry = self.pools[kind][k]; n = Gf.Vec3d(*normal).GetNormalized(); f = radius / (0.03 if kind == "tyre_cut" else self.base[str(entry[0].GetPath())])
            self._put(entry, tuple(Gf.Vec3d(*point) + n * 0.0015), tuple(n), kind, gravity=(kind == "strut_leak" or (kind == "oil_leak" and k % 2 == 0)), size=(f, f, 1.0)); return True
        if kind == "tyre_bulge" and point is not None:
            k = self.used.get(kind, 0)
            if k >= len(self.pools[kind]): return False
            self.used[kind] = k + 1; entry = self.pools[kind][k]; n = Gf.Vec3d(*normal).GetNormalized(); r = max(0.025, min(0.07, radius))
            self._put(entry, tuple(Gf.Vec3d(*point) + n * 0.002), tuple(n), kind, size=(r, r, r * 0.4)); return True
        if kind == "tyre_worn" and name in self.groove and self.orig_mat:
            pth = f"/World/car/{name}"; UsdShade.MaterialBindingAPI(self.stage.GetPrimAtPath(pth)).Bind(self._rmat("tyre_worn", self.mat_tyre_worn))
            for p in self.groove[name][0]: UsdGeom.Imageable(p).MakeInvisible()            # bald: no tread grooves
            self.active[pth] = "tyre_worn"; return True
        if kind in ("tyre_cut", "tyre_bulge") and name in self.groove and self.orig_mat and point is None:       # whole-tyre material swap: gouges / blisters (the label box covers the whole tyre)
            pth = f"/World/car/{name}"; UsdShade.MaterialBindingAPI(self.stage.GetPrimAtPath(pth)).Bind(self._rmat(kind, self.mat_tyre_cut if kind == "tyre_cut" else self.mat_tyre_bulge))
            self.active[pth] = kind; return True
        if kind == "strut_leak" and name and self.orig_mat:
            pth = f"/World/car/{name}"
            if pth not in self.orig_mat: return False
            UsdShade.MaterialBindingAPI(self.stage.GetPrimAtPath(pth)).Bind(self.mat_oily); self.active[pth] = "strut_leak"; return True
        if kind == "tyre_worn":
            if name not in self.groove: return False
            gp, band, caps = self.groove[name]
            for p in gp: UsdGeom.Imageable(p).MakeInvisible()
            UsdGeom.Imageable(band).MakeVisible(); self.active[str(band.GetPath())] = "tyre_worn"
            for c_ in caps: UsdGeom.Imageable(c_).MakeVisible(); self.active[str(c_.GetPath())] = "tyre_worn"
            return True
        pth = f"/World/car/{name}"
        if pth not in self.rest: return False
        p, op, q0, g = self.rest[pth]
        if kind == "rotor_worn": UsdShade.MaterialBindingAPI(p).Bind(self._rmat("rotor_worn", self.mat_scored))
        else:
            ang = rng.uniform(6, 14) if kind != "arm_bent" else rng.uniform(5, 11); axis = Gf.Vec3d(rng.uniform(-1, 1), rng.uniform(-1, 1), rng.uniform(-0.3, 0.3)).GetNormalized()
            op.Set(Gf.Quatd((Gf.Rotation(axis, ang) * Gf.Rotation(Gf.Quatd(q0))).GetQuat()))
        self.active[pth] = kind; return True

    def _rmat(self, kind, default):
        """A random real-photo material for this defect type, or the procedural one if none were built."""
        pool = self.real.get(kind); return self.rng.choice(pool) if pool else default

    def _take(self, kind):
        k = self.used.get(kind, 0)
        if k >= len(self.pools[kind]): return None
        self.used[kind] = k + 1; return self.pools[kind][k]

    def _place_look2(self, kind, point, normal, radius):
        """Version 2 defects: rust = a main ragged patch + satellites; oil = matte grime halo + glossy core + a drip streak running down; tyre_cut = a cluster of fine cracks."""
        rng = self.rng; n = Gf.Vec3d(*normal).GetNormalized(); p = Gf.Vec3d(*point)
        t1 = Gf.Cross(n, Gf.Vec3d(0, 0, 1)); t1 = t1.GetNormalized() if t1.GetLength() > 1e-3 else Gf.Vec3d(1, 0, 0); t2 = Gf.Cross(n, t1).GetNormalized()
        down = Gf.Vec3d(0, 0, -1) - n * Gf.Dot(Gf.Vec3d(0, 0, -1), n); down = down.GetNormalized() if down.GetLength() > 0.3 else t1
        def put(entry, c, rad, cls, gravity=False, off=0.0015):
            f = rad / (0.03 if kind == "tyre_cut" else self.base[str(entry[0].GetPath())]); self._put(entry, tuple(c + n * off), tuple(n), cls, gravity=gravity, size=(f, f, 1.0))
        if kind == "rust":
            e = self._take("rust")
            if e is None: return False
            put(e, p, radius, "rust")
            for _ in range(rng.randint(2, 5)):
                e = self._take("rust")
                if e is None: break
                put(e, p + t1 * rng.uniform(-1.3, 1.3) * radius + t2 * rng.uniform(-1.3, 1.3) * radius, radius * rng.uniform(0.25, 0.65), "rust", off=0.0018)
            return True
        if kind == "oil_leak":
            h, core = self._take("oil_halo"), self._take("oil_leak")
            if core is None: return False
            if h is not None: put(h, p, radius * 1.9, "oil_leak", off=0.0012)
            put(core, p, radius, "oil_leak", gravity=False, off=0.0016)
            for j in range(rng.randint(1, 3)):                                    # drips running down from the core
                d = self._take("oil_leak")
                if d is None: break
                put(d, p + down * radius * rng.uniform(1.2, 2.4) + t1 * rng.uniform(-0.6, 0.6) * radius, radius * rng.uniform(0.3, 0.55), "oil_leak", gravity=True, off=0.0018)
            return True
        if kind == "tyre_cut":
            for _ in range(rng.randint(3, 6)):
                e = self._take("tyre_cut")
                if e is None: break
                put(e, p + t1 * rng.uniform(-1.0, 1.0) * radius * 1.5 + t2 * rng.uniform(-1.0, 1.0) * radius * 1.5, radius * rng.uniform(0.4, 1.0), "tyre_cut", off=0.0014)
            return True
        return False

    def apply(self, want=None, near=None):
        """Show a random set of defects. `want` = list of types (default: random 0-3 types). Returns {prim path: class} for this frame."""
        rng = self.rng; self.clear()
        def nf(lst, r=0.55):          # keep candidates within r of the point the camera is looking at (near = (x, y)); fall back to all
            if near is None or not lst: return lst
            k = [g for g in lst if math.hypot(g["pos"][0] - near[0], g["pos"][1] - near[1]) < r]
            return k or lst
        types = want if want is not None else rng.sample(TYPES, rng.choice([0, 1, 1, 2, 2, 3]))
        low = [g for g in self.G.values() if self.bbox(g)[0][2] < 0.34 and not g["name"].startswith(("wheel_", "spare")) and not g["name"].startswith("rust")]
        by = lambda *keys: [g for g in self.G.values() if g["name"].startswith(keys)]
        low = nf(low)
        for kind in types:
            if kind in ("oil_leak", "grease", "rust"):
                hosts = {"oil_leak": nf(by("transmission_pan", "engine_undercover", "rear_diff", "front_crossmember", "steering_rack", "driveshaft")) or low,
                         "grease": nf(by("lower_arm", "trailing_arm", "front_arm", "driveshaft", "lateral_link", "tie_rod")) or low, "rust": low}[kind]
                for entry in rng.sample(self.pools[kind], rng.randint(1, min(4, len(self.pools[kind])))):
                    pt, nr = self._surface(rng.choice(hosts)); self._put(entry, pt, nr, kind, gravity=(kind == "oil_leak" and entry[0].GetName().endswith(tuple('02468'))))
            elif kind == "tyre_cut" or kind == "tyre_bulge":
                tyres = nf(by("wheel_", "spare"), 1.1); entry = rng.choice(self.pools[kind])
                g = rng.choice(tyres); ax = Gf.Rotation(Gf.Quatd(*g["quat"])).TransformDir(Gf.Vec3d(0, 0, 1)); side = rng.choice([-1, 1]); r = g["size"][0]
                u = Gf.Cross(ax, Gf.Vec3d(0, 0, 1)); u = u.GetNormalized() if u.GetLength() > 1e-3 else Gf.Vec3d(1, 0, 0); v = Gf.Cross(ax, u).GetNormalized(); a = rng.uniform(0, 2 * math.pi)
                p = Gf.Vec3d(*g["pos"]) + ax * side * (g["size"][1] + 0.001) + (u * math.cos(a) + v * math.sin(a)) * r * rng.uniform(0.35, 0.9)
                self._put(entry, (p[0], p[1], p[2]), (ax[0] * side, ax[1] * side, ax[2] * side), kind)
            elif kind == "tyre_worn":
                for n in rng.sample(sorted(self.groove, key=lambda n: math.hypot(self.G[n]["pos"][0] - near[0], self.G[n]["pos"][1] - near[1]) if near else 0)[:2], 1):
                    gp, band, caps = self.groove[n]
                    for p in gp: UsdGeom.Imageable(p).MakeInvisible()
                    UsdGeom.Imageable(band).MakeVisible(); self.active[str(band.GetPath())] = "tyre_worn"; self.focus[str(band.GetPath())] = (tuple(self.G[n]["pos"]), (0, 1 if self.G[n]["pos"][1] > 0 else -1, 0))
            elif kind == "strut_leak":
                shocks = nf(by("shock_"), 0.9)
                for entry in rng.sample(self.pools[kind], rng.randint(1, 3)):
                    g = rng.choice(shocks); pt, nr = self._surface(g, prefer_bottom=0.0); self._put(entry, pt, nr, kind, gravity=True)
            elif kind in ("strut_bent", "spring_broken", "arm_bent", "rotor_worn"):
                keys = {"strut_bent": ("shock_",), "spring_broken": ("coil_",), "arm_bent": ("lower_arm", "trailing_arm", "front_arm"), "rotor_worn": ("rotor_",)}[kind]
                cand = [pth for pth, (p, op, q0, g) in self.rest.items() if g["name"].startswith(keys)]
                if near is not None and cand:
                    k = [c for c in cand if math.hypot(self.rest[c][3]["pos"][0] - near[0], self.rest[c][3]["pos"][1] - near[1]) < 0.7]; cand = k or cand
                if not cand: continue
                for pth in rng.sample(cand, rng.randint(1, min(2, len(cand)))):
                    p, op, q0, g = self.rest[pth]
                    if kind == "rotor_worn":
                        UsdShade.MaterialBindingAPI(p).Bind(self._rmat("rotor_worn", self.mat_scored))
                    else:
                        ang = rng.uniform(6, 14) if kind != "arm_bent" else rng.uniform(5, 11); axis = Gf.Vec3d(rng.uniform(-1, 1), rng.uniform(-1, 1), rng.uniform(-0.3, 0.3)).GetNormalized()
                        op.Set(Gf.Quatd((Gf.Rotation(axis, ang) * Gf.Rotation(Gf.Quatd(q0))).GetQuat()))
                        if kind == "spring_broken":                       # a missing coil makes a visible gap
                            sib = [q for q in self.rest if q != pth and self.rest[q][3]["name"].startswith("coil_") and self.rest[q][3]["name"][:-1] == g["name"][:-1]]
                            if sib: UsdGeom.Imageable(self.rest[rng.choice(sib)][0]).MakeInvisible()
                    self.active[pth] = kind; self.focus[pth] = (tuple(g["pos"]), (0, 0, -1))
        return dict(self.active)
