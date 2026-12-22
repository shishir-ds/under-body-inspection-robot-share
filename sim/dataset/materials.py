"""Textured PBR materials and UV-mapped meshes for the underbody scene (runs inside Isaac Sim's Python; needs pxr).
Textures: free CC0 ambientCG sets fetched by sim/dataset/textures_procedural.py into <OUT_HOST>/textures (mounted at /output/textures).
UsdGeom.Cube/Cylinder have no UVs, so parts are built as meshes whose `st` primvar is in METRES; the material scales st by 1/tile_m,
so texel size is the same on every part, whatever its size."""
import math, os
from pxr import Gf, Sdf, UsdGeom, UsdShade, Vt

TEX_ROOT = "/output/textures"


def _tex(stage, mat_path, name, file, st_out, colorspace, scale=None, bias=None, wrap="repeat"):
    t = UsdShade.Shader.Define(stage, f"{mat_path}/{name}")
    t.CreateIdAttr("UsdUVTexture")
    t.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(file))
    t.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set(colorspace)
    t.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set(wrap); t.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set(wrap)
    t.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(st_out)
    if scale is not None: t.CreateInput("scale", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(*scale))
    if bias is not None: t.CreateInput("bias", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(*bias))
    return t


def textured_material(stage, path, set_id, tile_m=0.5, tint=(1.0, 1.0, 1.0), metallic=None, rough_scale=1.0, normal_strength=1.0):
    """UsdPreviewSurface driven by the maps of texture set `set_id`. Returns (material, handles) where handles lets
    domain randomisation change tint / roughness later: handles['color'], handles['rough'] are the UsdUVTexture shaders."""
    d = f"{TEX_ROOT}/{set_id}/{set_id}_1K-JPG"
    m = UsdShade.Material.Define(stage, path); sh = UsdShade.Shader.Define(stage, f"{path}/surf"); sh.CreateIdAttr("UsdPreviewSurface")
    rd = UsdShade.Shader.Define(stage, f"{path}/st"); rd.CreateIdAttr("UsdPrimvarReader_float2"); rd.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
    tr = UsdShade.Shader.Define(stage, f"{path}/tile"); tr.CreateIdAttr("UsdTransform2d")
    tr.CreateInput("in", Sdf.ValueTypeNames.Float2).ConnectToSource(rd.ConnectableAPI(), "result"); tr.CreateInput("scale", Sdf.ValueTypeNames.Float2).Set(Gf.Vec2f(1 / tile_m, 1 / tile_m))
    st_out = tr.CreateOutput("result", Sdf.ValueTypeNames.Float2)
    col = _tex(stage, path, "color", f"{d}_Color.jpg", st_out, "sRGB", scale=(*tint, 1.0))
    rgh = _tex(stage, path, "rough", f"{d}_Roughness.jpg", st_out, "raw", scale=(rough_scale,) * 3 + (1.0,))
    nrm = _tex(stage, path, "normal", f"{d}_NormalGL.jpg", st_out, "raw", scale=(2 * normal_strength, 2 * normal_strength, 2, 1), bias=(-normal_strength, -normal_strength, -1, 0))
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(col.CreateOutput("rgb", Sdf.ValueTypeNames.Float3))
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).ConnectToSource(rgh.CreateOutput("r", Sdf.ValueTypeNames.Float))
    sh.CreateInput("normal", Sdf.ValueTypeNames.Normal3f).ConnectToSource(nrm.CreateOutput("rgb", Sdf.ValueTypeNames.Float3))
    if metallic is None and os.path.exists(f"{d}_Metalness.jpg"):
        mt = _tex(stage, path, "metal", f"{d}_Metalness.jpg", st_out, "raw"); sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).ConnectToSource(mt.CreateOutput("r", Sdf.ValueTypeNames.Float))
    else: sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(0.0 if metallic is None else metallic))
    m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    return m, dict(color=col, rough=rgh, surf=sh, tint=tint, rough_scale=rough_scale)


def plain_material(stage, path, color, metallic=0.0, roughness=0.5):
    """Untextured material (oil, grease, dark stains, ...)."""
    m = UsdShade.Material.Define(stage, path); sh = UsdShade.Shader.Define(stage, f"{path}/surf"); sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(metallic)); sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(roughness))
    m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
    return m, dict(surf=sh, color=None, rough=None, tint=color, rough_scale=1.0)


def _mesh(stage, path, pts, counts, idx, st, normals=None):
    m = UsdGeom.Mesh.Define(stage, path)
    m.CreatePointsAttr(Vt.Vec3fArray(pts)); m.CreateFaceVertexCountsAttr(counts); m.CreateFaceVertexIndicesAttr(idx); m.CreateSubdivisionSchemeAttr("none")
    pv = UsdGeom.PrimvarsAPI(m).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.faceVarying); pv.Set(Vt.Vec2fArray(st))
    if normals is not None: m.CreateNormalsAttr(Vt.Vec3fArray(normals)); m.SetNormalsInterpolation(UsdGeom.Tokens.faceVarying)
    return m


def box_mesh(stage, path, hx, hy, hz):
    """Box with half-extents (hx,hy,hz); one quad per face, st in metres, flat normals."""
    P = lambda sx, sy, sz: Gf.Vec3f(sx * hx, sy * hy, sz * hz)
    faces = [  # (normal, 4 corners CCW seen from outside, (u axis index, v axis index))
        ((1, 0, 0), [(1, -1, -1), (1, 1, -1), (1, 1, 1), (1, -1, 1)], (1, 2)), ((-1, 0, 0), [(-1, 1, -1), (-1, -1, -1), (-1, -1, 1), (-1, 1, 1)], (1, 2)),
        ((0, 1, 0), [(1, 1, -1), (-1, 1, -1), (-1, 1, 1), (1, 1, 1)], (0, 2)), ((0, -1, 0), [(-1, -1, -1), (1, -1, -1), (1, -1, 1), (-1, -1, 1)], (0, 2)),
        ((0, 0, 1), [(-1, -1, 1), (1, -1, 1), (1, 1, 1), (-1, 1, 1)], (0, 1)), ((0, 0, -1), [(-1, 1, -1), (1, 1, -1), (1, -1, -1), (-1, -1, -1)], (0, 1))]
    pts, st, nrm, idx = [], [], [], []
    for n, cs, (ua, va) in faces:
        for c in cs:
            p = P(*c); pts.append(p); st.append(Gf.Vec2f(p[ua], p[va])); nrm.append(Gf.Vec3f(*n)); idx.append(len(idx))
    return _mesh(stage, path, pts, [4] * 6, idx, st, nrm)


def cylinder_mesh(stage, path, r, half, n=64):
    """n-sided cylinder along z. Barrel: st=(arc length, z) in metres; caps: st=(x,y). Smooth barrel normals, flat cap normals."""
    ang = [2 * math.pi * i / n for i in range(n + 1)]
    pts, st, nrm, counts, idx = [], [], [], [], []
    def add(p, uv, nn): pts.append(p); st.append(uv); nrm.append(nn); idx.append(len(idx))
    for i in range(n):
        a0, a1 = ang[i], ang[i + 1]; c0, s0, c1, s1 = math.cos(a0), math.sin(a0), math.cos(a1), math.sin(a1)
        add(Gf.Vec3f(r * c0, r * s0, -half), Gf.Vec2f(r * a0, -half), Gf.Vec3f(c0, s0, 0)); add(Gf.Vec3f(r * c1, r * s1, -half), Gf.Vec2f(r * a1, -half), Gf.Vec3f(c1, s1, 0))
        add(Gf.Vec3f(r * c1, r * s1, half), Gf.Vec2f(r * a1, half), Gf.Vec3f(c1, s1, 0)); add(Gf.Vec3f(r * c0, r * s0, half), Gf.Vec2f(r * a0, half), Gf.Vec3f(c0, s0, 0)); counts.append(4)
    for z, nz, order in ((half, 1, 1), (-half, -1, -1)):
        for i in range(n)[::order]:
            a = ang[i]; add(Gf.Vec3f(r * math.cos(a), r * math.sin(a), z), Gf.Vec2f(r * math.cos(a), r * math.sin(a)), Gf.Vec3f(0, 0, nz))
        counts.append(n)
    return _mesh(stage, path, pts, counts, idx, st, nrm)


def blob_mesh(stage, path, rng, radius, elong=1.0, n=56, rough=0.35, ragged=False):
    """Irregular flat blob in the local xy plane (normal +z), for stains, leaks, rust patches. st in metres. Lobed radius gives a natural outline."""
    ph = [rng.uniform(0, 6.28) for _ in range(3)]; amp = [rng.uniform(0.04, 0.15) * rough / 0.35 / (k + 1) for k in range(3)]
    if ragged:        # fractal outline: many harmonics, crusty ragged edge like real rust
        n = max(n, 96); ks = list(range(2, 15)); ph = [rng.uniform(0, 6.28) for _ in ks]; amp = [rng.uniform(0.5, 1.0) * 0.32 / (k ** 0.9) for k in ks]
    else: ks = [2, 3, 4]
    pts, st, counts, idx = [Gf.Vec3f(0, 0, 0)], [Gf.Vec2f(0, 0)], [], []
    for i in range(n):
        a = 2 * math.pi * i / n; rr = radius * max(0.35, 1 + sum(amp[i] * math.sin(ks[i] * a + ph[i]) for i in range(len(ks))))
        p = Gf.Vec3f(rr * math.cos(a) * elong, rr * math.sin(a), 0); pts.append(p)
    fidx, fst, fcounts = [], [], []
    for i in range(n):
        for j in (0, 1 + i, 1 + (i + 1) % n): fidx.append(j); fst.append(Gf.Vec2f(pts[j][0], pts[j][1]))
        fcounts.append(3)
    m = UsdGeom.Mesh.Define(stage, path); m.CreatePointsAttr(Vt.Vec3fArray(pts)); m.CreateFaceVertexCountsAttr(fcounts); m.CreateFaceVertexIndicesAttr(fidx); m.CreateSubdivisionSchemeAttr("none")
    pv = UsdGeom.PrimvarsAPI(m).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.faceVarying); pv.Set(Vt.Vec2fArray(fst))
    m.CreateDoubleSidedAttr(True)
    return m


def sphere_mesh(stage, path, nlat=14, nlon=28):
    """Unit sphere as a mesh (smooth normals). The renderer's instance labelling skips implicit UsdGeom.Sphere prims but handles meshes."""
    pts, st, nrm, counts, idx = [], [], [], [], []
    def v(i, j):
        th, ph = math.pi * i / nlat, 2 * math.pi * j / nlon; return Gf.Vec3f(math.sin(th) * math.cos(ph), math.sin(th) * math.sin(ph), math.cos(th))
    def add(p):
        pts.append(p); nrm.append(p); st.append(Gf.Vec2f(p[0], p[1])); idx.append(len(idx))
    for i in range(nlat):
        for j in range(nlon):
            for (a, b) in ((i, j), (i, j + 1), (i + 1, j + 1), (i + 1, j)): add(v(a, b))
            counts.append(4)
    m = _mesh(stage, path, pts, counts, idx, st, nrm); m.CreateDoubleSidedAttr(True)      # render both faces: winding / culling must not hide it
    return m
