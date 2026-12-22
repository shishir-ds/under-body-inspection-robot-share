"""Sum the physics:mass authored in a converted robot USD and compare with the URDF <mass> values. Headless app, no rendering.
Run: sim/container/run_in_container.sh sim/scene/check_usd_mass.py [usd path]"""
import sys, re, glob, os
sys.stdout.reconfigure(line_buffering=True)
from isaacsim import SimulationApp
app = SimulationApp({"headless": True})
from pxr import Usd, UsdPhysics
usd = sys.argv[1] if len(sys.argv) > 1 else sorted(glob.glob("/output/crawler_v4_usd/*/crawler_v4.usda"), key=os.path.getmtime)[-1]
urdf = open("/robot/crawler_v4/model/crawler_v4.urdf").read()
urdf_m = {m.group(1): float(m.group(2)) for m in re.finditer(r'<link name="([^"]+)">\s*<inertial>.*?<mass value="([^"]+)"', urdf, re.S)}
st = Usd.Stage.Open(usd); tot = 0.0; rows = []
for p in st.Traverse():
    if p.HasAPI(UsdPhysics.MassAPI):
        m = UsdPhysics.MassAPI(p); mv = m.GetMassAttr().Get(); d = m.GetDensityAttr().Get()
        rows.append((p.GetName(), mv, d)); tot += mv or 0
print("usd:", usd); print(f"sum of authored mass {tot:.2f} kg over {len(rows)} bodies; URDF total {sum(urdf_m.values()):.2f} kg")
for n, mv, d in rows:
    u = urdf_m.get(n)
    flag = "" if (u is not None and mv and abs(mv - u) < 1e-3) else "  <-- differs"
    print(f"  {n:28s} usd mass {mv!s:>10} density {d!s:>8} urdf {u!s:>8}{flag}")

app.close()
