"""Browser joint-slider viewer for crawler_v4.urdf using viser + yourdfpy.

Run:  python3 view_viser.py
Then open the printed http://localhost:8080 URL. Each actuated joint gets a
slider; the mimic joint on the second telescope stage follows automatically.
"""
import time
from pathlib import Path

import numpy as np
import viser
from viser.extras import ViserUrdf

URDF = Path(__file__).resolve().parents[1] / "model" / "crawler_v4.urdf"


def main():
    server = viser.ViserServer()
    server.scene.add_grid("/grid", width=2.0, height=2.0)

    viser_urdf = ViserUrdf(server, urdf_or_path=URDF, root_node_name="/robot")

    # One slider per actuated joint, defaulting to the lower limit (folded).
    limits = viser_urdf.get_actuated_joint_limits()
    sliders = []
    initial = []
    with server.gui.add_folder("Joints"):
        for name, (lo, hi) in limits.items():
            lo = -np.pi if lo is None else lo
            hi = np.pi if hi is None else hi
            start = float(lo)
            s = server.gui.add_slider(
                name, min=float(lo), max=float(hi),
                step=(hi - lo) / 200 or 0.01, initial_value=start,
            )
            sliders.append(s)
            initial.append(start)
            s.on_update(lambda _: update())

    def update():
        viser_urdf.update_cfg(np.array([s.value for s in sliders]))

    reset = server.gui.add_button("Reset (folded)")

    @reset.on_click
    def _(_):
        for s, v in zip(sliders, initial):
            s.value = v
        update()

    update()
    print(f"\nActuated joints ({len(sliders)}): {[s.label for s in sliders]}")
    print("Viewer running. Open the URL above. Ctrl-C to stop.\n")
    while True:
        time.sleep(1.0)


if __name__ == "__main__":
    main()
