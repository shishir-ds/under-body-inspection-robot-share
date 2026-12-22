"""XUV700-style car underbody for the MuJoCo inspect scene.

Modelled from a real underbody walk-around video (not photogrammetry - the
layout and proportions are matched by hand). Front-to-rear it has: a front
engine undercover / skid plate and subframe with lower control arms; a flat
floor pan with a raised central tunnel, heat-shield panels, the exhaust pipe
+ muffler, and longitudinal brake/fuel lines; rocker sills down each side; and
at the rear a cross-member, coil-spring multi-link suspension, the fuel tank,
and the spare-tyre well. Four wheels sit at the corners for context.

Everything is static and collides with the robot (contype 1; robot links are
0). Returns {rust_spot_name: (x, y, z_bottom)} - z_bottom is the surface the
probe presses up against. All dimensions in metres; edit the block below for a
different vehicle. x = front(-)->rear(+), y = left(+)/right(-), z = up.
"""
import mujoco

# ---- XUV700-ish dimensions (metres) ----
CLEARANCE = 0.30          # floor-pan bottom above the ground (arm-reachable band)
LOW = 0.21                # lowest hanging parts (exhaust/subframe) - robot drives under
WHEELBASE = 2.75
TRACK = 1.60              # wheel centre-to-centre
BODY_L, BODY_HW = 4.00, 0.85   # modelled underbody length and half-width
TUNNEL_HW = 0.11          # central tunnel half-width

BOX = mujoco.mjtGeom.mjGEOM_BOX
CYL = mujoco.mjtGeom.mjGEOM_CYLINDER
AXIS_X = (0.7071, 0, 0.7071, 0)   # cylinder z-axis -> +x (runs front-rear)
AXIS_Y = (0.7071, -0.7071, 0, 0)  # cylinder z-axis -> +y (runs side-side)

# materials (kept fairly light so the flat MuJoCo shading stays legible)
BODY = (0.50, 0.52, 0.54, 1.0)    # painted floor pan
ALUM = (0.74, 0.75, 0.78, 1.0)    # skid plate / engine undercover
SHIELD = (0.80, 0.81, 0.83, 1.0)  # heat-shield foil
METAL = (0.60, 0.62, 0.66, 1.0)   # subframe / arms
BLACK = (0.26, 0.26, 0.29, 1.0)   # springs, bushings, tank
RUBBER = (0.16, 0.16, 0.17, 1.0)  # tyres
LINE = (0.70, 0.72, 0.40, 1.0)    # brake/fuel lines
RUST = (0.66, 0.31, 0.12, 1.0)    # rust-prone spots
ROTOR = (0.72, 0.73, 0.75, 1.0)   # brake disc
CALIPER = (0.72, 0.18, 0.12, 1.0) # brake caliper (painted red)
SPRING = (0.34, 0.42, 0.60, 1.0)  # coil spring (spring-steel blue)
CABLE = (0.20, 0.20, 0.22, 1.0)   # p-brake / harness cables
HOSE = (0.18, 0.18, 0.20, 1.0)    # brake hoses
MOUNT = (0.30, 0.26, 0.24, 1.0)   # rubber body mounts / bushings
GOLD = (0.62, 0.52, 0.30, 1.0)    # cat / heat-treated parts


def _g(w, name, gtype, size, pos, quat=None, rgba=METAL):
    g = w.add_geom(type=gtype, size=list(size), pos=list(pos), rgba=list(rgba))
    if quat is not None:
        g.quat = list(quat)
    g.name = name
    g.contype, g.conaffinity = 1, 1
    return g


def _coil(w, name, x, y, z0, z1, n=6, r=0.055):
    """A coil spring drawn as a stack of thin rings between z0 and z1."""
    for i in range(n):
        z = z0 + (z1 - z0) * i / (n - 1)
        _g(w, f"{name}_{i}", CYL, [r, 0.006], [x, y, z], rgba=SPRING)


def add_underbody(spec, clearance=CLEARANCE):
    w = spec.worldbody
    C = clearance
    xf, xr = -BODY_L / 2, BODY_L / 2          # front, rear x extents

    # ---- floor pan (main body-in-white) ----
    _g(w, "floor_pan", BOX, [BODY_L / 2, BODY_HW, 0.008], [0, 0, C + 0.008], rgba=BODY)
    # raised central tunnel (runs the length, sits a touch below the pan)
    _g(w, "center_tunnel", BOX, [BODY_L / 2 - 0.3, TUNNEL_HW, 0.03],
       [0.1, 0, C - 0.02], rgba=BODY)
    # heat-shield panels over the tunnel (foil look)
    for i, x in enumerate((-0.4, 0.2, 0.8)):
        _g(w, f"heat_shield_{i}", BOX, [0.28, TUNNEL_HW + 0.01, 0.004],
           [x, 0, C - 0.045], rgba=SHIELD)

    # ---- front: engine undercover / skid plate + subframe ----
    _g(w, "engine_undercover", BOX, [0.55, 0.55, 0.01], [xf + 0.6, 0, C - 0.03], rgba=ALUM)
    _g(w, "front_crossmember", BOX, [0.04, 0.62, 0.035], [xf + 0.95, 0, LOW + 0.03], rgba=METAL)
    for s in (+1, -1):                         # front lower control arms
        _g(w, f"front_arm_{s}", BOX, [0.22, 0.05, 0.03],
           [xf + 0.95, s * 0.45, LOW + 0.02], rgba=METAL)

    # ---- exhaust: pipe down the tunnel into the muffler at the rear ----
    _g(w, "exhaust_pipe", CYL, [0.025, (BODY_L / 2 - 0.5)],
       [0.0, -0.06, C - 0.055], AXIS_X, METAL)
    _g(w, "muffler", CYL, [0.075, 0.22], [xr - 0.55, -0.12, C - 0.06], AXIS_X, METAL)
    _g(w, "tailpipe", CYL, [0.022, 0.15], [xr - 0.1, -0.25, C - 0.05], AXIS_X, METAL)

    # ---- longitudinal brake + fuel lines along the pan ----
    for i, y in enumerate((0.12, 0.16)):
        _g(w, f"line_{i}", CYL, [0.006, BODY_L / 2 - 0.4], [0.0, y, C - 0.004], AXIS_X, LINE)

    # ---- rocker sills down each side ----
    for s in (+1, -1):
        _g(w, f"rocker_{'L' if s > 0 else 'R'}", BOX, [BODY_L / 2 - 0.4, 0.04, 0.05],
           [0, s * (BODY_HW - 0.02), C - 0.03], rgba=BODY)

    # ---- fuel tank (mid-rear, offset) ----
    _g(w, "fuel_tank", BOX, [0.30, 0.34, 0.07], [0.5, 0.22, C - 0.05], rgba=BLACK)

    # ---- rear: cross-member, coil-spring multi-link suspension ----
    _g(w, "rear_crossmember", BOX, [0.05, 0.66, 0.04], [xr - 0.55, 0, LOW + 0.05], rgba=METAL)
    for s in (+1, -1):
        _g(w, f"coil_spring_{s}", CYL, [0.055, 0.09], [xr - 0.55, s * 0.5, LOW + 0.12], rgba=BLACK)
        _g(w, f"trailing_arm_{s}", BOX, [0.28, 0.05, 0.03], [xr - 0.8, s * 0.5, LOW + 0.04], rgba=METAL)
        _g(w, f"lateral_link_{s}", CYL, [0.02, 0.30], [xr - 0.55, s * 0.25, LOW + 0.02], AXIS_Y, METAL)

    # ---- spare-tyre well + spare at the very rear ----
    _g(w, "spare_well", CYL, [0.34, 0.015], [xr - 0.2, 0.0, C + 0.0], rgba=BODY)
    _g(w, "spare_tyre", CYL, [0.32, 0.09], [xr - 0.2, 0.0, C - 0.09], rgba=RUBBER)

    # ---- four wheels at the corners (context; robot works between them) ----
    # Wheel centre sits at the wheel radius so the tyre rests ON the ground
    # (bottom at z=0), like the robot's wheels - not sunk below the floor. Each
    # corner also gets a brake disc + caliper and a strut/coil + lower arm, all
    # inboard of the tyre where the robot's sensors would see them.
    WHEEL_R = 0.34
    yw = TRACK / 2                       # tyre centreline
    for sx, lbl in ((-WHEELBASE / 2, "front"), (WHEELBASE / 2, "rear")):
        for s in (+1, -1):
            side = "L" if s > 0 else "R"
            _g(w, f"wheel_{lbl}_{side}", CYL, [WHEEL_R, 0.11],
               [sx, s * yw, WHEEL_R], AXIS_Y, RUBBER)
            yi = s * (yw - 0.14)         # inboard face of the wheel
            # brake disc (rotor), coaxial with the wheel
            _g(w, f"rotor_{lbl}_{side}", CYL, [0.16, 0.012], [sx, yi, WHEEL_R], AXIS_Y, ROTOR)
            # caliper clamping the rotor at the trailing-top edge
            _g(w, f"caliper_{lbl}_{side}", BOX, [0.05, 0.035, 0.07],
               [sx - 0.06, yi, WHEEL_R + 0.11], rgba=CALIPER)
            # lower control arm from the subframe out to the hub
            _g(w, f"lower_arm_{lbl}_{side}", BOX, [0.05, 0.20, 0.025],
               [sx, s * (yw - 0.28), WHEEL_R - 0.10], rgba=METAL)
            # coil spring sitting on the lower arm (visible from below), and the
            # shock/strut running up through it into the body
            cy = s * (yw - 0.30)
            _coil(w, f"coil_{lbl}_{side}", sx, cy, WHEEL_R - 0.10, C + 0.02)
            _g(w, f"shock_{lbl}_{side}", CYL, [0.022, 0.12],
               [sx, cy, (WHEEL_R - 0.10 + C) / 2 + 0.02], rgba=BLACK)

    fax, rax, yw = -WHEELBASE / 2, WHEELBASE / 2, TRACK / 2

    # ---- exhaust: catalytic converter + resonator + hangers ----
    _g(w, "catalytic_converter", CYL, [0.05, 0.11], [xf + 1.15, -0.06, C - 0.065], AXIS_X, GOLD)
    _g(w, "resonator", CYL, [0.06, 0.14], [0.95, -0.08, C - 0.058], AXIS_X, METAL)
    for i, x in enumerate((-0.6, 0.4, rax - 0.9)):
        _g(w, f"exhaust_hanger_{i}", BOX, [0.01, 0.012, 0.025], [x, -0.06, C - 0.028], rgba=MOUNT)

    # ---- drivetrain (AWD-style): propshaft, rear diff, CV half-axles, trans pan ----
    _g(w, "driveshaft", CYL, [0.022, 0.6], [0.1, 0.04, C - 0.05], AXIS_X, METAL)
    _g(w, "rear_diff", BOX, [0.11, 0.12, 0.09], [rax, 0, WHEEL_R - 0.02], rgba=METAL)
    _g(w, "transmission_pan", BOX, [0.16, 0.18, 0.05], [fax + 0.45, 0, C - 0.06], rgba=METAL)
    for sx in (fax, rax):
        for s in (+1, -1):
            _g(w, f"cv_axle_{int(sx)}_{s}", CYL, [0.02, 0.33], [sx, s * 0.38, WHEEL_R - 0.03], AXIS_Y, METAL)

    # ---- steering: rack + tie rods ----
    _g(w, "steering_rack", BOX, [0.04, 0.52, 0.03], [fax + 0.2, 0, LOW + 0.09], rgba=METAL)
    for s in (+1, -1):
        _g(w, f"tie_rod_{s}", CYL, [0.012, 0.22], [fax + 0.2, s * 0.52, LOW + 0.09], AXIS_Y, METAL)

    # ---- anti-roll (sway) bars + drop links, front and rear ----
    for sx, lbl in ((fax + 0.25, "front"), (rax - 0.25, "rear")):
        _g(w, f"sway_bar_{lbl}", CYL, [0.015, 0.60], [sx, 0, LOW + 0.045], AXIS_Y, METAL)
        for s in (+1, -1):
            _g(w, f"sway_link_{lbl}_{s}", CYL, [0.009, 0.06], [sx, s * 0.55, LOW + 0.1], rgba=METAL)

    # ---- brakes: ABS sensors, flexible hoses, parking-brake cables ----
    for sx in (fax, rax):
        for s in (+1, -1):
            _g(w, f"abs_sensor_{int(sx)}_{s}", BOX, [0.015, 0.02, 0.025],
               [sx + 0.05, s * (yw - 0.16), WHEEL_R + 0.05], rgba=CABLE)
            _g(w, f"brake_hose_{int(sx)}_{s}", CYL, [0.007, 0.08],
               [sx - 0.05, s * (yw - 0.20), WHEEL_R + 0.06], rgba=HOSE)
    for s in (+1, -1):
        _g(w, f"pbrake_cable_{s}", CYL, [0.006, 0.7], [0.5, s * 0.4, C - 0.015], AXIS_X, CABLE)

    # ---- structure: body mounts, jack points, tow hooks, bumper beams ----
    for i, x in enumerate((xf + 0.4, -0.3, 0.6, xr - 0.4)):
        for s in (+1, -1):
            _g(w, f"body_mount_{i}_{s}", CYL, [0.03, 0.02], [x, s * (BODY_HW - 0.06), C - 0.015], rgba=MOUNT)
    for i, x in enumerate((fax + 0.2, rax - 0.2)):     # jack points on the sills
        for s in (+1, -1):
            _g(w, f"jack_point_{i}_{s}", BOX, [0.03, 0.015, 0.02], [x, s * (BODY_HW - 0.01), C - 0.05], rgba=METAL)
    _g(w, "tow_hook_front", BOX, [0.03, 0.04, 0.025], [xf + 0.1, 0.25, C - 0.03], rgba=METAL)
    _g(w, "tow_hook_rear", BOX, [0.03, 0.04, 0.025], [xr - 0.1, -0.25, C - 0.03], rgba=METAL)
    _g(w, "front_bumper_beam", BOX, [0.03, 0.7, 0.04], [xf + 0.05, 0, C - 0.02], rgba=METAL)
    _g(w, "rear_bumper_beam", BOX, [0.03, 0.7, 0.04], [xr - 0.05, 0, C - 0.02], rgba=METAL)

    # ---- rust-prone spots (probe targets), discs protruding ~6 mm below ----
    DH = 0.003
    surfaces = {
        "rust_pan_center":  (0.00,  0.00, C),              # floor-pan centre
        "rust_pan_seam":    (0.30,  0.45, C),              # floor-pan / sill seam
        "rust_rocker_L":    (-0.30, BODY_HW - 0.02, C - 0.06),  # left sill
        "rust_crossmember": (-0.95, 0.20, LOW + 0.06),     # front cross-member
    }
    spots = {}
    for name, (x, y, surf) in surfaces.items():
        _g(w, name, CYL, [0.022, DH], [x, y, surf - DH], rgba=RUST)
        spots[name] = (x, y, surf - 2 * DH)
    return spots
