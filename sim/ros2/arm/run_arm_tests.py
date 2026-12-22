"""Arm planning experiment with MoveIt 2 (run in the moveit container, move_group running):  python3 run_arm_tests.py OUT.json [stations x_s ...]
For each stop x_s and each inspection target on the car underbody (head 8 cm below a downward face, camera axis up), plan travel -> goal with OMPL against four versions of the world:
  A  truth                         every underbody shape (upper bound)
  B  up-camera map                 occupied cells of the planning grid from the sweep (strip under the drive only), unknown = free
  C  head-ToF pre-scan, unknown free    ToF 8x8 frames from a scripted scan, occupied returns (dilated 1 cell) as obstacles, floor
  D  head-ToF pre-scan, unknown blocked  the same, plus every cell the scan did not see free is an obstacle
Every plan is then checked against the TRUTH shapes (arm link centre lines minus link radius) to count plans that would collide."""
import sys, json, time, numpy as np, rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from scipy.spatial.transform import Rotation as Rot
from moveit_msgs.msg import MotionPlanRequest, Constraints, JointConstraint, CollisionObject, PlanningScene, RobotState
from moveit_msgs.action import MoveGroup
from moveit_msgs.srv import ApplyPlanningScene, GetStateValidity
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose
import arm_kin as K, arm_world as W
ARM = K.ARM; OUT = sys.argv[1]; STATIONS = [float(v) for v in sys.argv[2:]] or [-1.8, -0.9, 0.0]; N_TARGETS = int(__import__("os").environ.get("N_TARGETS", "10")); STANDOFF = 0.08
class MI(Node):
    def __init__(s):
        super().__init__("arm_tests"); s.ac = ActionClient(s, MoveGroup, "/move_action"); s.sc = s.create_client(ApplyPlanningScene, "/apply_planning_scene"); s.vc = s.create_client(GetStateValidity, "/check_state_validity")
        assert s.ac.wait_for_server(timeout_sec=60) and s.sc.wait_for_service(timeout_sec=30) and s.vc.wait_for_service(timeout_sec=30)
    def _call(s, cl, req):
        f = cl.call_async(req); rclpy.spin_until_future_complete(s, f); return f.result()
    def set_world(s, shapes):
        """one collision object `world` holding every shape (base_link frame); replaces the previous one"""
        rm = CollisionObject(); rm.id = "world"; rm.header.frame_id = "base_link"; rm.operation = CollisionObject.REMOVE
        co = CollisionObject(); co.id = "world"; co.header.frame_id = "base_link"; co.operation = CollisionObject.ADD
        for kind, c, R, h, *_ in shapes:
            p = SolidPrimitive()
            if kind == "box": p.type = SolidPrimitive.BOX; p.dimensions = [float(2 * h[0]), float(2 * h[1]), float(2 * h[2])]
            else: p.type = SolidPrimitive.CYLINDER; p.dimensions = [float(2 * h[1]), float(h[0])]
            q = Rot.from_matrix(R).as_quat(); po = Pose(); po.position.x, po.position.y, po.position.z = map(float, c); po.orientation.x, po.orientation.y, po.orientation.z, po.orientation.w = map(float, q)
            co.primitives.append(p); co.primitive_poses.append(po)
        for obj in (rm, co):
            r = ApplyPlanningScene.Request(); r.scene.is_diff = True; r.scene.world.collision_objects = [obj]; s._call(s.sc, r)
    def valid(s, q):
        r = GetStateValidity.Request(); r.group_name = "arm"; r.robot_state.joint_state.name = ARM; r.robot_state.joint_state.position = [float(v) for v in q]; return s._call(s.vc, r).valid
    def plan(s, goal, tmax=3.0):
        g = MoveGroup.Goal(); r = g.request; r.group_name = "arm"; r.num_planning_attempts = 4; r.allowed_planning_time = tmax; r.max_velocity_scaling_factor = 0.5; r.max_acceleration_scaling_factor = 0.5
        r.start_state.joint_state.name = ARM; r.start_state.joint_state.position = [0.0] * 5; c = Constraints()
        for j, v in zip(ARM, goal): c.joint_constraints.append(JointConstraint(joint_name=j, position=float(v), tolerance_above=0.01, tolerance_below=0.01, weight=1.0))
        r.goal_constraints = [c]; g.planning_options.plan_only = True
        f = s.ac.send_goal_async(g); rclpy.spin_until_future_complete(s, f); rf = f.result().get_result_async(); rclpy.spin_until_future_complete(s, rf); res = rf.result().result
        pts = [np.array(p.positions) for p in res.planned_trajectory.joint_trajectory.points]
        names = list(res.planned_trajectory.joint_trajectory.joint_names); idx = [names.index(j) for j in ARM] if pts else []
        return res.error_code.val == 1, [p[idx] for p in pts], res.planning_time
def densify(path, step=0.03):
    out = [path[0]]
    for a, b in zip(path[:-1], path[1:]):
        n = max(1, int(np.max(np.abs(b - a) / np.array([step, step, step, 0.005, step])))); out += [a + (b - a) * k / n for k in range(1, n + 1)]
    return out
def path_clearance(rob, path, truth4): return min(K.min_clearance(rob, q, truth4) for q in densify(path))
def pick_targets(truth_w, xs, n, rng):
    """points on downward faces of the underbody within reach of the stop (world frame) that are not hidden under another part"""
    boxes = [s for s in truth_w if s[0] == "box" and np.allclose(s[2], np.eye(3)) and s[4] != "floor"]; out = []; tries = 0
    while len(out) < n and tries < 4000:
        tries += 1; k, c, R, h, nm = boxes[rng.integers(len(boxes))]; zb = c[2] - h[2]
        if not (0.22 <= zb <= 0.31): continue
        p = c + np.array([rng.uniform(-h[0], h[0]), rng.uniform(-h[1], h[1]), 0.0]); p[2] = zb
        if abs(p[0] - (xs - 0.08)) > 0.55 or abs(p[1]) > 0.45: continue
        if W.ray_dist(p - np.array([0, 0, 0.003]), np.array([0, 0, -1.0]), truth_w, 0.12) < 0.115: continue      # something hangs less than 12 cm below it
        out.append((p, nm))
    return out
SCAN_POSES = [[y, sh, pi, te, ti] for sh in (0.1, 0.2, 0.3, 0.45) for pi in (0.0, 0.2) for te in (0.0, 0.1) for ti in (0.0, 0.8) for y in np.linspace(-0.9, 0.9, 7)]
def scan(rob, truth_b, truth4, rng, res=0.025):
    """scripted pre-scan from the stop: poses in order of increasing shoulder angle; a pose whose true clearance is < 2 cm is skipped (stands for the boom / elbow proximity sensors stopping the arm)"""
    g = W.Grid([-0.5, -0.6, -0.06], [0.9, 0.6, 0.46], res); used = skipped = 0
    for q in SCAN_POSES:
        if K.min_clearance(rob, np.array(q), truth4) < 0.02: skipped += 1; continue
        W.scan_pose(rob, np.array(q), truth_b, g, rng); used += 1
    return g, used, skipped
def dilate(mask, k=1):
    out = mask.copy()
    for ax in range(3):
        for sgn in (-1, 1):
            for _ in range(k): out |= np.roll(mask, sgn * (_ + 1), ax)
    return out
def main():
    rob = K.Robot(); rng = np.random.default_rng(3); node = MI(); truth_w = W.world_shapes(); res = {"stations": STATIONS, "variants": {}, "scan": {}, "targets": {}}
    plan_grid = np.load(__import__("os").path.join(W.HERE, "../mapping/results/plan_data/plan_grid.npz")); occ = plan_grid["occ"]; o = plan_grid["origin"]; r = float(plan_grid["res"]); floor_b = None
    for xs in STATIONS:
        truth_b = W.to_base(truth_w, xs); truth4 = [s[:4] for s in W.near(truth_b, np.array([0.3, 0, 0.2]), 0.9)]; floor = [s for s in truth_b if s[4] == "floor"]
        tg = pick_targets(truth_w, xs, N_TARGETS, rng); res["targets"][str(xs)] = [(t[0].tolist(), t[1]) for t in tg]
        sets = []
        for p, nm in tg:                 # IK for each target: candidates, best residual first
            goal = np.array([p[0] - xs, p[1], p[2] - W.BASE_Z - STANDOFF]); sols = W.ik_candidates(rob, goal, seed=int(abs(p[0] * 1000)) % 99); sets.append((p, nm, sols))
        # the pre-scan map is built once per stop
        g, used, skipped = scan(rob, truth_b, truth4, rng); seen_free = float((g.st == 1).mean()); res["scan"][str(xs)] = {"poses_used": used, "poses_skipped_unsafe": skipped, "free_frac": seen_free, "occupied_cells": int((g.st == 2).sum()), "unknown_frac": float((g.st == 0).mean())}
        occ_m = dilate(g.st == 2); unk_m = g.st == 0
        # map B: occupied cells of the sweep's planning grid, cropped to the arm workspace, in the base frame
        ii = np.argwhere(occ); wp = o + (ii + 0.5) * r; bp = wp - np.array([xs, 0, W.BASE_Z]); keep = (bp[:, 0] > -0.5) & (bp[:, 0] < 0.9) & (np.abs(bp[:, 1]) < 0.6) & (bp[:, 2] < 0.46)
        gb = W.Grid([-0.5, -0.6, -0.06], [0.9, 0.6, 0.46], r); jj = gb.idx(bp[keep]); mb = np.zeros(gb.n, bool)
        for a in jj:
            if gb.inside(a): mb[tuple(a)] = True
        worlds = {"A_truth": W.near(truth_b, np.array([0.3, 0, 0.2]), 0.9), "B_upcamera_map": floor + gb.boxes_of(mb, "up"), "C_scan_unknown_free": floor + g.boxes_of(occ_m, "scan"),
                  "D_scan_unknown_blocked": floor + g.boxes_of(occ_m | unk_m, "scan")}
        # unknown blocked also outside the scanned box (lid and walls): everything the scan could not reach
        lo, hi = g.lo, g.lo + g.n * g.res; big = 1.5
        worlds["D_scan_unknown_blocked"] += [("box", np.array([(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, hi[2] + big / 2]), np.eye(3), np.array([big, big, big / 2]), "lid"), ("box", np.array([(lo[0] + hi[0]) / 2, hi[1] + big / 2, (lo[2] + hi[2]) / 2]), np.eye(3), np.array([big, big / 2, big]), "wl"), ("box", np.array([(lo[0] + hi[0]) / 2, lo[1] - big / 2, (lo[2] + hi[2]) / 2]), np.eye(3), np.array([big, big / 2, big]), "wr"), ("box", np.array([hi[0] + big / 2, 0, (lo[2] + hi[2]) / 2]), np.eye(3), np.array([big / 2, big, big]), "wf"), ("box", np.array([lo[0] - big / 2, 0, (lo[2] + hi[2]) / 2]), np.eye(3), np.array([big / 2, big, big]), "wb")]
        for vn, shapes in worlds.items():
            node.set_world(shapes); V = res["variants"].setdefault(vn, {"n_targets": 0, "ik_ok": 0, "goal_valid": 0, "plan_ok": 0, "truth_collision": 0, "planning_time_s": [], "min_true_clearance_m": [], "n_boxes": []}); V["n_boxes"].append(len(shapes))
            for p, nm, sols in sets:
                V["n_targets"] += 1
                if not sols: continue
                V["ik_ok"] += 1; goals = [q for q in sols if node.valid(q)][:3]
                if not goals: continue
                V["goal_valid"] += 1
                for q in goals:
                    ok, path, tp = node.plan(q)
                    if ok:
                        V["plan_ok"] += 1; V["planning_time_s"].append(tp); c = path_clearance(rob, path, truth4); V["min_true_clearance_m"].append(float(c)); V["truth_collision"] += int(c < 0.0); break
            print(f"[arm] stop {xs}  {vn}: targets {V['n_targets']} ik {V['ik_ok']} valid {V['goal_valid']} planned {V['plan_ok']} true collisions {V['truth_collision']}  boxes {len(shapes)}", flush=True)
            json.dump(res, open(OUT, "w"), indent=1)
    node.set_world([])
    for V in res["variants"].values():
        for k in ("planning_time_s", "min_true_clearance_m"): V[k + "_median"] = float(np.median(V[k])) if V[k] else None; V.pop(k)
    json.dump(res, open(OUT, "w"), indent=1); print(json.dumps({k: v for k, v in res["variants"].items()}, indent=1))
rclpy.init(); main()
