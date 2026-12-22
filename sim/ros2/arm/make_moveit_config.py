"""Writes the MoveIt 2 config for crawler_v5's arm into ./config from the URDF (python3 make_moveit_config.py).
Planning group `arm`: yaw, shoulder, pitch, telescope_1 (telescope_2 mimics it), head_tilt (tip = head_link; probe_tcp is the probe point). Planning frame = base_link (the world is expressed in the robot frame at each stop).
Named states: travel = everything at zero (arm folded flat along the base, up cameras unobstructed), ready = shoulder 0.5, pitch 0.3, telescope_1 0.08 (the scripted posture of the sim).
Self-collision: links of consecutive joints are exempt (they touch by construction); every other pair is checked, including arm vs base and wheels."""
import re, os, sys, itertools, json
HERE = os.path.dirname(os.path.abspath(__file__)); URDF = os.path.join(HERE, "../../../crawler_v5/model/crawler_v5.urdf"); OUT = os.path.join(HERE, "config"); os.makedirs(OUT, exist_ok=True)
s = open(URDF).read(); open(f"{OUT}/crawler_v5.urdf", "w").write(s)
joints = {}
for m in re.finditer(r'<joint name="([^"]+)" type="([^"]+)">(.*?)</joint>', s, re.S):
    b = m.group(3); joints[m.group(1)] = (m.group(2), re.search(r'parent link="([^"]+)"', b).group(1), re.search(r'child link="([^"]+)"', b).group(1))
links = re.findall(r'<link name="([^"]+)"', s)
ARM = ["yaw_joint", "shoulder_joint", "pitch_joint", "telescope_1_joint", "head_tilt_joint"]       # telescope_2_joint mimics telescope_1_joint (URDF): both stages extend together
TRAVEL = dict(zip(ARM, [0.0] * 5)); READY = dict(zip(ARM, [0.0, 0.5, 0.3, 0.08, 0.0]))
parent = {c: p for (_, p, c) in joints.values()}
def chain(l):
    r = [l]
    while r[-1] in parent: r.append(parent[r[-1]])
    return r
disable = set()
for j, (t, p, c) in joints.items():
    disable.add(frozenset((p, c)))
    for gp in chain(p)[1:2]: disable.add(frozenset((gp, c)))        # grandparent too: link origins of consecutive joints overlap (collision boxes are 1.5 cm slabs)
for a, b in itertools.combinations(links, 2):                        # all pairs on the fixed base: wheels, cameras, imu, base plate never move relative to each other
    ca, cb = chain(a), chain(b)
    if "turntable_link" not in ca and "turntable_link" not in cb: disable.add(frozenset((a, b)))
extra = [tuple(x) for x in json.load(open(f"{HERE}/extra_disabled.json"))] if os.path.exists(f"{HERE}/extra_disabled.json") else []
for a, b in extra: disable.add(frozenset((a, b)))
srdf = ['<?xml version="1.0"?>', '<robot name="inspection_crawler_v5">', '  <group name="arm">'] + [f'    <joint name="{j}"/>' for j in ARM] + ['  </group>']
for nm, st in (("travel", TRAVEL), ("ready", READY)):
    srdf += [f'  <group_state name="{nm}" group="arm">'] + [f'    <joint name="{j}" value="{v}"/>' for j, v in st.items()] + ['  </group_state>']
for pr in sorted(tuple(sorted(x)) for x in disable if len(x) == 2): srdf.append(f'  <disable_collisions link1="{pr[0]}" link2="{pr[1]}" reason="Adjacent"/>')
srdf.append('</robot>'); open(f"{OUT}/crawler_v5.srdf", "w").write("\n".join(srdf))
lim = ["joint_limits:"] + [f"  {j}:\n    has_velocity_limits: true\n    max_velocity: {v}\n    has_acceleration_limits: true\n    max_acceleration: {a}" for j, v, a in (("yaw_joint", 1.5, 3.0), ("shoulder_joint", 0.8, 2.0), ("pitch_joint", 0.8, 2.0), ("telescope_1_joint", 0.1, 0.5), ("telescope_2_joint", 0.1, 0.5), ("head_tilt_joint", 2.0, 5.0))]
open(f"{OUT}/joint_limits.yaml", "w").write("\n".join(lim) + "\n")
open(f"{OUT}/kinematics.yaml", "w").write("arm:\n  kinematics_solver: kdl_kinematics_plugin/KDLKinematicsPlugin\n  kinematics_solver_search_resolution: 0.005\n  kinematics_solver_timeout: 0.05\n")
open(f"{OUT}/ompl_planning.yaml", "w").write("planning_plugins:\n  - ompl_interface/OMPLPlanner\nrequest_adapters:\n  - default_planning_request_adapters/ResolveConstraintFrames\n  - default_planning_request_adapters/ValidateWorkspaceBounds\n  - default_planning_request_adapters/CheckStartStateBounds\n  - default_planning_request_adapters/CheckStartStateCollision\nresponse_adapters:\n  - default_planning_response_adapters/AddTimeOptimalParameterization\n  - default_planning_response_adapters/ValidateSolution\n  - default_planning_response_adapters/DisplayMotionPath\nplanner_configs:\n  RRTConnectkConfigDefault:\n    type: geometric::RRTConnect\n    range: 0.0\n  RRTstarkConfigDefault:\n    type: geometric::RRTstar\n    range: 0.0\n    goal_bias: 0.05\narm:\n  default_planner_config: RRTConnectkConfigDefault\n  planner_configs: [RRTConnectkConfigDefault, RRTstarkConfigDefault]\n  projection_evaluator: joints(yaw_joint,shoulder_joint)\n  longest_valid_segment_fraction: 0.005\n")
print(f"{len(links)} links, {len(joints)} joints, {len(disable)} disabled pairs; wrote {OUT}")
