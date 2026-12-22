# Isaac Sim phase — playbook for the GPU machine

This is the step-by-step plan for the GPU phase of the under-body inspection
robot: photorealistic simulation, synthetic data, perception (part detection /
segmentation / defect detection), motion planning, 3D chassis mapping, and
inspection reports. It is **advisory** — it runs on the GCP L4 VM / a bigger
GPU, not on the laptop. The local MuJoCo work (this repo's `crawler_v4/`) is the
backbone it builds on; where that matters it is called out.

Everything here follows the hybrid plan already decided (project notes): classic
planners + pretrained perception + simple sensor thresholds, Isaac Sim +
Replicator for the scene and synthetic data.

> Versions move fast. Treat tool names/APIs as the current (late-2026) stack and
> adapt to whatever the VM has. Known pin: the repo's container is
> `nvcr.io/nvidia/isaac-sim:6.0.0` (README "Run in Isaac Sim").

---

## What the local phase already produced (reuse these)
- `crawler_v4/model/crawler_v4.urdf` — the robot (joints/limits validated).
- `crawler_v4/localsim/underbody.py` — the XUV700-style underbody layout (~90
  named parts). This is the **geometry to texture** in Isaac, and its part
  names are the **label taxonomy** for segmentation.
- `crawler_v4/localsim/autonomous_inspect.py` — the autonomy + capture +
  point-cloud-scan loop and the **segmentation→label format** to mirror.
- `data/` (gitignored) — 4 real underbody videos = real **defect/texture**
  reference and the real half of the train/val set.
- Key finding to carry over: overhead inspection uses a **low boom (~30°) +
  head tilt (~60°)**; the probe tip reach band is ~253–377 mm.

---

## Hardware / environment note
- **L4 (24 GB)** is fine for Isaac Sim RTX rendering and Replicator data
  generation, and for inference. **Training** large detectors/anomaly models is
  slow on L4 — consider an A10/A100/L40S or a Colab/cloud GPU for the training
  steps; data generation and sim can stay on the L4.
- Stack to install on the VM: Isaac Sim 6.0 (container), Isaac Lab 3.0 (only if
  RL is wanted later), Isaac ROS (cuMotion + nvblox) for planning/mapping,
  Omniverse Replicator (ships with Isaac Sim), and a Python ML env
  (PyTorch, Ultralytics YOLO/RT-DETR, Anomalib, SAM 2).
- Reuse `sim/container/setup_isaac_vm.sh` and `sim/container/run_in_container.sh`; streaming
  issues are logged in `docs/STREAMING.md` (read before enabling WebRTC).

---

## Phase A — Photorealistic scene

**Goal:** the same robot + a textured car underbody, rendered with RTX.

1. **Robot URDF → USD.** Import `crawler_v4.urdf` with the Isaac Sim URDF
   importer (or `isaacsim.asset.importer.urdf`). Fix the mass mismatch noted in
   CONTEXT (Isaac read 15.4 kg vs the true ~13.4 kg. **Cause found and fixed:** two massless gimbal links got PhysX's default 1 kg each; `sim/scene/robot_to_usd.py` converts a patched copy with a 1 g inertial on both, giving 13.38 kg. Status: DONE 2026-11-02.)
2. **Underbody geometry.** Two options, pick per effort/quality:
   - *Fast:* port `underbody.py` part placements into a USD scene (boxes/cyls),
     then assign realistic **MDL materials** (painted steel, aluminium skid
     plate, rubber, rust) — same layout, photoreal materials.
   - *Better:* bring in a CAD/Sketchfab car-underbody mesh (or a proper
     slow-orbit photogrammetry re-shoot) as USD, and keep `underbody.py`'s rust
     spots as separate tagged decals. (The 4 videos are NOT photogrammetry-grade
     — see CONTEXT — so don't rely on reconstructing them.)
3. **Lighting / materials.** Dome light + a few area lights for shop lighting;
   add an onboard head lamp on the robot (mirrors the MuJoCo `head_lamp`). Use
   PBR/MDL for correct reflections on metal.
4. **Sensors on the head** (match the local layout, all along head +x):
   - RGB camera (real render), thermal camera (see Phase D note), a
     depth/range camera for the laser, an ultrasonic proxy (raycast/range).
5. **Validate** against the local sim: joint poses and the probe reach band
   should match `check.py` within ~20 mm (as the 2026-10-31 Isaac check did).

Deliverable: `isaac/scene_underbody.usd` + a script that drops the robot under
the car and renders RGB/depth from the head cameras.

---

## Phase B — Synthetic data generation (Replicator)

**Goal:** thousands of auto-labelled images for perception, from the scene.

Replicator produces **segmentation masks, bounding boxes, depth, and normals**
with **domain randomization**, exportable in **COCO / KITTI** formats — exactly
what the detectors need. ([Isaac Sim SDG docs](https://docs.nvidia.com/learning/physical-ai/getting-started-with-isaac-sim/latest/synthetic-data-generation-for-perception-model-training-in-isaac-sim/index.html))

1. **Label taxonomy.** Tag every underbody part with a semantic class using the
   `underbody.py` names (floor_pan, exhaust, muffler, catalytic_converter,
   fuel_tank, control_arm, coil_spring, rotor, caliper, driveshaft, diff,
   sway_bar, rocker, brake_line, …) → this is the part-detection/segmentation
   label set.
2. **Defect classes.** Add rust / leak / wear as surface decals or displaced
   materials on parts, tagged `rust`, `oil_leak`, `worn_pad`, etc. Seed their
   appearance from real frames in `data/` (crop rust textures from the "rusted
   struts" clip).
3. **Domain randomization** (`omni.replicator`): randomize lighting, material
   roughness/colour, rust decal placement/scale, dirt, camera pose within the
   robot's real reach band, and part presence. ([DR with Replicator](https://docs.nvidia.com/learning/physical-ai/getting-started-with-isaac-sim/latest/synthetic-data-generation-for-perception-model-training-in-isaac-sim/03-domain-randomization-with-replicator.html))
4. **Writers/annotators:** semantic + instance segmentation, 2D/3D bbox, depth.
   Export COCO (for YOLO/RT-DETR/SAM) and keep depth for the 3D-map work.
5. **Scale:** start ~5–10k frames for parts, a few thousand defect crops.
6. **Photorealism via Cosmos Transfer (recommended — the realism shortcut).**
   This is the main answer to "how do we get realism without a perfect mesh or
   textures." Cosmos Transfer takes the **segmentation / depth / edge maps we
   already produce** (from Replicator, or even the MuJoCo `autonomous_inspect.py`
   outputs) + a text prompt, and generates photorealistic RGB **while preserving
   the scene structure and the labels**. So our flat-shaded geometry becomes
   training-grade photoreal imagery for free, and we can scale appearance
   diversity (lighting, rust variety, grime, low light) without re-rendering.
   ([Cosmos SDG in Isaac Sim](https://docs.isaacsim.omniverse.nvidia.com/latest/replicator_tutorials/tutorial_replicator_cosmos.html), [Cosmos-Transfer1 paper](https://arxiv.org/pdf/2503.14492))
   - **It outputs 2D video frames, not a 3D mesh/scene** — it restyles renders,
     so it complements (does not replace) the Isaac/MuJoCo scene that supplies
     the control inputs.
   - **Decided 2026-11-12:** use Cosmos Transfer 2.5 2B on a GCP `a2-ultragpu-1g` (A100 80 GB), started only for Cosmos runs - see `docs/COSMOS_PLAN.md`.
   - **Heavy:** Cosmos-Transfer2.5-2B needs ~65 GB VRAM on an Ampere+ GPU
     (A100/H100/B200); the L4 is too small — use a bigger cloud GPU or the
     smaller Cosmos 3-Nano / a quantized variant. ([HF model card](https://huggingface.co/nvidia/Cosmos-Transfer2.5-2B))
   - **Use it to augment, not to validate:** it hallucinates plausible detail,
     so keep the real `data/` videos as the untouched validation gate.

Deliverable: `datasets/parts_coco/`, `datasets/defects/` (Replicator + Cosmos
Transfer augmented), plus the real-video frames curated into a held-out **real
val set** (the true test of generalisation).

---

## Phase C — Perception training

> **Status (2026-11-12):** a first defect detector is trained and tested - see `perception/README.md`. It is
> RT-DETR (Apache-2.0) on the 11 **defect** classes of `isaac_out/dataset_v2`, not the part classes described
> in C1 below. Result: mAP 0.38 on simulated test images, but only 1 of 10 real photos correct; the
> sim-to-real gap is large, so the next step is more realistic training images and real labelled data.
> Detector choice changed from YOLO to RT-DETR for licence reasons.

Three models, each mapped to a requested capability.

### C1. Part detection + segmentation
- **Detector:** fine-tune **YOLO (v8/v11) or RT-DETR** on the Replicator COCO
  set for the part classes. ([SDG for object detection](https://soulina.medium.com/generating-synthetic-training-data-for-object-detection-using-isaac-sims-replicator-a9a986ad63b4))
- **Segmentation:** **SAM 2** for class-agnostic masks, or train a segmentation
  head (YOLO-seg / Mask2Former) on the Replicator instance masks for named
  parts. (Replicator gives perfect masks for free — same role the local
  MuJoCo segmentation played.)
- **Validate on the real val set** from the videos; add real labelled frames if
  the sim-to-real gap is large.

### C2. Defect detection
- **Known defects (rust, leaks, worn pads):** fine-tune **YOLO** on the
  synthetic + real defect crops.
- **Unknown/subtle defects:** **Anomalib / PatchCore** — unsupervised anomaly
  detection trained on "good" (defect-free) underbody images; flags and
  **pixel-localises** anything abnormal, catching defects not in the YOLO
  classes. PatchCore gives near-best pixel localisation. ([Anomalib guide](https://datature.io/blog/visual-anomaly-detection-with-anomalib-a-hands-on-guide-2026), [Anomalib industrial QA](https://swedenaifactory.se/short-tutorials/2026/06/anomalib-for-industrial-quality-inspection/))
- **Pattern** (common in 2026): YOLO for known classes **+** PatchCore for the
  long tail of novel defects, fused.
- **Non-camera sensors:** simple thresholds for ultrasonic thickness / thermal
  hot-spots / airborne-ultrasound leak hiss (as in the design) — no training.

Deliverable: `models/parts_yolo.pt`, `models/parts_seg`, `models/defect_yolo.pt`,
`models/anomalib_patchcore/`.

---

## Phase D — Automatic motion planning (autonomous inspection)

**Goal:** the robot plans its own base moves and arm trajectories to cover the
whole underbody, no scripted poses.

1. **Base navigation:** **Nav2** to drive under/around the car to inspection
   stations (uses the folded 75 mm profile + the clearance map).
2. **Arm planning:** **Isaac ROS cuMotion** (GPU, collision-free trajectory
   generation; backend moved to C++ cuMotion in 2026, cuRobo v2 for research)
   with **nvblox** supplying the live 3D world/ESDF so the arm avoids the
   underbody while reaching a target. ([cuMotion](https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_cumotion), [nvblox](https://nvidia-isaac-ros.github.io/repositories_and_packages/isaac_ros_nvblox/index.html), [Isaac manipulation workflow](https://nvidia-isaac-ros.github.io/reference_workflows/isaac_for_manipulation/index.html))
3. **Coverage / viewpoint planner:** a next-best-view loop over the chassis
   surface — pick unscanned/under-inspected regions, ask cuMotion for a reachable
   head pose (respect the ~253–377 mm reach band and the low-boom+head-tilt
   posture from the local work), move, capture, repeat until coverage ≥ target.
   Spots outside the band → reposition the base (that's the "unreachable" flag
   from `autonomous_inspect.py` turned into a re-approach).
4. **Fine contact:** for the thickness probe, servo the spring probe into the
   surface (the local `inspect_demo.py` press logic; a learned policy only if
   needed).

Deliverable: a ROS 2 graph (Nav2 + cuMotion + nvblox + the coverage node) that
drives a full hands-off inspection in Isaac Sim.

---

## Phase E — 3D map of the chassis

**Goal:** a single 3D model of the underbody built from the inspection, used for
coverage and to pin defects in 3D.

1. **Live reconstruction:** **nvblox** fuses the head depth camera into a TSDF /
   mesh + ESDF as the robot moves (the same map cuMotion uses for collision).
2. **Offline polish (optional):** accumulate depth/point clouds and run Open3D
   TSDF integration or Poisson reconstruction for a clean mesh; this is the
   grown-up version of the local `underbody_scan.ply`.
3. **Localisation of findings:** every detection (Phase C) and probe reading
   gets a 3D coordinate on this map (ray from the camera/known TCP pose), so the
   report can show *where* on the chassis each defect is.

Deliverable: `outputs/chassis_map.ply`/`.obj` + a table of defect/probe points
in map coordinates.

---

## Phase F — Defect detection during inspection (closed loop)

Tie C–E together into the real behaviour:

1. At each viewpoint, run **part seg + defect (YOLO + PatchCore)** on the RGB,
   and the threshold checks on thermal/ultrasound.
2. On a hit: localise it on the 3D map, **drive the arm closer** (cuMotion) for
   a high-res look, and if it is a marked thickness spot, **press the probe** and
   log the reading.
3. Feed "suspicious but low-confidence" regions back to the coverage planner as
   priority next-best-views (detections drive the next move — step 5 of the
   CONTEXT roadmap).

---

## Phase G — Inspection reports

**Goal:** a human-readable report per inspection.

1. **Aggregate** all findings: part inventory (what was seen/covered), defects
   (class, confidence, severity, 3D location, cropped image + anomaly heatmap),
   thickness readings vs thresholds, thermal/leak flags, and coverage %.
2. **Severity rules:** thresholds per finding (e.g. rust area %, thickness below
   spec, pad wear) → OK / monitor / action.
3. **Render:** an HTML/PDF report with the annotated 3D chassis map, per-defect
   cards (image + location + severity), and a summary table. A templating step
   (Jinja2 → HTML → PDF) over the Phase F JSON log.

Deliverable: `reports/<vin>_<date>.pdf` + the raw `findings.json`.

---

## Phase H — Dashboard (to do after the Isaac phase)

A dashboard exists locally (`crawler_v4/localsim/autonomous_inspect.py` →
`dashboard.gif` + `inspection_report.html`), but two parts are placeholders and
should be made real **once the Isaac perception models exist**:

1. **Real defect detection feeding the dashboard.** Today the "defects" shown
   are the pre-placed ground-truth `rust_*` markers in `underbody.py`, not
   anything detected from the image. Wire the trained **YOLO + PatchCore**
   (Phase C2) + the threshold checks so the dashboard/report are populated by
   *actual detections* on the live camera — class, confidence, anomaly heatmap,
   3D location on the nvblox map (Phase E). This is the only thing standing
   between the current report and a genuine inspection result.
2. **True real-time dashboard (live, not a recording).** Today the dashboard is
   a recorded montage (frames composited during the scripted run, encoded to
   GIF/MP4). Replace with a live view that updates while the robot runs:
   - simplest: a small **Flask / FastAPI** web app streaming the head camera
     (MJPEG) + a JSON sensor feed to a browser page with gauges; the sim runs in
     a background thread and publishes shared state;
   - or, in the ROS 2 stack (Phase D), publish camera + sensor + detection
     topics and view them in **Foxglove Studio / rviz2** (no custom UI needed).
   Keep the post-run `inspection_report.html` as the archived result.

Both are intentionally deferred — they depend on the Phase C detectors and the
Phase D/E ROS graph, so they come after the Isaac phase.

## Suggested order (milestones)
1. **A** scene + sensors render correctly, poses match the local sim.
2. **B** Replicator emits a small labelled set; inspect masks/boxes.
3. **C1** part detector/seg trains and generalises to the real val frames.
4. **E** nvblox map builds from a tele-op pass.
5. **D** cuMotion + coverage planner drive a hands-off pass using the map.
6. **C2** defect models (YOLO + PatchCore) on synthetic + real crops.
7. **F** closed loop: detect → approach → probe.
8. **G** reports.
9. **H** dashboard: wire real detections in + make it live (deferred to last).

Validate each milestone against reality (the `data/` videos, the local reach
numbers) before moving on — the honest failure mode is a sim that looks great but
doesn't transfer, so the real val set is the gate throughout.

---

## Sources
- [Isaac Sim — Synthetic Data Generation for perception](https://docs.nvidia.com/learning/physical-ai/getting-started-with-isaac-sim/latest/synthetic-data-generation-for-perception-model-training-in-isaac-sim/index.html)
- [Domain Randomization with Replicator](https://docs.nvidia.com/learning/physical-ai/getting-started-with-isaac-sim/latest/synthetic-data-generation-for-perception-model-training-in-isaac-sim/03-domain-randomization-with-replicator.html)
- [Generating synthetic training data for object detection with Replicator](https://soulina.medium.com/generating-synthetic-training-data-for-object-detection-using-isaac-sims-replicator-a9a986ad63b4)
- [Isaac ROS cuMotion](https://github.com/NVIDIA-ISAAC-ROS/isaac_ros_cumotion) · [Isaac for Manipulation](https://nvidia-isaac-ros.github.io/reference_workflows/isaac_for_manipulation/index.html)
- [Isaac ROS nvblox](https://nvidia-isaac-ros.github.io/repositories_and_packages/isaac_ros_nvblox/index.html)
- [Anomalib hands-on guide 2026](https://datature.io/blog/visual-anomaly-detection-with-anomalib-a-hands-on-guide-2026) · [Anomalib for industrial inspection](https://swedenaifactory.se/short-tutorials/2026/06/anomalib-for-industrial-quality-inspection/)
