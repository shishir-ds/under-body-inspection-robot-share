# Autonomous inspection: the full plan, stage by stage

How the crawler goes from "parked beside a car" to "inspection report", which sensor feeds which step, which model or platform does the work, and what runs in parallel. This is the plan to agree **before** building. Status of each part is marked: **proven** (tested with real data), **built** (code exists, not proven on a real car), **planned** (design only).

**Design constraint (decided 2026-11-22): the car's engine is OFF during inspection.** Nothing is hot, nothing runs, no air or exhaust flows. So the **thermal camera and the ultrasound microphone are deferred** (kept for a possible future "warm / running car" mode, see "Deferred sensors" in section 1) and are **not part of the current baseline**. Evidence now comes from RGB (with ring light), the multi-zone ToF, stereo / multi-view geometry, and contact thickness.

Sources: `crawler_v4/params.py`, `crawler_v4/outputs/crawler_v4_drawing.png`, the project notes (sensor and software decisions), `ISAAC_PLAN.md` (motion and mapping stack), `vlm/README.md` (VLM test).

---

## 1. What the robot carries

| Where | Sensor | Measures | Output | Main use |
|---|---|---|---|---|
| Head (tilts +-270 deg) | **RGB camera** (16 x 16 mm module) with LED ring light | Colour image | Frames, ~720 x 960 | Parts, rust, oil, grease, tyres, cracks: the main defect sensor |
| Head | **Laser ToF distance sensor** (12 x 10 mm); **to be replaced by a multi-zone ToF (8 x 8 zones)**, decided 2026-11-20 | Distance to one spot (now) / an 8 x 8 grid of distances (planned) ahead of the head | Range value(s), fast | Stand-off distance, final approach stop, coarse local depth: flat or angled surface, obstacles right ahead |
| Head centre line | **Ultrasonic thickness probe** on a passive +-10 deg gimbal, 6 mm spring stroke | Metal wall thickness under the tip (contact, with couplant) | Thickness in mm | How much metal is left under rust |
| Base, front | **Front camera** | Colour image forward | Frames | Driving: obstacles, ramps, the car's wheels and outline |
| Base, top | **Two upward cameras** (75 mm off the boom centre line) | Colour images of the underbody | Frames (a stereo pair) | Underbody overview, depth by stereo, visual odometry against the underbody |
| Base | **IMU** | Turn rate, acceleration | 100+ Hz | Localisation, tilt / slope, bump detection |
| Base | **Wheel encoders** (odometry) | Wheel rotation | Distance driven | Localisation |
| Every joint | **Joint encoders** | Arm pose | Angles | Where the head is; self-collision check in software |

**There is no LiDAR and no 3D depth camera.** This was decided earlier (the project notes): a single LiDAR cannot protect a 5-link arm in a confined space. Depth comes from the two upward cameras (stereo), from many RGB views (multi-view reconstruction), and from the laser ToF spot.

### Deferred sensors (not in the baseline: engine is off)
| Sensor | Would measure | Why deferred | Future use |
|---|---|---|---|
| **Thermal camera** (16 x 16 mm module) | Surface temperature, low-res image | On a cold parked car there are no hot brakes, bearings or exhaust, and wet vs dry contrast is weak | "Warm / running car" mode: hot brakes / bearings, exhaust leaks, wet patches. Needs thermal-to-RGB registration (calibration with ToF depth) |
| **Ultrasound MEMS microphone** (airborne, 10 x 10 mm) | Sound incl. ultrasound | Leaks and bearing noise only make sound with the engine running or the system under pressure | Running-car mode, or active leak tests (pressurised system / known tone). Leak band ~25-45 kHz |

Their rules, fusion logic and test plans were drafted earlier and are kept in the stage text below, marked **(deferred)**.

### Gaps to decide (hardware)
| Gap | Why it matters | Options |
|---|---|---|
| **No live depth on the head** | The arm moves close to metal; the map from the base cameras can miss things right in front of the head | **Decided (2026-11-20): add one.** Proposal: a multi-zone ToF sensor (8 x 8 zones, e.g. ST VL53L5CX / VL53L8CX; check range and field of view in the datasheet) **replacing** the single-spot laser, so no extra head space is needed; its centre zone gives the stand-off distance. To do: update `params.py`, URDF, drawing |
| **Proximity sensors on boom / elbow** are agreed in the project notes but not in the drawing or URDF | Live backstop if an unmapped object is close to the arm | Add 3-6 small ToF proximity sensors (or capacitive skin) on the boom and elbow |
| **Compute on the robot is not specified** ("battery + compute + drives") | Decides what runs on board vs in the cloud / workshop PC | Small GPU module (Jetson class) on board vs a workshop PC over Wi-Fi |
| **Camera specs** (focal length, pixel size) not fixed | Sets how close the camera must get for small defects (section 5) | Choose once the resolution test (section 9) gives the needed detail per defect |

---

## 2. The shape of the system

Three things run **at the same time** for the whole inspection, with stage logic on top:

```
                    ┌────────────────── Mission controller (state machine, our code) ──────────────────┐
                    │   stage 1 → 2 → 3 → 4 → 5 → 6 → 7 → back to 4 … → 8 → 9                          │
                    └──────────────┬──────────────────────────┬──────────────────────────┬──────────────┘
                                   │                          │                          │
     always on:  SAFETY MONITOR    │   LOCALISATION + MAP      │   RECORDER                │
                 (stop on danger)  │   (where am I, what is    │   (every sensor, time-   │
                                   │    around me)             │    stamped, with pose)    │
```

| Always-on process | Inputs | Does | Platform | Status |
|---|---|---|---|---|
| **Safety monitor** | Laser ToF, proximity sensors, front camera, IMU, motor currents, joint encoders | Hard stop if anything is too close, a motor stalls, or the robot tilts / bumps. Overrides every stage | Small real-time node (C++ or micro-controller), ROS 2 | planned |
| **Self-collision check** | Joint encoders + robot geometry | Blocks arm poses that hit the robot itself (`collide.py` logic) | Our code, from `params.py` | built (offline) |
| **Localisation** | Wheel odometry, IMU, upward cameras (visual odometry against the underbody) | Robot position under the car, in the car's frame | ROS 2 `robot_localization` (EKF) + a visual odometry node | planned |
| **Mapping** | Upward stereo pair, head RGB with known pose, laser ToF | 3D map of the underbody: free space, surfaces, distance to nearest surface | **Isaac ROS nvblox** (fed with stereo depth) | planned |
| **Recorder** | Every sensor + robot pose | Time-stamped log for analysis, replay and reports | ROS 2 bag (mcap) | planned |
| **Health** | Battery, motor / board temperatures, link quality | Return or pause on low battery / overheating | ROS 2 diagnostics | planned |

Everything is wired as a **ROS 2** graph. The mission controller is a state machine (a behaviour tree is also fine) that calls the planners and the perception steps.

---

## 3. The stages

### Stage 0. Start-up and self-test (beside the car, arm folded)
| | |
|---|---|
| **Goal** | Robot is healthy, sensors work, the car is known |
| **Inputs** | Joint encoders, motor currents, all sensors; operator input (make / model / plate) or a photo of the car |
| **Work** | Joint self-test (sweep each joint to 15 % / 85 % of range, as in `localsim/autonomous_inspect.py`); sensor checks (camera frames, ToF reading, probe on a test block; *thermal frame and mic noise floor are deferred*); car identity from the operator or by a VLM reading the car photo |
| **Model / platform** | Our self-test code; VLM (optional, for car identity) |
| **Output** | Pass / fail; car record (make, model, rough length and track) |
| **Exit** | All checks pass → stage 1. Fail → stop and tell the operator |
| **Status** | Self-test built in MuJoCo; rest planned |

### Stage 1. Drive under the car and set up the car frame
| | |
|---|---|
| **Goal** | Robot is under the car, folded (75 mm tall), knows where it is relative to the car |
| **Inputs** | Front camera, upward cameras, IMU, wheel odometry, laser ToF (pointed up: clearance) |
| **Work** | (1) Measure ground clearance before entering: laser ToF upward + upward cameras; abort if clearance < 95 mm. (2) Drive in slowly along the car's centre line. (3) Find the car's wheels (front / upward cameras) and set the **car frame**: origin between the four wheels, x along the car |
| **Model / platform** | **Nav2** for driving; wheel / tyre finder: VLM or a small detector on the front camera; EKF localisation |
| **Runs in parallel** | Safety monitor; mapping starts (nvblox from upward stereo); recorder |
| **Output** | Robot pose in the car frame; first coarse map |
| **Exit** | Under the car, car frame set → stage 2 |
| **Status** | planned |

### Stage 2. Overview sweep (no decisions, fixed pattern)
| | |
|---|---|
| **Goal** | See the whole underbody once, from a distance, and build the 3D map |
| **Why fixed** | At this point nothing is known about the car, so there is nothing to decide. A fixed pattern is predictable, testable and covers everything once |
| **Pattern** | Drive in lanes along the car (centre line, then left and right lanes). At stops every ~30-40 cm: arm in a low "overview" pose, head turns (yaw) and tilts through a fixed sweep. Spacing is set so neighbouring photos overlap by about 60 % |
| **Inputs** | Head RGB (ring light on), ToF (one range / zone grid per photo), upward stereo, robot pose |
| **Model / platform** | Scripted poses (our code); **nvblox** builds the map; Nav2 drives between stops |
| **Runs in parallel** | Safety monitor; localisation; recorder; **first-pass checks start as photos arrive** (stage 3 can run while the sweep continues) |
| **Output** | Keyframes (each with pose), the 3D map |
| **Exit** | Pattern finished → stage 3 (or stage 3 already running) |
| **Status** | Fixed sweep exists in the simulator tour (`TOUR=1`); rest planned |

### Stage 3. Understand the car: parts, first findings, what needs a closer look
| | |
|---|---|
| **Goal** | Know which part is where, and make the list of things to look at closer |
| **Inputs** | Overview keyframes + poses, the 3D map |
| **Work, in parallel per keyframe** | (a) **VLM**: name the visible parts with boxes, and list defects with boxes and confidence (the test in `vlm/` does the defect half). (b) **SAM 2**: turn part boxes into outlines. (c) *(deferred)* Thermal rule: spots more than X deg C above their surroundings. (d) *(deferred)* Ultrasound rule: energy in the leak band (roughly 25-45 kHz) above the noise floor. (e) **Geometry checks** from the map: is a shock / arm straight, are left and right parts the same shape (catches bends without a healthy reference) |
| **Then** | Put every part and finding on the 3D map (the box + the pose + the map give the 3D position). Merge duplicates seen in several photos |
| **Model / platform** | VLM (Gemini 3.1 Pro now, an open-weights VLM later, section 6); SAM 2; our rules |
| **Output** | Part map (which part, where); **candidate list**: each item = position, part, suspected defect(s), confidence, which checks flagged it (VLM, geometry) |
| **Exit** | Candidate list ready → stage 4 |
| **Status** | VLM defect finding **proven on real photos** (mAP50 0.436 vs 0.04 for our trained detector, 41 photos); part naming and geometry checks planned (thermal / ultrasound rules deferred) |

### Stage 4. Plan the close-ups (where to look, how close, from which angle)
| | |
|---|---|
| **Goal** | A short ordered list of camera poses that settles every candidate and covers every must-check part |
| **What earns a close-up** | (1) any candidate with medium confidence (not clearly fine, not clearly bad); (2) any disagreement between checks (a geometry flag with a clean image, or the reverse); (3) **must-check list**: every tyre sidewall and tread, every shock, spring, brake disc, control arm, brake / fuel line runs; (4) any surface not yet seen at enough detail (coverage map) |
| **How close** | From the smallest defect that must be seen: working distance = (defect size / pixels wanted across it) x focal length / pixel pitch. Example with the simulator's camera (74 deg wide, 720 px): ~0.6 mm per pixel at 30 cm, so a 1 mm crack with 3 px needs ~15 cm; a 5 cm oil patch is fine from ~1 m. The real numbers per defect come from the resolution test (section 9). Never closer than ~5 cm (ring-light glare in steel), usually 10-30 cm |
| **From which angle** | Camera within ~45 deg of the surface normal (less glare, sharper); for left / right comparison, the same angle on both sides |
| **Order** | Group by base position (moving the base is slow, the arm is fast), then nearest-next |
| **Model / platform** | Our **coverage / viewpoint planner** (new code); reachability from the arm's IK and **Isaac ROS cuMotion** (or MoveIt 2) against the nvblox map |
| **Output** | Ordered list: base position → arm poses → what to capture at each |
| **Status** | planned (the simulator's camera-aiming code is a start) |

### Stage 5. Move and capture (guarded)
| | |
|---|---|
| **Goal** | Reach each planned pose safely and capture all sensors there |
| **Moves** | Base: **Nav2** to the next base position. Arm: **cuMotion** collision-free path using the map. Last few cm: slow **guarded move** that stops on the laser ToF reading (stand-off) |
| **Capture at each pose** | RGB with ring light (2-3 exposures), ToF range / zone grid; optional small sweep for a ToF surface profile |
| **Runs in parallel** | Safety monitor (can stop any move); proximity sensors; self-collision check; localisation; recorder |
| **Output** | Close-up capture records (all sensors + pose) |
| **Status** | planned; arm aiming math exists in the simulator |

### Stage 6. Judge each close-up
| | |
|---|---|
| **Goal** | For each candidate: defect yes / no, type, severity, confidence, evidence |
| **Work** | (a) **VLM** with the close-up RGB and the sensor facts as text ("ToF 18 cm, surface angle 20 deg"; thermal / audio facts added later in a running-car mode), with a part-specific question (e.g. "is this coil spring broken?", "is the shock body wet with oil?"). (b) Geometry check if the part is a shock / arm / spring. (c) Left / right comparison image pair for suspension parts |
| **Fusion rule** | One record per part and position; severity rises when independent checks agree (e.g. VLM sees a bent shock and the map geometry check confirms it; a thickness reading confirms rust loss); a single weak flag stays "suspected". Thermal / audio agreement is a deferred extra |
| **Model / platform** | VLM; our rules |
| **Output** | Findings with severity and evidence |
| **Status** | VLM judging proven on photos (stage 3 test); fusion planned |

### Stage 7. Contact measurement (only where needed)
| | |
|---|---|
| **Goal** | Measure metal thickness where rust is confirmed on structural metal |
| **Work** | Boom near vertical (force goes along the probe), guarded approach on laser ToF, press until the spring stroke is used, read thickness. **Also measure a nearby clean spot of the same panel**: that is the local reference, since a factory reference will never exist |
| **Model / platform** | Our probe routine; cuMotion for the approach |
| **Output** | Thickness at the rust and at the clean spot; loss in % |
| **Status** | Probe contact simulated in MuJoCo; real readings on rusty metal still to be tested by hand (the project notes) |

### Stage 8. Decide: done, look again, or ask a person
| | |
|---|---|
| **Rules** | Confidence high → accept. Medium → one more look from a different angle or distance (back to stage 4), at most 2 retries. Still unclear → mark "needs a person" with the photos. Stop when every must-check part is covered and every candidate settled, or when the time / battery budget runs out (report what was not covered) |
| **Model / platform** | Mission controller (our code) |
| **Status** | planned |

### Stage 9. Leave and report
| | |
|---|---|
| **Work** | Fold the arm, drive out along the entry path. Report: every finding on the 3D map and a top-down drawing, photos (overview + close-up), thickness numbers, coverage % per part, what needs a person. Short written summary per finding |
| **Model / platform** | Report builder (our code, extends `autonomous_inspect.py`'s HTML report); VLM for the written summary; dashboard (`ISAAC_PLAN.md` phase H) |
| **Status** | Report prototype exists for the MuJoCo demo |

---

## 4. Which model / platform, where

| Job | Choice now | Later / alternative | Licence note |
|---|---|---|---|
| Robot middleware | **ROS 2** | - | Apache-2.0 |
| Driving | **Nav2** | - | Apache-2.0 |
| Arm motion | **Isaac ROS cuMotion** | MoveIt 2 | Check Isaac ROS licence per package; MoveIt 2 is BSD |
| 3D map | **Isaac ROS nvblox** (stereo depth input) | - | Check per package |
| Localisation | `robot_localization` EKF + visual odometry | - | BSD / Apache; avoid GPL SLAM (e.g. ORB-SLAM3 is GPLv3) for a product |
| Defect finding and judging | **VLM in the cloud** (decided 2026-11-20): Gemini 3.1 Pro via Vertex AI (tested) | **Gemini Robotics-ER 2** (`gemini-robotics-er-2-preview`, on our Vertex project, embodied reasoning: pointing, spatial questions), **Cosmos Reason** (open weights, NVIDIA licence, would be self-hosted on a cloud GPU); fine-tuned open VLM if zero-shot is not enough | Gemini: paid API, images leave the site. Open VLM: check each model's licence for commercial use |
| Part outlines | **SAM 2** | - | Apache-2.0 |
| Thickness (thermal, ultrasound deferred) | **Rules / signal processing** (thresholds; band energy later) | Small learned models if rules are not enough | Own code |
| Geometry checks (bends) | **Our code** on the 3D map (straightness, left / right shape match) | - | Own code |
| Simulation | **Isaac Sim** (motion, coverage, sensor placement), MuJoCo (dynamics checks) | - | NVIDIA licence (Isaac Sim), Apache-2.0 (MuJoCo) |
| Synthetic training data | Low priority now (simulated parts too crude for defects, see the project notes 2026-11-20) | Better 3D part models if a learned detector is needed later | - |

**Where it runs (decided 2026-11-20):** safety, localisation, mapping, motion: always on the robot, never dependent on the network. VLM: **cloud**. If the link drops, the robot keeps recording and the images are judged afterwards (falls back to scan-then-analyse).

---

## 5. Data that flows between stages

- **Keyframe / capture record:** time, robot pose, head pose, RGB image, ToF range / zone grid, light settings (thermal image and audio clip added if the deferred sensors return).
- **Part record:** part name, side (front / rear, left / right), 3D position and outline, keyframes that show it.
- **Finding record:** part, defect type, 3D position, severity, confidence, sensors that agree, evidence (capture ids), status (suspected / confirmed / needs a person / cleared), thickness if measured.

All stored with the recording, so any inspection can be replayed and re-judged later with a better model.

---

## 6. VLM details

- **Now:** Gemini 3.1 Pro (`gemini-3.1-pro-preview`, location `global`) through Vertex AI. Zero-shot, JSON boxes. Tested on 41 real photos: mAP50 0.436, about 8 s and 1.5k tokens per photo (`vlm/README.md`).
- **Candidate:** Gemini Robotics-ER 2 (`gemini-robotics-er-2-preview`), checked 2026-11-20: answers on our Vertex project at `global` and `us-central1` (not shown in the API's model list; the streaming variant is not available). It is built for spatial / embodied reasoning (pointing, 3D positions, what is reachable), so it may be better for stage 3 ("which regions need a closer look") and stage 4. **Not yet tested on our photos.**
- **Prompts per stage:** stage 3 = "name parts + list defects with boxes + point at regions worth a closer look"; stage 6 = one part-specific question with the close-up and sensor facts.
- **Next:** (1) run the same real-photo test on Robotics-ER 2 and compare with Gemini 3.1 Pro; (2) test on more healthy photos (false alarms); (3) a cheaper model (Gemini Flash) for the bulk overview pass; (4) fine-tune an open model (LoRA) only if zero-shot is not good enough; (5) measure cost per car once prompts are final.
- **Risks:** confident wrong answers (hallucination) → never act on one weak VLM answer alone (stage 8 rules); boxes are loose → fine for positions, not for measuring size; cloud dependency → the offline fallback above; customer images leave the site → needs agreement.

### Physical AI models: where they fit (decided 2026-11-20)
| Kind | Examples | Decision |
|---|---|---|
| Action models (images in, motor commands out) | GR00T, pi0, OpenVLA, Gemini Robotics | **Not now.** Need hundreds to thousands of demonstrations recorded on our own robot, are trained mostly on table-top arms / humanoids, and are hard to make predictably safe. Maybe later for one fine step (pressing the probe flat) once real robot data exists |
| Embodied-reasoning VLMs | Gemini Robotics-ER 2, Cosmos Reason | **Test as the VLM** (stages 3, 4, 6). They do not replace the motion planner, the safety monitor or the sensor rules |
| World models | Cosmos Predict / Transfer | Not needed now (Cosmos Transfer was tried; it cannot place a defect inside a given box) |

One model can name parts, find defects, point at spots and suggest viewpoints with different prompts. Safety and motion (classical planners), sensor physics (rules) and the final yes / no decision (rules over several pieces of evidence) stay outside it.

## 7. Testing each stage before the next

| Stage | How we test it | Where |
|---|---|---|
| 0-2 | Self-test, driving in, fixed sweep | Isaac Sim / MuJoCo, then a real car with tele-op |
| 3 | VLM on real photos (**done**), then on recorded real sweeps | `vlm/`, real recordings |
| 3 (geometry) | Straightness / left-right checks on the simulated car with bent parts | Isaac Sim (the bent-part geometry exists there) |
| 4-5 | Coverage planner + cuMotion in the simulator with fake findings | Isaac Sim |
| 6 | VLM close-up questions on real close-up photos | `vlm/` |
| 7 | Thickness probe on real rusty plates by hand | Bench |
| 8-9 | Full loop in the simulator with recorded / fake findings | Isaac Sim |

The simulator is used for **motion, coverage, safety and sensor placement**, not for defect recognition (its parts are too crude, the project notes 2026-11-20).

---

## 8. Decisions

| # | Question | Status |
|---|---|---|
| 1 | Real time or scan-then-analyse? | **Recommended: analyse during the scan.** Overview photos go to the cloud VLM as they are taken (many requests in parallel); close-ups are planned per lane or after the sweep and done in the same visit. Safety and motion stay real time on the robot. Falls back to scan-then-analyse if the link drops. *Owner to confirm.* |
| 2 | Where does the VLM run? | **Decided: cloud** (Vertex AI) |
| 3 | Depth sensor on the head? | **Decided: yes.** Multi-zone ToF replacing the laser (part to confirm from the datasheet); then update `params.py`, URDF, drawing |
| 4 | Proximity sensors on boom / elbow | Agreed earlier (the project notes), not yet in the drawing / URDF |
| 5 | Camera choice (focal length, resolution) | Open, after the resolution test |
| 6 | Physical AI models | **Decided:** no action model now; test embodied-reasoning VLMs (Robotics-ER 2, Cosmos Reason) in the VLM slot (section 6) |
| 7 | Real thermal / ultrasound / thickness recordings | **Thermal / ultrasound deferred (engine-off constraint, 2026-11-22); thickness still applies.** Possible with cheap handheld versions** (phone thermal camera, USB ultrasonic microphone or leak detector, handheld ultrasonic thickness gauge) in a workshop and on scrap panels. A few dozen examples per situation is enough to set thresholds. No public underbody dataset known. To do: a recording protocol |
| 8 | Customer images in the cloud | Open: needs agreement from customers / the business |
| 9 | **Placeholder: combining evidence across several angles of the same part** | Open, to discuss at a high level. Today only the stage 8 retry rule (max 2 more looks) and the "independent sensors agree" rule exist. Questions: does each angle get its own VLM verdict and are they voted / merged per part? how are the views of one finding linked (3D position from the map)? what if angles disagree? |
| 10 | **Deferred: thermal-to-RGB registration** (calibration of the two head modules, parallax at 10-30 cm; idea: reproject using ToF depth) | Deferred with the thermal camera |
| 11 | Thermal camera and ultrasound microphone | **Deferred (2026-11-22).** Engine is off during inspection, so neither has a signal. Kept for a future warm / running-car mode |

## 9. First steps, in order

1. **Robotics-ER 2 vs Gemini 3.1 Pro** on the same real photos (cheap, now), plus a "point at regions worth a closer look" question.
2. **Resolution test (cheap, now):** shrink the real test photos to 50 % and 25 %, score the VLM again → how much detail each defect needs → working distances (stage 4) and camera choice.
3. **Healthy-photo test:** run the VLM on more healthy photos → false-alarm rate.
4. **Stage 3 prompt with parts:** ask for parts and defects together; check part naming.
5. **Simulator loop:** fixed sweep (stage 2) + coverage planner (stage 4) + cuMotion moves (stage 5) with fake findings.
6. **Hardware update:** multi-zone ToF on the head, proximity sensors on the arm (`params.py`, URDF, drawing).
7. **Recording protocol** for real thickness data (and ToF on real underbody metal). Thermal / ultrasound deferred.
