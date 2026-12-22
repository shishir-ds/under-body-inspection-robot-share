# Under-body inspection robot

A low crawler that drives itself under an unlifted car and inspects the underbody for rust, leaks, loose parts and wear, using an RGB camera, a thermal camera, an airborne ultrasound microphone, a laser distance sensor and an ultrasonic thickness probe. Nothing is built yet: this repo holds the design, a URDF for simulation, and the checks.


## The project in four steps, and where each lives

| Step | What happens | Folder |
|---|---|---|
| 1. Design the robot | Dimensions, weights, joints; the robot model file (URDF) is generated and checked | `crawler_v4/` |
| 2. Simulate | Robot driving under a car in a physics simulator (on a laptop) or a realistic renderer (on the GPU VM) | `crawler_v4/localsim/`, `sim/` |
| 3. Make training images | The GPU simulator renders thousands of car-underbody pictures with rust, leaks, worn tyres and so on, and writes the boxes around each defect | `sim/dataset/` |
| 4. Train and test a defect detector | Learns from those pictures, then is tested on real photos | `perception/` |

Also: `docs/` (how-to notes), `archive/` (old designs, ignore).

## "I want to..." (quick finder)

| I want to | Go to |
|---|---|
| Understand how the robot will inspect a car, stage by stage | `docs/INSPECTION_PLAN.md` |
| Test a vision-language model (Gemini) on real photos | `vlm/README.md` |
| Understand the training data (what exists, how it is labelled) | `docs/DATA.md` |
| Generate more training images | `sim/dataset/` (see `sim/README.md`) |
| Train or test the defect detector | `perception/README.md` |
| Change the robot's size or joints | `crawler_v4/params.py`, then re-run `crawler_v4/tools/make_urdf.py` |
| Check the robot design is sound (reach, stability, collisions) | `crawler_v4/analysis/` |
| Watch the robot drive under a car on a laptop | `crawler_v4/localsim/` |
| Stream the GPU simulator to my Mac | `docs/STREAMING.md` |

## Top-level files and folders
| Path | In plain words |
|---|---|
| `ISAAC_PLAN.md` | Long-term plan for the GPU phase (realistic scene, training data, motion planning, reports). A plan, not code. |
| `README.md` | This guide. |
| `crawler_v4/` | The robot design and its checks (see below). |
| `sim/` | Everything that needs the GPU simulator (Isaac Sim). |
| `perception/` | The defect detector: prepare data, train, evaluate on simulated and real photos. |
| `vlm/` | Tests whether a vision-language model (Gemini) finds defects in real photos without training. It does, far better than our detector. |
| `docs/` | `INSPECTION_PLAN.md` the full autonomous-inspection plan (stages, sensors, models, what runs in parallel); `DATA.md` the training data; `WORKFLOW.md` how the project was built and common traps; `STREAMING.md` live view to a Mac; `COSMOS_PLAN.md` plan to make renders look real with an AI model. |
| `archive/` | Earlier robot designs (v1-v3). Kept for reference. Do not edit. |

### `crawler_v4/` (the current robot; units mm / kg / rad)
`params.py` holds every dimension and limit; all other files read it. Scripts find their own paths, so you can run them from anywhere.

| File or folder | In plain words |
|---|---|
| `params.py` | The one place where sizes, weights and joint limits are written. Change a number here, then regenerate. |
| `tools/make_urdf.py` | Builds the robot model file (`model/crawler_v4.urdf`) from `params.py`. Run after any change to `params.py`. |
| `tools/draw.py` | Draws the robot to scale with dimensions (`outputs/crawler_v4_drawing.svg`). Not yet updated for the newest brackets and cameras. |
| `analysis/check.py` | Checks the robot model: is the structure valid, how big is it folded, how far can it reach, are the motors strong enough, does it tip. |
| `analysis/collide.py` | Moves the arm through its range and reports parts hitting each other or the floor (about 30 s). Simple box-overlap test, not a physics engine. |
| `analysis/stability.py` | Tries many arm poses and checks the robot's balance point stays over its wheels. |
| `localsim/` | Laptop physics simulation (needs `mujoco`; viewers need `viser`). Not the GPU one. |
| `localsim/underbody.py` | The virtual car underbody (an SUV, built by hand from a walk-around video): floor, exhaust, suspension, wheels and a few rust spots. Edit the sizes to model another car. |
| `localsim/build_mjcf.py` | Turns the robot model into a MuJoCo scene (adds floor, joints, motors). Run first; the other `localsim` scripts need its output. |
| `localsim/sim_tests.py` | Physics checks: settle, drive, tip test with the arm raised, probe push. |
| `localsim/inspect_demo.py` | Drives under one rust spot, measures with laser and ultrasound, presses the probe and prints the forces. |
| `localsim/autonomous_inspect.py` | The full demo: the robot visits each rust spot by itself, logs sensors, takes pictures, builds a 3D scan, records a dashboard video and writes an HTML report. Pictures are plain diagnostics, not realistic. |
| `localsim/sim_view.py` | Interactive window to drive the robot and look around. |
| `localsim/view_viser.py` | Browser viewer with sliders for each joint. |
| `model/` | The robot model file. Do not hand-edit; regenerate it with `make_urdf.py`. |
| `outputs/` | Generated drawings and check reports. |

### `sim/` (needs the GPU machine; commands for every task are in `sim/README.md`)
`sim/` holds everything that runs in Isaac Sim, the realistic GPU simulator. It is split by purpose:

**`container/`: start Isaac.** Isaac runs inside Docker; these scripts start and stop it.
| File | In plain words |
|---|---|
| `dev_container.sh` | The one you use daily. `start` launches Isaac (10-20 min the first time while graphics shaders compile), `run <script>` runs one of our scripts inside it, `stop` shuts it down. |
| `run_in_container.sh` | Runs one script in a throwaway Isaac container. Slower, because it recompiles shaders every time. |
| `setup_isaac_vm.sh` | Installs the GPU driver, Docker and Isaac on a brand-new VM. Untested; the current VM was set up another way. |

**`dataset/`: make the training images.** This is the main folder. It produces the labelled pictures the detector learns from.
| File | In plain words |
|---|---|
| `generate_dataset.py` | The generator. Builds the virtual car, points the robot's camera at a part, adds defects, renders the picture and writes the boxes and masks. Settings are passed as `-e NAME=value` (list in `docs/DATA.md`). Can also render the demo tour video. |
| `run_batches.sh` | Runs the generator 300 images at a time, each batch in a fresh process. Always use this instead of calling the generator directly, because one long run silently stops labelling defects. |
| `defects.py` | Makes each defect: rust, oil, grease, worn / cut / bulging tyre, leaking / bent shock, broken spring, bent arm, worn brake disc. Used by the generator. |
| `materials.py` | Paint and texture looks (metal, rubber, concrete) for the car parts. Used by the generator. |
| `textures_procedural.py` | Downloads a small set of free stock textures once. Used by `materials.py`. |
| `textures_real.py` | Cuts your real photos (`data_input/`) into textures, so simulated rust and tyres look like real ones. |
| `merge_datasets.py` | Joins several batches into one dataset and drops stretches of images where defects were drawn but not labelled. |

**`scene/`: prepare the two ingredients the generator needs, the robot and the car.** The generator cannot use our robot file or car layout directly, because they were made for another simulator (MuJoCo on the laptop). These scripts convert them. Run them only when the robot design or the car changes; the converted files already exist.
| File | In plain words |
|---|---|
| `robot_to_usd.py` | Converts the robot design (URDF) into the format Isaac reads (USD), and fixes a weight mistake that appears in the conversion. |
| `export_underbody.py` | Saves the car underbody (floor, exhaust, shocks, wheels) from the laptop simulation into a data file. |
| `underbody_geoms.json` | That data file. The generator reads it every time it builds the car. |
| `check_usd_mass.py` | Checks that the robot's weight in Isaac matches the design. |
| `render_probe.py` | Renders one cube on a floor. If this works, Isaac's rendering works; use it when pictures come out wrong. |

**`demo/`: for showing the project to people, not needed for training data.**
| File | In plain words |
|---|---|
| `stream.sh`, `stream_robot.py` | Show the robot live in Isaac on your Mac, like a video call. Read `docs/STREAMING.md` first. |
| `make_videos.sh` | Turns frames saved by the tour mode into an mp4 video. |
| `load_urdf_check.py` | Loads the robot into Isaac and prints its joints and poses, as a check that the robot imports correctly. |

### `archive/` (reference only; each has the same params / make_urdf / check / draw layout)
| Folder | Design |
|---|---|
| `robot/` | v1: wheeled base with a 1,550 mm column and a 6-axis arm. Rejected (too tall, cannot go under a car). |
| `crawler/` | v2: low crawler with a central riser and a rotating boom. |
| `crawler3/` | v3: boom with a middle joint and a telescoping second half, head tilt 540 degrees. |

## Rebuild
```
cd crawler_v4
python3 tools/make_urdf.py      # writes model/crawler_v4.urdf
python3 analysis/check.py       # prints sizes, reach, loads, stability
python3 analysis/collide.py     # self-collision / floor / joint-direction sweep (about 30 s)
python3 analysis/stability.py   # arm-raised tipping sweep
python3 tools/draw.py           # writes outputs/crawler_v4_drawing.svg (render to PNG with any browser)
```
`make_urdf.py`, `draw.py` need only Python 3; `check.py`, `collide.py`, `stability.py` also need numpy. Scripts find their own paths, so the working directory does not matter.

## Working locally (no GPU needed)
```
git clone https://github.com/shishir-ds/Under-body-inspection-robot.git
cd Under-body-inspection-robot/crawler_v4
python3 -m venv .venv && source .venv/bin/activate && pip install numpy
python3 tools/make_urdf.py && python3 analysis/check.py && python3 analysis/collide.py && python3 analysis/stability.py
```
For local physics and viewing (`localsim/`): `pip install mujoco` for the physics (pybullet has no Python 3.13+ wheel and is not used), and `pip install viser yourdfpy` for the browser joint-slider viewer.
```
python3 localsim/build_mjcf.py   # build the MuJoCo scene from the URDF
python3 localsim/sim_tests.py    # settle / drive / tip / probe-push checks
python3 localsim/inspect_demo.py # inspect a car underbody with all head sensors
mjpython localsim/sim_view.py    # interactive window ('drive' / 'pin' / 'inspect')
python3 localsim/view_viser.py   # browser viewer at http://localhost:8080
```
Isaac Sim / Isaac Lab (the top-level `sim/` folder) need an NVIDIA GPU machine such as the GCP L4 VM and are only needed for synthetic training images and GPU-heavy physics.

## Run in Isaac Sim
```
sim/container/run_in_container.sh sim/demo/load_urdf_check.py   # import + pose check
sim/demo/stream.sh                                    # live view in the WebRTC client (read docs/STREAMING.md first)
```
