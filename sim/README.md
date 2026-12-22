# sim/: the GPU simulator side (Isaac Sim)

Everything here needs the NVIDIA GPU machine. Isaac runs inside a Docker container that you start once and reuse (the first start takes 10-20 minutes while the graphics shaders compile; later runs take about a minute).

## "I want to..."

| I want to | Run (from the repo root) |
|---|---|
| Start Isaac | `sim/container/dev_container.sh start` |
| Stop Isaac | `sim/container/dev_container.sh stop` |
| **Make training images** | `sim/dataset/run_batches.sh <name> <batches> 300 28 <seed>` (defects) or add `-e HEALTHY=1` for no-defect pictures |
| Join several batches into one dataset | `python3 sim/dataset/merge_datasets.py <out_dir> <batch_dir> <batch_dir> ...` |
| Turn real photos into textures for the simulator | `python3 sim/dataset/textures_real.py` |
| Check Isaac renders at all (when something breaks) | `sim/container/dev_container.sh run sim/scene/render_probe.py` |
| Convert the robot or car for Isaac again | `sim/scene/robot_to_usd.py`, `sim/scene/export_underbody.py` |
| Watch the robot live on my Mac | `sim/demo/stream.sh` (read `docs/STREAMING.md`) |
| Set up a brand-new VM | `sim/container/setup_isaac_vm.sh` (untested) |

Data details and every setting: `docs/DATA.md`.

## What each folder is for

- **`container/`: start Isaac.** Isaac runs inside Docker; these scripts start and stop it. You use `dev_container.sh` daily.
- **`dataset/`: make the training images.** The main folder. The generator renders labelled pictures of the car underbody with defects; the batch script runs it safely; the rest supply defects, paint, textures and merging.
- **`scene/`: prepare the robot and the car for Isaac.** Our robot file and car layout were made for another simulator, so these scripts convert them once. Run them only when the robot design or the car changes. The converted files already exist.
- **`demo/`: show the project to people.** Live stream to a Mac, videos, and a robot import check. Not needed for training data.

Every file in each folder is described, one line each, in the main `README.md` (section "`sim/`").
