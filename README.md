# Under-body inspection robot

An autonomous crawler that drives under an unlifted car and inspects the underbody for rust, leaks, loose parts and wear. This repository is a curated, shareable copy of the project.

## Honest status

| Area | Status |
|---|---|
| Mechanical design (v4, v5) | Done as a concept: URDF, reach, torque, stability and self-collision checks (`crawler_v4/`, `crawler_v5/`). Not manufacturing drawings. |
| Simulation | Isaac Sim garage scene with a car underbody and the robot, publishing cameras, depth and range sensors over ROS 2 (`sim/`). |
| Autonomy (in simulation) | Wheel-odometry + IMU localisation scored against ground truth, visual odometry, 3D underbody map, Nav2 route sweep, MoveIt 2 arm planning, ToF safety gate (`sim/ros2/`). |
| Perception | Zero-shot vision-language model vs a detector trained on simulated images (`vlm/`, `perception/`). |
| Hardware | **Bench stage only**: IMU wired and verified, controller/motor/camera chosen (`hardware/`, `docs/WIRING_LOG.md`, `docs/HARDWARE_BOM.md`). There is no finished robot. |

## Key measured result

On 41 real photos with rough reference boxes (±5-10% of the image; see `docs/DATA.md` for how they were made), a general vision-language model used zero-shot scored **mAP50 0.436**. A detector trained only on simulated images scored **0.049** (0.035 in a later run) on the same photos. The reference boxes are rough and the set is small, so treat this as indicative. Details: `vlm/README.md`, `perception/README.md`.

## Where to look

- `docs/INSPECTION_PLAN.md`: the full autonomous inspection plan.
- `sim/ros2/README.md`: the simulation and ROS 2 bridge, with results and the problems that cost time.
- `sim/ros2/results_views/inspection_sim.mp4`: an inspection run in simulation.
- `docs/PROJECT_GUIDE.md`: the original file-by-file guide.

## What is not included

The real photos used for testing (no source or licence record), raw per-photo model outputs, generated datasets and model weights, earlier robot designs, and point-cloud files. Some paths in scripts point at the original machines and need editing to run elsewhere.
