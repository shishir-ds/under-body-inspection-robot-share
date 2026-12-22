# Training and test data

What exists, where, how it was made. Paths are on the Isaac VM (`~/under_chassis_inspection_robot/`). Most data is **not in git**. History and next steps live in the project notes; keep this file short and current.

## 1. Datasets

| Name | What | Images | Where | Use |
|---|---|---|---|---|
| `dataset_v4` | `dataset_v3_final` + 480 healthy views (36% have no defect) | 2,510 | `isaac_out/dataset_v4/`, bucket `dataset_v4/` | Newest training set (run 3) |
| `dataset_v3_final` | Simulated, 11 defect + 67 part classes, tight boxes | 2,030 | `isaac_out/dataset_v3_final/` | Run 2 |
| `dataset_v2` | Older sim set, inconsistent boxes | 2,000 | `isaac_out/dataset_v2/` | Baseline only |
| Real photos | Web photos sorted by defect (`texture/`, `context/`), **no boxes** | 307 (+11 first photos, 3 videos, 137 frames) | `data_input/`, `data_work/frames/` | Textures + weak test |
| Real test set | 41 real photos with boxes drawn by Claude (rough, ±5-10%), review sheets | 41 | `real_test/` | Real-box scoring |
| Free-camera tests | First `FREE=1` tests, not reviewed yet | 9 + 16 | `isaac_out/free_h_shock`, `free_h_rotor` | Experiment |

Nothing real is used for training yet. Real photos are texture sources for the simulator and test material.

## 2. How the simulated images are made

Isaac Sim 6.0 renders a virtual car underbody (about 100 boxes/cylinders, approximate proportions) with the robot's head camera. Labels come from the renderer.

- **Script:** `sim/dataset/generate_dataset.py` (`DATASET=1 LOOK2=1`); defects from `sim/dataset/defects.py`; textures from `sim/dataset/textures_real.py` and others.
- **Per image:** random garage light, robot pose aimed at a chosen part, defects placed only on visible surfaces, ring light on the camera, random work light under the car. Auto-exposure on the car parts. 720 x 960 px portrait JPEG; masks are PNG.
- **Kept only if:** at least 4 annotations, under 35% background, target part at least 250 px.
- **Batches:** one long Isaac process went bad after ~850 images (defects drawn, not labelled). Use `sim/dataset/run_batches.sh` (300 images per fresh process); a health check and a merge-time filter catch the rest.
- **`FREE=1` (new):** camera detached from the arm, placed 20-65 cm from the target part with its own ring light, so shocks, springs, rotors and arms can be framed as close-ups. Needs the target to fill at least 5% of the image. Not yet used at scale.

| Defect | How it is made |
|---|---|
| rust | Ragged 3D patches, real-photo textures |
| oil_leak, grease | Procedural grime halo, glossy core, drips / dark smears |
| tyre_worn, tyre_cut, tyre_bulge | Tyre material swapped for a real-photo texture; worn also hides tread |
| strut_leak | Oil-streak texture on the shock |
| strut_bent, arm_bent, spring_broken | Part tilted; broken spring hides one coil |
| rotor_worn | Rotor material swapped for a real-photo texture |

## 3. Labels

COCO-style `annotations.json` + `classes.json` + `masks/NNNNNN.png`. 78 classes = 67 parts + 11 defects; the detector trains on the 11 defects only (`perception/prepare_data.py`).

- **Image fields:** `target` (part aimed at), `defects` (visible and annotated: use this), `defects_placed` (generator intent, not ground truth).
- **Annotation fields:** `bbox [x,y,w,h]`, `category_id`, `area`, `prim`, `bbox_full` (v3: old whole-object box).
- **Box meaning (v3):** each view is rendered with and without defects from the same pose; only changed pixels count. Patch defects get one tight box per patch (regions within 25 px merge; under 60 px dropped). Whole-part swaps (tyre_*, strut_leak) get one box around all changes on the part. Weakness: oil leaks are built from several pieces and get overlapping boxes (merge from masks still to do).

## 4. Numbers

**`dataset_v3_final`** (2,030 images, 19,791 boxes): about 216-219 images per defect type; 20% have no defect. Camera target: front wheels 1,317, rear wheels 438, shocks 173, rotors 26, arms 26, other 26, springs 24.

**Healthy batches** (`HEALTHY=1`, 480 images: `v3h_b1/b2`, `v3hh_b1/b2`): 97% wheel views; only 14 of shocks/arms/springs/rotors/parts. **`dataset_v4`** = v3_final + these = 2,510 images, 23,685 boxes.

**Split** (`perception/prepare_data.py`, seed 0): 80/10/10 balanced by defect type. Validation picks the best epoch; test scored once. Real photos are never used for training.

## 5. Known problems

1. **Camera skew:** ~65% front wheels; shocks, springs, rotors, arms about 1-9% each. Arm-camera poses rarely frame these parts as clear close-ups (also true for healthy views). Spare tyre blocks rear parking. Plan: `FREE=1`.
2. **No proper healthy views** for shocks, springs, arms, rotors, plain surfaces (only wheels).
3. Oil/grease boxes over-split; oil photos are ground stains the simulator does not model.
4. Renders still look artificial (Cosmos Transfer tested; cannot place defects in given boxes, see `docs/COSMOS_PLAN.md`).
5. Boxes checked by eye on small samples; real test boxes are rough.
6. **Licence:** the real photos have no source or licence record (web search, some watermarked or AI-made). Internal research only. Before any product: record sources or remove them and redo what used them.

## 6. Results (RT-DETR `PekingU/rtdetr_r50vd`, `perception/README.md`)

| | Run 1 (v2) | Run 2 (v3_final) | Run 3 (v4) |
|---|---|---|---|
| Simulated test mAP (different splits) | 0.380 | 0.373 | 0.332 |
| 10 named real photos right | 1 | 5 | 2 |
| 183 folder photos, expected defect found | 24 | 54 | 45 |
| Rust fires on own / other folders | 5% / 2% | 95% / 21% | 55% / 2% |
| Worn tyre fires on own / other folders | 15% / 5% | 90% / 77% | 80% / 55% |
| Real test (41 photos) mAP50 | - | 0.049 | 0.035 |

Run 3: best validation mAP 0.389 (epoch 10). Healthy wheels made rust and worn tyre more selective but did not fix real-photo scores. Details: `perception/results/`, `isaac_out/perception_v3/`, `isaac_out/perception_v4/`, W&B project `crawler-defect-detector`.

## 7. Where things live

- **In git:** code (`sim/`, `perception/`), docs, small results. Branch `tight-defect-boxes`.
- **Not in git:** `isaac_out/` (datasets, textures, weights), `data_input/`, `data_work/`, `real_test/`, `~/.env` (W&B, Nebius keys).
- **Bucket** `gs://training_data_ml/misc/under-body-inspection/`: `dataset_v2/`, `dataset_v4/`, `cosmos_test/`, `inpaint_test/`, `models/best`, `real_photos/` (the first 14 reference photos / videos + video frames), `data_input/` (all 321 files of `data_input/`: the 307 sorted photos + the 14 first files; uploaded 2026-11-22), `vlm_runs/<model>__<set>/compare/` (Gemini vs hand-label comparison sheets).
- **Kept on disk:** `dataset_v3`, `v3r_b1..b4` (pieces of v3_final), `perception*` run folders, `diag_h_*` diagnostics.

## 8. Regenerate

```
python3 sim/dataset/textures_real.py                                   # textures from real photos (host)
sim/container/dev_container.sh start                                           # 10-20 min shader compile
sim/dataset/run_batches.sh <prefix> <batches> 300 28 <seed>              # defects
sim/dataset/run_batches.sh <prefix> 2 200 0 <seed> -e HEALTHY=1          # healthy views (add -e FREE=1 -e HEALTHY_GROUP=shock|coil|rotor|arm|surface|wheel)
python3 sim/dataset/merge_datasets.py <out_dir> <dir>[:<first N>] <dir> ...
cd perception && python prepare_data.py && python train.py && python evaluate.py test && python eval_real.py && python eval_folders.py
```
Switches: `TIGHT=0`, `REAL=0`, `UFILL=0`, `HEALTHY=1`, `HEALTHY_GROUP`, `FREE=1`, `FREE_MINFRAC`, `GROW`, `CHG`, `MINPX`, `MINSIDE`, `AEMODE=mean`, `P3SAVE=1`, `FOCUS`/`FORCE`, `SEED`, `DS_DIR`.
