# perception/ - defect detector

Trains a detector on the Isaac dataset (`isaac_out/dataset_v2`) and tests it on real photos. It does **not** use Isaac: it is plain PyTorch, so it runs on any machine with a GPU.

## Model and licence
RT-DETR (`PekingU/rtdetr_r50vd`) through Hugging Face `transformers`. Chosen because the code is Apache-2.0, so no licence blocker for commercial use (YOLO from Ultralytics is AGPL). **Check the licence of the exact weights you download before any commercial use** - the code licence and the weights licence can differ - and have it reviewed if this becomes a product.

## Run it (new machine)
```
python3 -m venv perception_env && perception_env/bin/pip install -r perception/requirements.txt
# put WANDB_API_KEY=<key> in ~/.env (never commit it), then:
set -a; . ~/.env; set +a
cd perception
python prepare_data.py      # dataset_v2 -> train/val/test COCO files (11 defect classes)
python train.py             # saves best weights by val mAP to <work_dir>/best
python evaluate.py test     # COCO mAP, per-class AP, image-level rates on the simulated test split
python eval_real.py         # runs on data_input photos + data_work/frames, draws boxes
```
Paths (`data_dir`, `work_dir`, `real_dir`) and all settings are in `config.yaml`; edit them for the new machine. Without `WANDB_API_KEY`, training still runs (no W&B). The W&B account used so far is on CoreWeave's host (`forge.coreweave.com`); the key decides the host.

## Files
| File | Role |
|---|---|
| `config.yaml` | All settings (model, image size, epochs, lr, paths, W&B) |
| `common.py` | Class list, letterbox, model builder, prediction decoding |
| `prepare_data.py` | Keeps only the 11 defect classes (dataset_v2 also labels 67 parts), drops boxes < 4 px, splits 80/10/10 balanced by defect type |
| `train.py` | Fine-tunes RT-DETR (AdamW, one-cycle lr, bf16, flip + brightness augmentation), logs to W&B, keeps best by val mAP |
| `evaluate.py` | Scores a simulated split |
| `eval_real.py` | Runs on real photos / frames. Photos are scored per image from the file name (oil -> oil_leak, rust -> rust, worn -> tyre_worn, crack -> tyre_cut); there are no real boxes |
| `results/` | Numbers from run 1 |

## Run 1 results (2026-11-12): dataset_v2, 40 epochs, ~66 min on an L4
Best checkpoint at epoch 21 (val mAP 0.427). Validation and test use **simulated images only**; real photos were used only for the final check, never for training or for choosing a checkpoint.

| Simulated test (201 images) | AP |
|---|---|
| tyre_cut / tyre_bulge / tyre_worn | 0.98 / 0.95 / 0.91 |
| rotor_worn / strut_leak | 0.59 / 0.52 |
| strut_bent / spring_broken / arm_bent | 0.12 / 0.04 / 0.03 |
| rust / oil_leak / grease | 0.02 / 0.02 / 0.002 |
| **overall mAP** | **0.38** |

Image level (score > 0.3): 100 of 187 defect types found, 87 missed, 58 false; 48 of 65 clean images raised no alarm.

**Real photos: 1 of 10 correct** (a worn tyre). Oil-leak and rust photos were labelled `arm_bent` or `oil_leak`; boxes often cover most of the photo. On video frames it fires on floors, tool carts and gloves (false alarms).

### Reading the numbers
- The high tyre/rotor/strut-leak scores come from defects made by swapping the whole part's material (box = whole part). The model probably learned that texture, which will not transfer to real tyres.
- Surface patches (rust, oil, grease) and bent parts score ~0 even in simulation: small boxes in large images, and the sim patches are still flat-looking.
- Sim-to-real gap is large. More image realism and real labelled data are needed before this is usable.

### Ideas, in the order planned (Cosmos choice and VM plan: `docs/COSMOS_PLAN.md`)
1. Realistic training images (better textures / Cosmos Transfer re-render), including more varied parts (about 1,900 of the 2,000 images look at the two front wheels or the shocks).
2. Higher resolution or crops around the target for small patches.
3. Stronger augmentation (blur, noise, colour, JPEG) and real labelled photos mixed in.
