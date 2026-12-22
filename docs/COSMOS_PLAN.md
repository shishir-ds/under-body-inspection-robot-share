# Cosmos Transfer plan (decided 2026-11-12)

Why: the first detector (see `perception/README.md`) scored mAP 0.38 on simulated test images and got 1 of 10 real photos right. The sim-to-real gap is large, so the next step is to make the training images look real.

## Decision
- **Model:** Cosmos Transfer 2.5, the 2B model (`nvidia/Cosmos-Transfer2.5-2B`). It re-renders the look of an image from a control input (edges, depth or segmentation) and keeps the layout, so our existing boxes should stay valid. I did not check the newer Cosmos 3 models.
- **Machine:** GCP `a2-ultragpu-1g` (1 x A100 80 GB, ~$5/hr from memory, check GCP). Start it only for Cosmos runs and stop it afterwards. Isaac Sim itself needs an RT-core GPU (the L4 VM); an A100 has no RT cores and is not supported for Isaac rendering.
- **Memory:** NVIDIA lists ~65.4 GB of GPU memory for single-GPU inference with the 2B model, so it fits in 80 GB but not on a 24 GB L4. One write-up saw 64 GB or more at default settings, so the margin is tight.
- **Doubt:** NIM docs say Hopper or newer with 80 GB; the Cosmos Cookbook lists A100 / H100 as the minimum. If the A100 fails, fall back to an H100 80 GB machine (GCP `a3-highgpu-1g`, from memory).
- **Licence:** code is Apache 2.0; the model weights are under the NVIDIA Open Model License. Commercial-use terms have NOT been read. Read them before shipping anything trained on Cosmos output.

## Open risks (check before any big run)
1. Transfer works on video; our data are stills. Try single frames or very short clips.
2. The re-render may move or change a defect, which would break its box. Test on about 20 images and compare the boxes before and after.
3. Needs >= 100 GB disk for the container and weights.

## Steps
1. Create the VM (your machine, not the old VM - it has no permission): `gcloud compute instances create cosmos-a100 --zone=<zone with A100 80GB> --machine-type=a2-ultragpu-1g --boot-disk-size=300GB --image-family=<NVIDIA GPU deep-learning image> --maintenance-policy=TERMINATE`. Check GPU quota first.
2. Install per the Cosmos Transfer 2.5 quickstart (https://docs.nvidia.com/cosmos/latest/transfer2.5/quickstart_guide.html), Hugging Face access to the model needs accepting its terms.
3. Test on ~20 images of `dataset_v2` with segmentation or edge control; compare boxes and look.
4. If good, re-render the dataset and retrain `perception/` (RT-DETR) on original + re-rendered images; test on the real photos again.
5. Stop the VM.

## What is NOT in git (copy to the new machine)
| What | Where it was | Size |
|---|---|---|
| Dataset | `isaac_out/dataset_v2/` (images, masks, annotations.json, classes.json) | 213 MB |
| Real photos and videos | `data_input/` | 217 MB |
| Photo copies and video frames | `data_work/` (frames/ is read by `eval_real.py`) | 13 MB |
| Textures (only to regenerate images in Isaac) | `isaac_out/textures/` | 99 MB |
| Secrets | `~/.env` (`WANDB_API_KEY`, `NEBIUS_API_KEY`) - never committed | - |
| Python env | `perception_env/` - recreate from `perception/requirements.txt` | ~6 GB |

Paths in `perception/config.yaml` (`data_dir`, `work_dir`, `real_dir`) must be edited for the new machine.
