# vlm/local_models/: small open models to test against Gemini

Goal: find out whether a small open model (fine-tuned) can replace Gemini for defect finding, running on the robot (e.g. Arduino Ventuno Q, 16 GB shared RAM, 40 TOPS NPU) or a workshop PC. See `docs/INSPECTION_PLAN.md` section 6.

## Photos (`data/`, not in git)
Copied from `gs://training_data_ml/misc/under-body-inspection/data_input/` (the same photos Gemini was tested on):

```
gcloud storage cp -r gs://training_data_ml/misc/under-body-inspection/data_input data/
```

Layout: `data/data_input/<defect>/{context,texture}/*.jpg` (+ 11 loose reference photos and 3 phone videos at the top level).

| Folder | Photos |
|---|---|
| bent_strut_arm | 14 |
| broken_spring | 30 |
| grease | 25 |
| oil_leak | 40 |
| rust | 40 |
| strut_shock_leak | 16 |
| tyre_bulge | 29 |
| tyre_cut_crack | 38 |
| worn_rotor_brake | 38 |
| worn_tyre | 37 |

Notes:
- The folders were sorted automatically and are partly mislabelled; some photos show normal parts. Check before training.
- The hand-drawn boxes (`real_test` 41 photos, `real_train` 15 + 12 healthy) are **not in the bucket**; they live in `~/under_chassis_inspection_robot/` on the Linux machine. Only the Gemini comparison sheets are in `vlm_runs/`. Boxes are needed to score mAP50, so copy those over before benchmarking.
- No healthy-photo folder exists apart from the 12 `real_train` negatives. False-alarm testing needs more.
- Photos have no source / licence record (some are stock watermarked): internal research only.
- 10-40 photos per class is enough to compare models zero-shot, not to fine-tune on. Gemini auto-labels + human check is the plan for growing it.

## Models to test (one subfolder each, added as we go)
| Model | Why | Check |
|---|---|---|
| Gemma 4 E2B / E4B | Built for on-device; listed on Ventuno Q | licence, vision input |
| Qwen 3 VL 4B / Qwen 2.5 VL 7B | Good box grounding; listed on Ventuno Q | licence by size |
| PaliGemma 2 | Made for detection, easy to fine-tune | |
| Florence-2 | Tiny, detection built in | weak reasoning |
| Cosmos Reason / Nemotron Nano VL | NVIDIA stack | size, licence |
| YOLO / RT-DETR (trained on Gemini-labelled data) | Probably the fastest on device | needs labels |

Baseline to beat: Gemini 3.1 Pro zero-shot, mAP50 0.436 on `real_test`.

## Next
1. Copy the labels (`annotations.json`) from the Linux machine, or re-label.
2. Add `sets.py`-style loader pointing at `data/`, one runner per model, same `score.py`.
3. Zero-shot all models; resolution test; healthy-photo test; then LoRA fine-tune the best one.

## Results: presence test, 2026-11-23 (`bench.py`, 120 photos on an M4 Mac, 16 GB)
Test: 10 photos per defect from `data_input/<defect>/context` (ground truth = folder name, folders are noisy) + 20 healthy parts (Kaggle "Normal"). The model lists which of the 11 defect classes it sees. No boxes yet, so this is not mAP. Recall = the folder's class was named. Healthy FA = healthy photos with any defect named.

| Model (runner) | Recall | Healthy FA | Median s/photo |
|---|---|---|---|
| Gemini 3 Flash (Vertex, cloud) | 0.81 | 0/20 | 4.0 |
| MiniCPM-V 4.5, 8B (Ollama) | 0.71 | 20/20 | 4.8 |
| Cosmos-Reason2-2B Q4_K_M, 1.3 GB (llama.cpp) | 0.64 | 14/20 | 1.5 |
| Cosmos-Reason2-2B F16, 4.1 GB (llama.cpp) | 0.62 | 20/20 | 2.0 |
| Gemma 3 4B (Ollama) | 0.47 | 20/20 | 5.5 |
| Qwen2.5-VL 3B (Ollama) | 0.37 | 0/20 | 11.8 |

Findings: 16-bit Cosmos is no better than 4-bit (so quantisation is not the limit; fine-tuning is). Cosmos is the fastest and smallest, best on `bent_strut_arm` (9/10), blind to `broken_spring` (0/10) and `grease` (1/10). Gemma and MiniCPM flag every healthy part. Qwen is cautious but misses bulges, worn tyres and shock leaks.
Caveats: 10 photos per class (one or two photos is noise); noisy folder labels; Qwen's mean time was inflated by stalls (use the median).

Not working in Ollama 0.24.0: MiniCPM-V 4.6 (cannot load) and the Cosmos GGUF (runner crashes). Cosmos runs under `llama-server` with the Ollama blobs (`-m <model blob> --mmproj <projector blob> -c 4096 -ngl 99`), and `bench.py` has a `llamacpp:` backend for it. The GGUFs are community conversions of NVIDIA weights (NVIDIA open model licence).

Reproduce: `python bench.py run ollama:gemma3:4b gemini:gemini-3-flash-preview llamacpp:<label>` then `python bench.py score`.
