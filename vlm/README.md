# vlm/: can a vision-language model find the defects? (zero-shot test first)

Question: instead of training our own detector on simulated images, can a general VLM (Gemini on Vertex AI) find defects in real photos? This folder tests that without any training, on the same real photos with reference boxes the detector was scored on.

| File | What it does |
|---|---|
| `prompts.py` | The 11 defect names with a one-line meaning each, and the prompt that asks for boxes as JSON. |
| `gemini_client.py` | Sends one photo + prompt to Gemini (REST call using your `gcloud` login; nothing is printed or stored except the answer). |
| `sets.py` | Loads the photo sets and hand labels: `real_test` (41 photos) and `real_train` (15 boxed + 12 healthy). |
| `run_zero_shot.py` | Runs the model on every photo of a set; one answer file per photo (cached, safe to re-run). Output goes to `isaac_out/vlm_runs/` (not in git). |
| `score.py` | Scores the answers against the labels with the same metrics as `perception/eval_real_boxes.py`: mAP / mAP50, found vs labelled photos, false alarms, recall at IoU 0.3, and alarms on healthy photos. |

## Run
```
python vlm/run_zero_shot.py --set real_test --limit 3          # smoke test on 3 photos
python vlm/run_zero_shot.py --set real_test
python vlm/run_zero_shot.py --set real_train
python vlm/score.py ~/under_chassis_inspection_robot/isaac_out/vlm_runs/gemini-3.1-pro-preview__real_test real_test
```
Needs `requests`, `Pillow`, `torch`, `torchmetrics` (use `perception_env`) and a logged-in `gcloud` with access to the Vertex project (`GOOGLE_CLOUD_PROJECT`, default `<your-gcp-project>`).

## Reading the results
The reference boxes are rough (+-5-10% of the image) and not an expert's, so judge mAP50 and recall at IoU 0.3 as rough numbers. For reference the trained detector scored real-box mAP50 0.049 (run 2) and 0.035 (run 3).

Note: this sends the photos to Google's API. The photos have no source / licence record (internal research only).

## Results (2026-11-20, `gemini-3.1-pro-preview`, zero-shot, no training; ~8 s and ~1.5k tokens per photo)
| | Trained detector run 2 / run 3 | Gemini zero-shot |
|---|---|---|
| `real_test` (41 photos), mAP50 | 0.049 / 0.035 | **0.436** (mAP 0.157) |
| `real_train` (15 boxed + 12 healthy), mAP50 | not measured | 0.529 |

On `real_test`, found / labelled photos: rust 5/5, oil 7/7, grease 3/3, worn tyre 5/6, cut tyre 7/7, bulge 2/2, shock leak 4/4, broken spring 4/4, worn rotor 5/5. Recall at IoU 0.3: 4/5, 4/7, 3/3, 4/6, 7/7, 2/2, 2/4, 2/4, 5/5.
`real_train` healthy photos: 7 of 12 clean; 5 alarms (3 rust on surface rust of otherwise normal arms/springs, 1 shock leak on a glossy new spring, 1 broken spring on a spring I labelled intact: may be a miss of mine).

How to read this: the reference boxes are rough, every `real_test` photo contains a defect (so false alarms on healthy parts are only measured on the 12 healthy photos), the sets are small, and "false alarms" for rust are mostly un-labelled real rust. It still shows a general VLM beats our simulator-trained detector by a large margin on real photos.
