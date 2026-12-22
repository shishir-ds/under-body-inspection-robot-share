# train_model: fine-tune the on-device VLM (Cosmos-Reason2-2B, LoRA)

One model answers two questions about a photo: *which defect classes are visible* (presence) and *where* (boxes). Final choice: **v6a** = joint training, vision tower frozen (see `../local_models/README.md` for scores).

```
train_lora.py   training (LoRA; --multitask = joint presence+boxes, --vision = also adapt the vision tower, --smoke = 8-step check)
eval_hf.py      score a model on a benchmark bundle (writes files bench.py can read); --boxes asks for boxes
prepare/        data scripts, run in this order (all outputs go to work/):
                  build_dataset.py    collect photos, Gemini presence labels  -> work/base
                  recheck_dirt.py     drop labels where "rust/grease" is just dirt
                  label_extra.py      label the extra Bing / hand-downloaded photos -> work/extra
                  label_boxes.py      Gemini boxes for all training photos     -> work/extra/boxes.jsonl
                  build_joint.py      final train/val rows (boxes where complete) -> work/joint
                  pack_bundle.py joint   -> work/bundle_joint.tar.gz (images + jsonl for the GPU machine)
                  make_evalbundle.py     -> work/evalbundle2.tar.gz (benchmark photos)
cloud/          run_auto.sh <run name> [--vision]   start the L4 VM, train, evaluate, copy results back
                run_remote.sh (runs on the VM), autoshutdown.sh (stops the VM when idle)
work/           generated data, bundles and trained models. Not in git.
.env            HF_TOKEN, WANDB_API_KEY, NGC_API_KEY. Not in git.
```

The best model (v6a, `joint_frozen`) is only on the VM disk (`~/vlm/train_model/runs/`). Copy it somewhere safe.
