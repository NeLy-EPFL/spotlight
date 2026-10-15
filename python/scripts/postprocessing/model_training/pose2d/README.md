# Pose2D model tools and caller scripts

This directory is the canonical home of the 2D pose model's development pipeline: labeling rounds, training, export, and benchmarks. It was developed in poseforge2 until October 2026 (copied here in `2fba211`, then synced back in one go); poseforge2 now only consumes `spotlight.postprocessing`.

## Tools

Reusable, general-purpose CLI tools for the Spotlight 2D pose pipeline: from raw SLEAP predictions, through a human-in-the-loop correction/retraining loop, to a trained `RepVGGPoseModel` checkpoint. Each takes `--input-path`/`--output-path` and other CLI args (run `--help` on any of them for the full list) and aborts if its output already exists unless `--override` is passed. Library code (`model.py`, `dataset.py`, `augment.py`, `io_utils.py`, `geometry.py`, `constants.py`, `decode.py`, `filters.py`, `export.py`) lives in `src/spotlight/postprocessing/pose2d/`. Run everything from `python/`, where `bulk_data` is a symlink to `/mnt/datassd/spotlight/bulk_data` on Sibo's workstation.

### Legacy SLEAP env

`slp_convert_legacy.py --current-to-legacy` and `slp_export_onnx.py` need an isolated `sleap==1.4.1` conda env (the main `.venv` uses `sleap-nn` instead), created once via:

```sh
conda create -y -n sleap -c conda-forge -c nvidia -c sleap/label/dev -c sleap -c anaconda sleap=1.4.1
```

### Single-trial pipeline

Each tool takes one trial in, one trial out:

1. `slp_run_inference.py`: runs `sleap-track` (one model dir for single-instance, two, centroid then centered-instance, for top-down).
2. `slp_apply_alignment.py --align`/`--unalign`: maps points between the raw fullsize video's domain and the aligned (cropped) video's, via the trial's own per-frame affine transforms.
3. `slp_promote_by_confidence.py`: promotes confident, non-redundant predicted instances to user labels.
4. `slp_convert_h5.py --slp-to-h5`/`--h5-to-slp`: converts between a `.slp` and this project's dense, one-row-per-frame `.h5` schema. `--h5-to-slp --append-to existing.slp --priority mine|theirs` incrementally combines trials into one multi-video `.slp`.

Once a trial has a dense pose `.h5`, the `RepVGGPoseModel` tools take over: `cache_video_frames.py` caches its aligned video's frames as JPEG (sequential decode is ~80x faster than the per-frame random seeking training would otherwise do), then `train.py` trains on it, and `infer.py`/`predict_unlabeled_frames.py`/`sample_predictions_after_training.py` (the last runs the second over every trial under a directory, merging the results) run a trained checkpoint back over it. `visualize_predictions.py` renders an annotated QA video for one trial: the model's own per-frame heatmap output (all keypoints pooled into one channel) plus the predicted skeleton, drawn with cv2 and encoded via `pvio`.

### Other tools

`slp_convert_legacy.py`, `slp_export_onnx.py`, `slp_merge.py` (union several single-video `.slp` files with disjoint videos into one), `slp_split_by_video.py` (the inverse: split a merged `.slp` back into one `.slp` per trial), `slp_check_quality.py` (read-only QA over a merged `.slp`'s labeled frames: keypoint visibility, per-edge segment-length outliers, left/right separation), `extract_metadata_from_initial_slp.py` (the real skeleton plus which frames are genuinely hand-labeled, into one JSON other tools take as `--skeleton-json-path`/`--metadata-json-path`), `split_train_val.py` (seeded train/val split that always keeps a well-hand-labeled trial in train), `export_model.py` (see below), and `prune_head.py` (narrow a checkpoint's heatmap head, see below).

### Checkpoints and export

`train.py` saves `best.fp32.pt`/`last.fp32.pt` (training-time RepVGG state dicts) and, whenever training stops, exports them via `pose2d.export.export_checkpoint`: a fused fp16 `state_dict` (`<stem>.fp16.pt`, this project's runtime format), TorchScript (for loading in a different codebase without it), and ONNX. `export_model.py` does the same for any checkpoint, `--also-fp32` adds fp32 TorchScript and ONNX, and `--realtime` exports the realtime graph (see below). Rounds up to iter2c were trained with this pipeline's poseforge2 copy, which named its checkpoints `best.pt`/`last.pt`; scripts that read those existing checkpoints use that name.

### Decoding and real-time inference

All inference tools decode heatmaps with `decode.decode_heatmaps`: a local soft-argmax (heatmap-weighted centroid) in a `--decode-window` (default 5) neighborhood of each keypoint's argmax. A plain argmax (`--decode-window 1`, what every run before October 2026 used) snaps keypoints to the 60x60 heatmap grid, i.e. 15px steps in the 900px aligned frame, which makes predictions visibly jump between frames. On iter2b's validation labels, the default lowers mean keypoint error from 7.2 to 5.9px (aligned-frame px) and frame-to-frame jitter by about 40%. `postprocess-recording` uses the same decoder (`--pose2d.decode-window`).

For real-time use (e.g. a TensorRT engine), `export_model.py --realtime [--frame-size 900]` exports `decode.RealtimePoseModel` instead of the bare heatmap model: uint8 single-channel frames in, `(n, 37, 3)` x/y/score out, with uint8-to-float conversion, resizing, and decoding all in-graph, and the stem conv folded to one input channel (exact, since the model only ever sees a grayscale frame repeated three times). Its outputs match `predict_unlabeled_frames.py`'s. TensorRT 11 networks are strongly typed, so an fp16 engine needs the `*.fp16.onnx` export. `filters.OneEuroFilter` is a matching causal temporal filter for the stream of predictions; its defaults (tuned at 396 fps) halve the remaining jitter again with under one frame of lag.

`trt_benchmark/` is a small CMake/C++ program that builds a TensorRT engine from a realtime ONNX export and times end-to-end per-frame latency (uint8 frame host to device, inference, keypoints device to host; pinned memory; optionally with CUDA graphs), as it would be deployed. See `benchmark_tensorrt_cpp_iter2c.sh`.

### Cheaper architectures

`train.py --head-channels N` narrows the heatmap head (default 256) and `--input-size S` trains at a smaller input (default 450; cached 450px frames are resized on the fly, heatmaps shrink to about S/7.5). `export_model.py` takes the same `--input-size`. To fine-tune a narrower head from a trained checkpoint, first run `prune_head.py` on it (keeps the head channels with the largest BatchNorm `|gamma|`) and pass its output as `--init-checkpoint-path`; a randomly initialized head learns far more slowly on the few hand labels. A smaller input needs a higher `--backbone-lr-scale` (0.1) than a same-size fine-tune, since a model trained at 450 does poorly at other scales. All tools read the head width (and keypoint count) from the checkpoint itself (`model.load_pose_model`, or `model.head_shape` for the runtime format); `train.py` defaults `--head-channels` to its `--init-checkpoint-path`'s. The inference tools other than `export_model.py` still assume a 450px input.

## Caller scripts

Hardcoded-parameter orchestration scripts for this project's specific dataset (no CLI args), chaining the reusable tools above over the actual data under `bulk_data/motion_prior/2dpose_model/`. When a round's config changes, write a new file rather than editing an old one, so every past run's exact invocation stays readable straight from git history.

### Running another round

Say the last round is `<prev>` and the new one is `<next>`:

1. **Sample predictions:** copy the latest `run_inference_iter*.sh` to `run_inference_<prev>.sh`, then set `CHECKPOINT_PATH`, `OUTPUT_DIR`, and `OUTPUT_SUFFIX` to `<prev>`, and append the previous round's corrected `.slp` to `--corrected-slp-paths`. Run it.
2. **Correct:** open `labels/rounds/<prev>/merged_pose2d_<prev>_sample_predictions.slp` in the SLEAP GUI, fix it, and save it next to it as `..._corrected.slp`.
3. **Train:** copy the latest `run_training_iter*.sh` to `run_training_<next>.sh`, then set `CORRECTED_SLP` (step 2's output), `INIT_CHECKPOINT_PATH` (`<prev>/best.fp32.pt`, or `best.pt` for rounds up to iter2c), `DATA_DIR`, and the checkpoint directory to `<next>`. Run it, and check the QA video it renders.
4. **Ship:** copy the `<stem>.fp16.pt` that `train.py` exports to `src/spotlight/assets/models/` for `postprocess-recording`, and export the realtime graph for real-time use. `export_iter2c.sh` does all exports for one checkpoint; optionally, copy `run_inference_final_iter2c.sh` to re-predict every frame of the training trials.

Each round trains only on the latest corrected `.slp`, not on the union of all rounds' corrections.

### Bootstrapping the dataset (one-time, already done)

`run_test_round.sh` validated the pipeline end to end on the original hand-labeled batch (`labels/first_round/`) and produced `labels/metadata.json`. Then, for the 29-trial LM-ported dataset:

`copy_lm_predictions_locally.py` copies each trial's existing LM prediction from the NAS locally, `port_lm_pred_to_aligned.sh` runs each through legacy-to-current conversion, alignment, and confidence promotion (writing throwaway intermediates to `labels/pipeline_intermediates/`, and the final `*_slp16_aligned_promoted.slp` to `labels/ported_lm_predictions/`), `port_preexisting_handlabels.py` substitutes the original hand labels back in wherever they exist, `convert_promoted_to_h5.sh` converts each trial's final `.slp` to `*_pose.h5`, and `cache_all_trial_frames.py` caches every trial's video frames as JPEG. `labels/train_val_split_29trials.json` is that dataset's train/val split.

`sync_spotlight_recordings.sh` mirrors the raw Spotlight recordings themselves (not this pipeline's own derived data) from the NAS into `bulk_data/motion_prior/spotlight_recordings/`, excluding the bulkiest, least pose-relevant per-trial data (behavior/muscle images).

### Training loop

Each round has its own `run_training_iter<round>.sh` (hardcoded hyperparameters as shell variables) and `run_inference_iter<round>.sh` (spot-checks the resulting checkpoint over a random per-trial sample, merging the predictions into one `.slp` for GUI review). Checkpoints land in `checkpoints/<round>/`; each round's own data and sample predictions land in `labels/rounds/<round>/`.

- **iter0c**: first stable checkpoint, trained from ImageNet weights on the full LM-ported + confidence-promoted dataset.
- **iter1a**, **iter2a**: successive rounds fine-tuned on hand-corrected labels only (no pseudo-labels), warm-started from the previous round's checkpoint. Each rebuilds its own training data from that round's own corrected `.slp` (still under GUI review between rounds), and each inference script chains in every prior round's `--corrected-slp-paths` so a new checkpoint never silently overwrites an earlier correction.
- **iter2b**: a sibling of iter2a, not a continuation from it: same warm start (`iter1a/best.pt`), same training data, but `--heatmap-sigma 1.0` instead of iter2a's 2.0 (see `constants.HEATMAP_SIGMA`), to isolate that one hyperparameter's effect. This is the default production model (`assets/models/pose2d_model.fp16.pt`).
- **iter2c**: iter2b with a 128-channel head (see below), shipped as `assets/models/pose2d_model_iter2c.fp16.pt` but not the default.

`run_training_iter2a.sh`/`run_training_iter2b.sh`/`run_training_iter2c.sh` finish with a QA pass: exhaustive (every frame) inference on one small trial with the resulting checkpoint, then a `visualize_predictions.py` summary video, landing alongside that round's own training data in `labels/rounds/<round>/` as `<trial>_qa_full.{h5,slp}`/`<trial>_qa_full_viz.mp4`: a fast visual sanity check, and a same-trial comparison point across rounds.

`run_inference_final.sh` is the exhaustive, all-trial, all-frame pass (as opposed to every other inference script's per-round 2000-frame spot check), using `iter2b/best.pt`. Output goes to `labels/final_predictions/`. It was run with a plain argmax; `run_inference_final_subpixel.sh` reruns it with sub-pixel decoding into `labels/final_predictions_subpixel/`.

`iter0` and `iter0b` were quick hyperparameter-testing rounds (tuning batch size, learning rate, and the backbone/head LR split); `iter0c` is the first checkpoint trained with settings that stuck.

### Sub-pixel decoding and real-time benchmarks (iter2b)

- `run_qa_iter2b_subpixel.sh`: iter2b's QA pass (same trial as `run_training_iter2b.sh`'s) with sub-pixel decoding, into `labels/rounds/iter2b_subpixel/`, for a side-by-side comparison with the original, jumpy argmax QA video.
- `benchmark_tensorrt_iter2b.sh`: batch-1 TensorRT fp16 latency of the bare heatmap model vs the end-to-end realtime export, via `trtexec`.
- `benchmark_tensorrt_cpp_iter2c.sh`: end-to-end batch-1 latency of the realtime export through the TensorRT C++ API (`trt_benchmark/`). Needs the CUDA toolkit and TensorRT development packages (e.g. `cuda-toolkit-13-4`, `tensorrt-dev`, `libnvinfer-bin` from NVIDIA's apt repository).

TensorRT C++ latency on an RTX 3080 Ti (TensorRT 11.4, CUDA 13.4; uint8 crop in, in-graph resize and decoding, keypoints out; median of 5000 frames, CUDA graph on):

| Model | Input | fp32 ONNX | fp16 ONNX |
| --- | --- | --- | --- |
| iter2b | 900 | 1.113 ms | 0.446 ms |
| iter2b_h128 | 900 | 1.039 ms | 0.424 ms |
| iter2b | 450 | 1.038 ms | 0.349 ms |
| iter2b_h128 | 450 | 0.948 ms | 0.324 ms |

On GPU, the 128-channel head saves only 5–7%. CUDA graphs save about 0.04 ms; copying a 900x900 frame in takes about 0.11 ms.

### Cheaper architecture variants (iter2b_*)

`run_training_iter2b_variants.sh` fine-tunes iter2b into smaller-input and narrower-head variants on iter2b's own split (see its header for the recipe; it was run on CPU, the four first variants in parallel). `run_qa_iter2b_h128.sh` is the QA pass for the most promising one, into `labels/rounds/iter2b_h128/`. `evaluate_heldout.py` computes held-out accuracy and jitter for a list of checkpoints. Results on iter2b's 61 held-out labeled frames (aligned-frame px, 5x5 sub-pixel decoding), jitter on 2x600 consecutive frames, and batch-1 CPU latency (ONNX Runtime, 8 threads, i9-11900K, realtime graph with a uint8 900px frame in):

| Model | Input | Head | Mean err | Median | p90 | Jitter | CPU latency |
| --- | --- | --- | --- | --- | --- | --- | --- |
| iter2b | 450 | 256 | 5.92 | 4.68 | 9.94 | 6.83 | 19.9 ms |
| iter2b_h128 | 450 | 128 | 5.92 | 4.75 | 9.94 | 7.16 | 14.7 ms |
| iter2b_h64 | 450 | 64 | 6.22 | 4.78 | 10.23 | 6.82 | 12.9 ms |
| iter2b_in384 | 384 | 256 | 6.52 | 4.98 | 11.11 | 6.84 | 13.4 ms |
| iter2b_in384_h128 | 384 | 128 | 6.44 | 4.97 | 10.90 | 7.44 | 10.2 ms |
| iter2b_in320 | 320 | 256 | 7.04 | 5.47 | 12.02 | 8.24 | 9.7 ms |

`iter2b_h128` matches iter2b at 74% of its CPU latency; on the full QA trial, its predictions are within 0.8px (median) of iter2b's. `iter2b_h64` was stopped by hand after 44 epochs (still slowly improving); the others stopped early.

### iter2c

iter2c is `iter2b_h128` retrained on a GPU: `run_training_iter2c.sh` (prune, fine-tune, QA pass into `labels/rounds/iter2c/`), `export_iter2c.sh` (all exports into `checkpoints/iter2c/`), and `run_inference_final_iter2c.sh` (every frame of every training trial, into `labels/final_predictions_iter2c/`). On the same held-out frames as above, it has a mean error of 5.87px (median 4.64, p90 10.05) and jitter of 7.54; on the full QA trial, its predictions are within 0.9px (median) of iter2b's. TensorRT C++ latency (fp16, CUDA graph): 0.427 ms at 900px, 0.324 ms at 450px.
