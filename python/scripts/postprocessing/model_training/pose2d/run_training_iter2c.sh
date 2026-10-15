#!/bin/bash -l
# iter2c: iter2b with its heatmap head narrowed from 256 to 128 channels
# (prune_head.py keeps the largest-|gamma| channels), fine-tuned on iter2b's
# exact train/val split and recipe. Same as iter2b_h128 in
# run_training_iter2b_variants.sh, but trained on a GPU, as the final 2D pose
# model. Then a QA pass on the same trial as run_qa_iter2b_h128.sh, so the
# summary videos compare directly. Run from the repo root.
set -euo pipefail

DATA_DIR="bulk_data/motion_prior/2dpose_model/labels/rounds/iter2b"
INIT_CHECKPOINT_PATH="bulk_data/motion_prior/2dpose_model/checkpoints/iter2b/best.pt"
CHECKPOINT_DIR="bulk_data/motion_prior/2dpose_model/checkpoints/iter2c"
FRAME_CACHE_ROOT="bulk_data/motion_prior/2dpose_model/frame_cache"
LABELS_ROOT="bulk_data/motion_prior/2dpose_model/labels"
QA_TRIAL_STEM="G213xOGL16_260709__fly005_trial000"
QA_DATA_ROOT="$LABELS_ROOT/ported_lm_predictions"
QA_OUTPUT_DIR="$LABELS_ROOT/rounds/iter2c"
SKELETON_JSON="$LABELS_ROOT/metadata.json"

HEAD_CHANNELS=128
N_EPOCHS=60
PATIENCE=15
BATCH_SIZE=16
LEARNING_RATE=5e-4
BACKBONE_LR_SCALE=0.01
WARMUP_STEPS=30
HEATMAP_SIGMA=1.0
NUM_WORKERS=4
DECODE_WINDOW=5

repo_root="$(pwd)"
tools_dir="$repo_root/scripts/postprocessing/model_training/pose2d"
data_dir="$repo_root/$DATA_DIR"
checkpoint_dir="$repo_root/$CHECKPOINT_DIR"
qa_output_dir="$repo_root/$QA_OUTPUT_DIR"
split_path="$data_dir/train_val_split.json"
mkdir -p "$checkpoint_dir" "$qa_output_dir"

source "$repo_root/.venv/bin/activate"

train_paths=$(python -c "
import json
stems = json.load(open('$split_path'))['train']
print(' '.join(f'$data_dir/{s}_pose.h5' for s in stems))
")
val_paths=$(python -c "
import json
stems = json.load(open('$split_path'))['validation']
print(' '.join(f'$data_dir/{s}_pose.h5' for s in stems))
")

echo "=== Pruning iter2b's head to $HEAD_CHANNELS channels at $(date) ==="
python "$tools_dir/prune_head.py" \
    --checkpoint-path "$repo_root/$INIT_CHECKPOINT_PATH" \
    --output-path "$checkpoint_dir/init_pruned_head.pt" \
    --head-channels "$HEAD_CHANNELS" \
    --override

echo "=== Training at $(date) ==="
# shellcheck disable=SC2086 -- intentional word-splitting, see
# run_training_iter2b.sh.
python "$tools_dir/train.py" \
    --train-h5-paths $train_paths \
    --val-h5-paths $val_paths \
    --checkpoint-dir "$checkpoint_dir" \
    --frame-cache-root "$repo_root/$FRAME_CACHE_ROOT" \
    --n-epochs "$N_EPOCHS" \
    --patience "$PATIENCE" \
    --batch-size "$BATCH_SIZE" \
    --learning-rate "$LEARNING_RATE" \
    --backbone-lr-scale "$BACKBONE_LR_SCALE" \
    --warmup-steps "$WARMUP_STEPS" \
    --heatmap-sigma "$HEATMAP_SIGMA" \
    --num-workers "$NUM_WORKERS" \
    --init-checkpoint-path "$checkpoint_dir/init_pruned_head.pt" \
    --no-pretrained-backbone \
    2>&1 | tee "$checkpoint_dir/train.log"

echo "=== QA: full-trial inference on $QA_TRIAL_STEM at $(date) ==="
python "$tools_dir/predict_unlabeled_frames.py" \
    --checkpoint-path "$checkpoint_dir/best.fp32.pt" \
    --input-path "$repo_root/$QA_DATA_ROOT/${QA_TRIAL_STEM}_pose.h5" \
    --frame-cache-root "$repo_root/$FRAME_CACHE_ROOT" \
    --skeleton-json-path "$repo_root/$SKELETON_JSON" \
    --output-h5-path "$qa_output_dir/${QA_TRIAL_STEM}_qa_full.h5" \
    --output-slp-path "$qa_output_dir/${QA_TRIAL_STEM}_qa_full.slp" \
    --decode-window "$DECODE_WINDOW" \
    --override

echo "=== QA: rendering summary video at $(date) ==="
python "$tools_dir/visualize_predictions.py" \
    --input-path "$qa_output_dir/${QA_TRIAL_STEM}_qa_full.h5" \
    --checkpoint-path "$checkpoint_dir/best.fp32.pt" \
    --frame-cache-root "$repo_root/$FRAME_CACHE_ROOT" \
    --skeleton-json-path "$repo_root/$SKELETON_JSON" \
    --output-path "$qa_output_dir/${QA_TRIAL_STEM}_qa_full_viz.mp4" \
    --crf 23 \
    --override

echo "=== Done at $(date) ==="
