#!/bin/bash -l
# QA pass for iter2b_h128 (128-channel heatmap head, see
# run_training_iter2b_variants.sh): same trial and sub-pixel decoding as
# run_qa_iter2b_subpixel.sh, so its summary video compares directly with
# iter2b's. Run from the repo root.
set -euo pipefail

CHECKPOINT_PATH="bulk_data/motion_prior/2dpose_model/checkpoints/iter2b_h128/best.pt"
LABELS_ROOT="bulk_data/motion_prior/2dpose_model/labels"
QA_TRIAL_STEM="G213xOGL16_260709__fly005_trial000"
QA_DATA_ROOT="$LABELS_ROOT/ported_lm_predictions"
OUTPUT_DIR="$LABELS_ROOT/rounds/iter2b_h128"
FRAME_CACHE_ROOT="bulk_data/motion_prior/2dpose_model/frame_cache"
SKELETON_JSON="$LABELS_ROOT/metadata.json"
DECODE_WINDOW=5

repo_root="$(pwd)"
tools_dir="$repo_root/scripts/postprocessing/model_training/pose2d"
output_dir="$repo_root/$OUTPUT_DIR"
mkdir -p "$output_dir"

source "$repo_root/.venv/bin/activate"

echo "=== QA: full-trial inference on $QA_TRIAL_STEM at $(date) ==="
python "$tools_dir/predict_unlabeled_frames.py" \
    --checkpoint-path "$repo_root/$CHECKPOINT_PATH" \
    --input-path "$repo_root/$QA_DATA_ROOT/${QA_TRIAL_STEM}_pose.h5" \
    --frame-cache-root "$repo_root/$FRAME_CACHE_ROOT" \
    --skeleton-json-path "$repo_root/$SKELETON_JSON" \
    --output-h5-path "$output_dir/${QA_TRIAL_STEM}_qa_full.h5" \
    --output-slp-path "$output_dir/${QA_TRIAL_STEM}_qa_full.slp" \
    --decode-window "$DECODE_WINDOW"

echo "=== QA: rendering summary video at $(date) ==="
python "$tools_dir/visualize_predictions.py" \
    --input-path "$output_dir/${QA_TRIAL_STEM}_qa_full.h5" \
    --checkpoint-path "$repo_root/$CHECKPOINT_PATH" \
    --frame-cache-root "$repo_root/$FRAME_CACHE_ROOT" \
    --skeleton-json-path "$repo_root/$SKELETON_JSON" \
    --output-path "$output_dir/${QA_TRIAL_STEM}_qa_full_viz.mp4" \
    --crf 23

echo "=== Done at $(date) ==="
