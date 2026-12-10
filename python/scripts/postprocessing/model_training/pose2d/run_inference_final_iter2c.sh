#!/bin/bash -l
# Same as run_inference_final_subpixel.sh (every frame of every training
# trial, same protected hand labels, 5x5 sub-pixel decoding), but with the
# final iter2c checkpoint, into labels/final_predictions_iter2c/. Skips the
# summary videos, which need the source videos on the NAS (render them with
# visualize_predictions.py if needed). Needs a GPU. Safe to re-run:
# already-predicted trials are skipped.
set -euo pipefail

CHECKPOINT_PATH="bulk_data/motion_prior/2dpose_model/checkpoints/iter2c/best.pt"
LABELS_ROOT="bulk_data/motion_prior/2dpose_model/labels"
DATA_ROOT="$LABELS_ROOT/ported_lm_predictions"
OUTPUT_DIR="$LABELS_ROOT/final_predictions_iter2c"
FRAME_CACHE_ROOT="bulk_data/motion_prior/2dpose_model/frame_cache"
FIRST_ROUND_SLP="$LABELS_ROOT/first_round/labels.v005.slp"
CORRECTED_SLP_ITER0C="$LABELS_ROOT/rounds/iter0c/merged_pose2d_iter0c_sample_predictions_corrected.slp"
CORRECTED_SLP_ITER1A="$LABELS_ROOT/rounds/iter1a/merged_pose2d_iter1a_sample_predictions_corrected.slp"
SKELETON_JSON="$LABELS_ROOT/metadata.json"
OUTPUT_SUFFIX="_pose2d_final_predictions_iter2c"
BATCH_SIZE=200
DECODE_WINDOW=5

repo_root="$(pwd)"
tools_dir="$repo_root/scripts/postprocessing/model_training/pose2d"
output_dir="$repo_root/$OUTPUT_DIR"
merged_slp_path="$output_dir/merged_pose2d_final_predictions_iter2c.slp"

source "$repo_root/.venv/bin/activate"

echo "=== Predicting every trial at $(date) ==="
python "$tools_dir/sample_predictions_after_training.py" \
    --checkpoint-path "$repo_root/$CHECKPOINT_PATH" \
    --data-root "$repo_root/$DATA_ROOT" \
    --output-dir "$output_dir" \
    --frame-cache-root "$repo_root/$FRAME_CACHE_ROOT" \
    --first-round-slp-path "$repo_root/$FIRST_ROUND_SLP" \
    --corrected-slp-paths "$repo_root/$CORRECTED_SLP_ITER0C" "$repo_root/$CORRECTED_SLP_ITER1A" \
    --skeleton-json-path "$repo_root/$SKELETON_JSON" \
    --output-suffix "$OUTPUT_SUFFIX" \
    --merged-slp-path "$merged_slp_path" \
    --batch-size "$BATCH_SIZE" \
    --decode-window "$DECODE_WINDOW"

echo "=== Done at $(date) ==="
