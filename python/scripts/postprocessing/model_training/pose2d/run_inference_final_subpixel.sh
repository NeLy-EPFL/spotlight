#!/bin/bash -l
# Same as run_inference_final.sh (iter2b/best.pt over every frame of every
# trial, same protected hand labels), but with sub-pixel heatmap decoding
# (decode.decode_heatmaps, 5x5 local soft-argmax) instead of a plain argmax,
# which snapped keypoints to the 60x60 heatmap grid (15px steps in the
# aligned frame) and made them jump between frames. On iter2b's validation
# labels, this lowers mean keypoint error from 7.2 to 5.9px and frame-to-frame
# jitter by ~40%.
#
# Output goes to labels/final_predictions_subpixel/, leaving the original
# argmax predictions in labels/final_predictions/ untouched. Needs a GPU
# (~600k frames). Safe to re-run: already-predicted trials, and
# already-rendered summary videos, are both skipped.
set -euo pipefail

CHECKPOINT_PATH="bulk_data/motion_prior/2dpose_model/checkpoints/iter2b/best.pt"
LABELS_ROOT="bulk_data/motion_prior/2dpose_model/labels"
DATA_ROOT="$LABELS_ROOT/ported_lm_predictions"
OUTPUT_DIR="$LABELS_ROOT/final_predictions_subpixel"
FRAME_CACHE_ROOT="bulk_data/motion_prior/2dpose_model/frame_cache"
FIRST_ROUND_SLP="$LABELS_ROOT/first_round/labels.v005.slp"
CORRECTED_SLP_ITER0C="$LABELS_ROOT/rounds/iter0c/merged_pose2d_iter0c_sample_predictions_corrected.slp"
CORRECTED_SLP_ITER1A="$LABELS_ROOT/rounds/iter1a/merged_pose2d_iter1a_sample_predictions_corrected.slp"
SKELETON_JSON="$LABELS_ROOT/metadata.json"
OUTPUT_SUFFIX="_pose2d_final_predictions_subpixel"
BATCH_SIZE=200
DECODE_WINDOW=5
VIZ_CRF=23

repo_root="$(pwd)"
tools_dir="$repo_root/scripts/postprocessing/model_training/pose2d"
output_dir="$repo_root/$OUTPUT_DIR"
merged_slp_path="$output_dir/merged_pose2d_final_predictions_subpixel.slp"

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

echo "=== Rendering summary videos at $(date) ==="
for h5_path in "$output_dir"/*"$OUTPUT_SUFFIX.h5"; do
    stem="$(basename "$h5_path" "$OUTPUT_SUFFIX.h5")"
    viz_path="$output_dir/${stem}${OUTPUT_SUFFIX}_viz.mp4"
    if [ -f "$viz_path" ]; then
        echo "Skipping $stem (already rendered)"
        continue
    fi
    python "$tools_dir/visualize_predictions.py" \
        --input-path "$h5_path" \
        --checkpoint-path "$repo_root/$CHECKPOINT_PATH" \
        --frame-cache-root "$repo_root/$FRAME_CACHE_ROOT" \
        --skeleton-json-path "$repo_root/$SKELETON_JSON" \
        --output-path "$viz_path" \
        --crf "$VIZ_CRF"
done

echo "=== Done at $(date) ==="
