#!/bin/bash -l
# Latency-motivated architecture variants of iter2b, each fine-tuned from
# iter2b/best.pt on iter2b's exact train/val split and hyperparameters (see
# run_training_iter2b.sh), changing only:
#   - input size (384 or 320 instead of 450; frames are resized on the fly,
#     heatmaps shrink to 48x48 or 40x40), all weights transferred. These use
#     a 10x higher backbone LR than iter2b: iter2b's own weights do badly at
#     a different input scale (val error 2.9px at 450, 29px at 384, in 450px
#     units), and with iter2b's near-frozen backbone (0.01) the error barely
#     moved in the first epochs;
#   - heatmap head width (128 or 64 instead of 256 channels): iter2b's head is
#     first narrowed with prune_head.py (keeping the largest-|gamma|
#     channels), which converged far faster than a randomly initialized
#     128-channel head (val error ~90px after 3 epochs, vs 17px for the
#     pruned head before any fine-tuning).
# Pass variant names as arguments to run only those (default: all).
# Runs all variants in parallel, splitting CPU threads between them (written
# for a GPU-less machine; on a GPU, run them one after another instead).
# Each variant's best.fp32.pt (best.pt in the existing runs, trained with this
# pipeline's poseforge2 copy) is saved every time val error improves, so killing
# a run early still leaves a usable checkpoint. Run from the repo root.
set -euo pipefail

DATA_DIR="bulk_data/motion_prior/2dpose_model/labels/rounds/iter2b"
INIT_CHECKPOINT_PATH="bulk_data/motion_prior/2dpose_model/checkpoints/iter2b/best.pt"
CHECKPOINTS_ROOT="bulk_data/motion_prior/2dpose_model/checkpoints"
FRAME_CACHE_ROOT="bulk_data/motion_prior/2dpose_model/frame_cache"

N_EPOCHS=60
PATIENCE=15
BATCH_SIZE=16
LEARNING_RATE=5e-4
WARMUP_STEPS=30
HEATMAP_SIGMA=1.0
NUM_WORKERS=2
THREADS_PER_RUN=4

# name input_size head_channels backbone_lr_scale
VARIANTS=(
    "iter2b_in384 384 256 0.1"
    "iter2b_in320 320 256 0.1"
    "iter2b_h128 450 128 0.01"
    "iter2b_in384_h128 384 128 0.1"
    "iter2b_h64 450 64 0.01"
)

repo_root="$(pwd)"
data_dir="$repo_root/$DATA_DIR"
split_path="$data_dir/train_val_split.json"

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

for variant in "${VARIANTS[@]}"; do
    read -r name input_size head_channels backbone_lr_scale <<< "$variant"
    if [ $# -gt 0 ] && [[ ! " $* " =~ " $name " ]]; then
        continue
    fi
    checkpoint_dir="$repo_root/$CHECKPOINTS_ROOT/$name"
    mkdir -p "$checkpoint_dir"
    init_checkpoint_path="$repo_root/$INIT_CHECKPOINT_PATH"
    if [ "$head_channels" != 256 ]; then
        python "$repo_root/scripts/postprocessing/model_training/pose2d/prune_head.py" \
            --checkpoint-path "$init_checkpoint_path" \
            --output-path "$checkpoint_dir/init_pruned_head.pt" \
            --head-channels "$head_channels" \
            --override
        init_checkpoint_path="$checkpoint_dir/init_pruned_head.pt"
    fi
    echo "=== Training $name (input $input_size, head $head_channels) at $(date) ==="
    # shellcheck disable=SC2086 -- intentional word-splitting, see
    # run_training_iter2b.sh.
    OMP_NUM_THREADS="$THREADS_PER_RUN" python "$repo_root/scripts/postprocessing/model_training/pose2d/train.py" \
        --train-h5-paths $train_paths \
        --val-h5-paths $val_paths \
        --checkpoint-dir "$checkpoint_dir" \
        --frame-cache-root "$repo_root/$FRAME_CACHE_ROOT" \
        --n-epochs "$N_EPOCHS" \
        --patience "$PATIENCE" \
        --batch-size "$BATCH_SIZE" \
        --learning-rate "$LEARNING_RATE" \
        --backbone-lr-scale "$backbone_lr_scale" \
        --warmup-steps "$WARMUP_STEPS" \
        --heatmap-sigma "$HEATMAP_SIGMA" \
        --num-workers "$NUM_WORKERS" \
        --input-size "$input_size" \
        --head-channels "$head_channels" \
        --init-checkpoint-path "$init_checkpoint_path" \
        --no-pretrained-backbone \
        > "$checkpoint_dir/train.log" 2>&1 &
done
wait
echo "=== Done at $(date) ==="
