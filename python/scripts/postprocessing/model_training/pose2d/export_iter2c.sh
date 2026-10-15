#!/bin/bash -l
# Exports iter2c/best.pt (trained with this pipeline's poseforge2 copy, which
# named it best.pt rather than best.fp32.pt) for deployment, next to it in
# checkpoints/iter2c/:
#   - best.{fp32,fp16}.{onnx,torchscript.pt}: the bare heatmap model;
#   - best.fp16.pt: plain fp16 state_dict for Spotlight's postprocess-recording;
#   - best.realtime{450,900}.{fp32,fp16}.{onnx,torchscript.pt}: the realtime
#     graph (uint8 crop in, sub-pixel keypoints out; see decode.py) for 450px
#     and full 900px crops.
# Run from the repo root.
set -euo pipefail

CHECKPOINT_DIR="bulk_data/motion_prior/2dpose_model/checkpoints/iter2c"
FRAME_SIZES=(450 900)

repo_root="$(pwd)"
checkpoint_dir="$repo_root/$CHECKPOINT_DIR"
export_tool="$repo_root/scripts/postprocessing/model_training/pose2d/export_model.py"
source "$repo_root/.venv/bin/activate"

python "$export_tool" \
    --checkpoint-path "$checkpoint_dir/best.pt" \
    --output-stem "$checkpoint_dir/best" \
    --also-fp32 \
    --override
for size in "${FRAME_SIZES[@]}"; do
    python "$export_tool" --realtime \
        --frame-size "$size" \
        --checkpoint-path "$checkpoint_dir/best.pt" \
        --output-stem "$checkpoint_dir/best.realtime$size" \
        --also-fp32 \
        --override
done
