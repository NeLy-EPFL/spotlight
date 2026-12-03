#!/bin/bash -l
# Batch-1 TensorRT (FP16) latency for iter2b: the bare heatmap model (host
# still has to copy 37x60x60 heatmaps back and decode them) vs the end-to-end
# realtime graph (decode.RealtimePoseModel: uint8 single-channel frame in,
# sub-pixel-decoded 37x3 keypoints out), at 450px and 900px input frames.
# Needs an NVIDIA driver and TensorRT's `trtexec` on PATH. Run from the repo
# root. Exports the ONNX files next to the checkpoint first if missing.
#
# Read "Latency" (end to end, including host<->device copies) and "GPU
# Compute Time" from each run's summary.
set -euo pipefail

CHECKPOINT_PATH="bulk_data/motion_prior/2dpose_model/checkpoints/iter2b/best.pt"
N_ITERATIONS=2000

repo_root="$(pwd)"
checkpoint_dir="$(dirname "$repo_root/$CHECKPOINT_PATH")"
export_tool="$repo_root/scripts/postprocessing/model_training/pose2d/export_model.py"

source "$repo_root/.venv/bin/activate"

if [ ! -f "$checkpoint_dir/best.fp32.onnx" ]; then
    python "$export_tool" --checkpoint-path "$repo_root/$CHECKPOINT_PATH" \
        --output-stem "$checkpoint_dir/best" --also-fp32
fi
for size in 450 900; do
    if [ ! -f "$checkpoint_dir/best.realtime$size.fp32.onnx" ]; then
        python "$export_tool" --realtime --frame-size "$size" \
            --checkpoint-path "$repo_root/$CHECKPOINT_PATH" \
            --output-stem "$checkpoint_dir/best.realtime$size" --also-fp32
    fi
done

run_trtexec() {
    local label="$1" onnx="$2" shape="$3"
    for cuda_graph in "" "--useCudaGraph"; do
        echo "=== $label ${cuda_graph:-(no CUDA graph)} ==="
        trtexec --onnx="$onnx" --fp16 --shapes="image:$shape" \
            --iterations="$N_ITERATIONS" --warmUp=500 --useSpinWait $cuda_graph \
            2>&1 | grep -E "^\[.*\] (Latency|GPU Compute Time|Throughput):"
    done
}

run_trtexec "heatmap model, 3ch float 450 in" \
    "$checkpoint_dir/best.fp32.onnx" 1x3x450x450
run_trtexec "realtime, 1ch uint8 450 in" \
    "$checkpoint_dir/best.realtime450.fp32.onnx" 1x1x450x450
run_trtexec "realtime, 1ch uint8 900 in (in-graph resize)" \
    "$checkpoint_dir/best.realtime900.fp32.onnx" 1x1x900x900
