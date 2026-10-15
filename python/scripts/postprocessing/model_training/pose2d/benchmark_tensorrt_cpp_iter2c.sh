#!/bin/bash -l
# Batch-1, end-to-end (frame copy in, inference, keypoints copy out) TensorRT
# C++ latency of the realtime pose2d graph (decode.RealtimePoseModel) for
# iter2b vs the 128-channel head (iter2b_h128, CPU-trained, and iter2c), with
# trt_benchmark/, at each ONNX export's own precision (fp32 and fp16 graphs;
# TensorRT 11 networks are always strongly typed). Exports the realtime ONNX
# files next to each checkpoint first if missing, and caches built engines
# (specific to this GPU and TensorRT version) in ENGINE_DIR.
#
# Needs a CUDA toolkit and TensorRT (headers, libraries, trtexec), e.g. from
# NVIDIA's apt repository: cuda-toolkit-13-4, tensorrt-dev, libnvinfer-bin.
# Run from the repo root.
set -euo pipefail

CUDA_ROOT="/usr/local/cuda"
# Empty for a system install; else a TensorRT tarball's root directory.
TENSORRT_ROOT=""
BUILD_DIR="$HOME/.cache/pose2d_trt_benchmark/build"
ENGINE_DIR="$HOME/.cache/pose2d_trt_benchmark/engines"
CHECKPOINTS_ROOT="bulk_data/motion_prior/2dpose_model/checkpoints"
MODELS=(iter2b iter2b_h128 iter2c)
FRAME_SIZES=(900 450)
N_ITERATIONS=5000
N_WARMUP=1000

repo_root="$(pwd)"
if [ -n "$TENSORRT_ROOT" ]; then
    export LD_LIBRARY_PATH="$TENSORRT_ROOT/lib:${LD_LIBRARY_PATH:-}"
fi
tools_dir="$repo_root/scripts/postprocessing/model_training/pose2d"
source "$repo_root/.venv/bin/activate"

cmake -S "$tools_dir/trt_benchmark" -B "$BUILD_DIR" \
    -DCUDAToolkit_ROOT="$CUDA_ROOT" -DTENSORRT_ROOT="$TENSORRT_ROOT" > /dev/null
cmake --build "$BUILD_DIR" -j > /dev/null
benchmark="$BUILD_DIR/pose2d_trt_benchmark"
mkdir -p "$ENGINE_DIR"

nvidia-smi --query-gpu=name,driver_version --format=csv,noheader
for name in "${MODELS[@]}"; do
    checkpoint_dir="$repo_root/$CHECKPOINTS_ROOT/$name"
    for size in "${FRAME_SIZES[@]}"; do
        stem="$checkpoint_dir/best.realtime$size"
        if [ ! -f "$stem.fp32.onnx" ]; then
            python "$tools_dir/export_model.py" --realtime \
                --frame-size "$size" \
                --checkpoint-path "$checkpoint_dir/best.pt" --output-stem "$stem" \
                --also-fp32
        fi
        for precision in fp32 fp16; do
            engine="$ENGINE_DIR/${name}_realtime${size}_$precision.engine"
            for cuda_graph in "" "--cuda-graph"; do
                echo -n "$name, ${size}px, $precision ONNX, "
                # shellcheck disable=SC2086 -- an empty flag must vanish.
                "$benchmark" "$stem.$precision.onnx" $cuda_graph \
                    --engine-cache "$engine" --iterations "$N_ITERATIONS" \
                    --warmup "$N_WARMUP" | grep "^latency"
            done
        done
    done
done
