cmake_minimum_required(VERSION 3.24)
project(pose2d_trt_benchmark LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# CUDA runtime: pass -DCUDAToolkit_ROOT=<cuda dir> if it isn't on the default
# search path.
find_package(CUDAToolkit REQUIRED)

# TensorRT: pass -DTENSORRT_ROOT=<dir with include/ and lib/>, e.g. an
# extracted TensorRT tarball. Leave unset for a system (apt) install.
set(TENSORRT_ROOT "" CACHE PATH "TensorRT install root")
find_path(TENSORRT_INCLUDE_DIR NvInfer.h HINTS ${TENSORRT_ROOT}/include REQUIRED)
find_library(NVINFER_LIB nvinfer HINTS ${TENSORRT_ROOT}/lib REQUIRED)
find_library(NVONNXPARSER_LIB nvonnxparser HINTS ${TENSORRT_ROOT}/lib REQUIRED)

add_executable(pose2d_trt_benchmark benchmark.cpp)
target_include_directories(
  pose2d_trt_benchmark SYSTEM PRIVATE ${TENSORRT_INCLUDE_DIR}
)
target_link_libraries(
  pose2d_trt_benchmark PRIVATE CUDA::cudart ${NVINFER_LIB} ${NVONNXPARSER_LIB}
)
