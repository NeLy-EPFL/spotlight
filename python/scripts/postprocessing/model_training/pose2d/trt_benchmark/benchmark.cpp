// Batch-1 latency of a pose2d realtime ONNX graph (see
// `decode.RealtimePoseModel`: uint8 (1, 1, S, S) aligned crop in,
// (1, n_keypoints, 3) x/y/score out) through the TensorRT C++ API, the way the
// recording software would run it: per frame, copy the frame to the GPU,
// run the engine, copy the keypoints back, and wait for them.
//
// Usage:
//   pose2d_trt_benchmark <model.onnx> [--fp16] [--cuda-graph] [--iterations N] [--warmup N] [--engine-cache path]
//       [--input-raw frame.u8] [--output-raw keypoints.bin]
//
// Precision: the network is strongly typed, i.e. runs at the ONNX graph's own
// precision (fp32 for a `*.fp32.onnx` export, fp16 for `*.fp16.onnx`), the
// only mode TensorRT 11 supports. With TensorRT 10 only, `--fp16` instead
// builds an fp32 graph weakly typed with fp16 kernels allowed (the older
// setup, deprecated since 10.12 and removed in 11), for comparison.
//
// `--input-raw` reads one S*S uint8 frame (default: random pixels) and
// `--output-raw` writes the resulting keypoints in the output's own dtype
// (float32 or float16), for checking the engine's output against PyTorch.
// With `--engine-cache`, a serialized engine is loaded from that path if it
// exists, or built and saved there.

#include <NvInfer.h>
#include <NvOnnxParser.h>
#include <cuda_runtime_api.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <iterator>
#include <memory>
#include <random>
#include <string>
#include <vector>

namespace {

#define CHECK_CUDA(call)                                                \
  do {                                                                  \
    cudaError_t status = (call);                                        \
    if (status != cudaSuccess) {                                        \
      std::cerr << "CUDA error at " << __FILE__ << ":" << __LINE__      \
                << ": " << cudaGetErrorString(status) << std::endl;     \
      std::exit(1);                                                     \
    }                                                                   \
  } while (0)

void Fail(const std::string& message) {
  std::cerr << "Error: " << message << std::endl;
  std::exit(1);
}

class Logger : public nvinfer1::ILogger {
 public:
  void log(Severity severity, const char* message) noexcept override {
    if (severity <= Severity::kWARNING) std::cerr << message << std::endl;
  }
};

struct Options {
  std::string onnx_path;
  bool fp16 = false;
  bool cuda_graph = false;
  int iterations = 2000;
  int warmup = 500;
  std::string engine_cache;
  std::string input_raw;
  std::string output_raw;
};

Options ParseArgs(int argc, char** argv) {
  Options options;
  for (int i = 1; i < argc; ++i) {
    std::string arg = argv[i];
    auto next = [&]() -> std::string {
      if (i + 1 >= argc) Fail("missing value for " + arg);
      return argv[++i];
    };
    if (arg == "--fp16") {
      options.fp16 = true;
    } else if (arg == "--cuda-graph") {
      options.cuda_graph = true;
    } else if (arg == "--iterations") {
      options.iterations = std::stoi(next());
    } else if (arg == "--warmup") {
      options.warmup = std::stoi(next());
    } else if (arg == "--engine-cache") {
      options.engine_cache = next();
    } else if (arg == "--input-raw") {
      options.input_raw = next();
    } else if (arg == "--output-raw") {
      options.output_raw = next();
    } else if (options.onnx_path.empty()) {
      options.onnx_path = arg;
    } else {
      Fail("unexpected argument " + arg);
    }
  }
  if (options.onnx_path.empty()) Fail("no ONNX model given");
#if NV_TENSORRT_MAJOR >= 11
  if (options.fp16) Fail("--fp16 needs TensorRT 10 (removed in TensorRT 11)");
#endif
  return options;
}

std::vector<char> ReadFile(const std::string& path) {
  std::ifstream file(path, std::ios::binary);
  if (!file) Fail("cannot read " + path);
  return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
}

// Strongly typed unless `--fp16`; TensorRT 11 networks always are, and
// deprecate the flag.
uint32_t NetworkFlags([[maybe_unused]] const Options& options) {
#if NV_TENSORRT_MAJOR < 11
  if (!options.fp16) {
    return 1U << static_cast<uint32_t>(
               nvinfer1::NetworkDefinitionCreationFlag::kSTRONGLY_TYPED);
  }
#endif
  return 0;
}

// Builds a serialized engine from `options.onnx_path`, with the (dynamic)
// batch dimension of every input fixed to 1.
std::vector<char> BuildEngine(const Options& options, Logger& logger) {
  std::unique_ptr<nvinfer1::IBuilder> builder(
      nvinfer1::createInferBuilder(logger));
  std::unique_ptr<nvinfer1::INetworkDefinition> network(
      builder->createNetworkV2(NetworkFlags(options)));
  std::unique_ptr<nvonnxparser::IParser> parser(
      nvonnxparser::createParser(*network, logger));
  if (!parser->parseFromFile(
          options.onnx_path.c_str(),
          static_cast<int>(nvinfer1::ILogger::Severity::kWARNING))) {
    Fail("failed to parse " + options.onnx_path);
  }

  std::unique_ptr<nvinfer1::IBuilderConfig> config(
      builder->createBuilderConfig());
#if NV_TENSORRT_MAJOR < 11
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  if (options.fp16) config->setFlag(nvinfer1::BuilderFlag::kFP16);
#pragma GCC diagnostic pop
#endif
  nvinfer1::IOptimizationProfile* profile =
      builder->createOptimizationProfile();
  for (int i = 0; i < network->getNbInputs(); ++i) {
    nvinfer1::ITensor* input = network->getInput(i);
    nvinfer1::Dims dims = input->getDimensions();
    dims.d[0] = 1;
    for (auto selector : {nvinfer1::OptProfileSelector::kMIN,
                          nvinfer1::OptProfileSelector::kOPT,
                          nvinfer1::OptProfileSelector::kMAX}) {
      profile->setDimensions(input->getName(), selector, dims);
    }
  }
  config->addOptimizationProfile(profile);

  std::unique_ptr<nvinfer1::IHostMemory> serialized(
      builder->buildSerializedNetwork(*network, *config));
  if (!serialized) Fail("engine build failed");
  const char* data = static_cast<const char*>(serialized->data());
  return {data, data + serialized->size()};
}

double Percentile(std::vector<double> values, double fraction) {
  std::sort(values.begin(), values.end());
  return values[static_cast<size_t>(fraction * (values.size() - 1))];
}

}  // namespace

int main(int argc, char** argv) {
  Options options = ParseArgs(argc, argv);
  Logger logger;

  std::vector<char> engine_data;
  if (!options.engine_cache.empty() && std::ifstream(options.engine_cache)) {
    engine_data = ReadFile(options.engine_cache);
  } else {
    auto start = std::chrono::steady_clock::now();
    engine_data = BuildEngine(options, logger);
    double build_s = std::chrono::duration<double>(
                         std::chrono::steady_clock::now() - start)
                         .count();
    std::printf("engine build: %.1f s\n", build_s);
    if (!options.engine_cache.empty()) {
      std::ofstream(options.engine_cache, std::ios::binary)
          .write(engine_data.data(), engine_data.size());
    }
  }

  std::unique_ptr<nvinfer1::IRuntime> runtime(
      nvinfer1::createInferRuntime(logger));
  std::unique_ptr<nvinfer1::ICudaEngine> engine(
      runtime->deserializeCudaEngine(engine_data.data(), engine_data.size()));
  if (!engine) Fail("engine deserialization failed");
  std::unique_ptr<nvinfer1::IExecutionContext> context(
      engine->createExecutionContext());
  if (engine->getNbIOTensors() != 2) Fail("expected one input, one output");
  const char* input_name = engine->getIOTensorName(0);
  const char* output_name = engine->getIOTensorName(1);
  if (engine->getTensorIOMode(input_name) != nvinfer1::TensorIOMode::kINPUT) {
    std::swap(input_name, output_name);
  }
  nvinfer1::DataType output_type = engine->getTensorDataType(output_name);
  if (engine->getTensorDataType(input_name) != nvinfer1::DataType::kUINT8 ||
      (output_type != nvinfer1::DataType::kFLOAT &&
       output_type != nvinfer1::DataType::kHALF)) {
    Fail("expected a uint8 input and a float32 or float16 output");
  }
  const size_t output_element_bytes =
      output_type == nvinfer1::DataType::kHALF ? 2 : 4;

  nvinfer1::Dims input_dims = engine->getTensorShape(input_name);
  input_dims.d[0] = 1;
  context->setInputShape(input_name, input_dims);
  nvinfer1::Dims output_dims = context->getTensorShape(output_name);
  size_t input_size = 1;
  for (int i = 0; i < input_dims.nbDims; ++i) input_size *= input_dims.d[i];
  size_t output_size = 1;
  for (int i = 0; i < output_dims.nbDims; ++i) output_size *= output_dims.d[i];
  const size_t output_bytes = output_size * output_element_bytes;
  std::printf("input %s: %zu uint8, output %s: %zu %s\n", input_name,
              input_size, output_name, output_size,
              output_element_bytes == 2 ? "float16" : "float32");

  // Pinned host buffers, as a real-time pipeline would use for async copies.
  uint8_t* host_input = nullptr;
  void* host_output = nullptr;
  void* device_input = nullptr;
  void* device_output = nullptr;
  CHECK_CUDA(cudaMallocHost(reinterpret_cast<void**>(&host_input), input_size));
  CHECK_CUDA(cudaMallocHost(&host_output, output_bytes));
  CHECK_CUDA(cudaMalloc(&device_input, input_size));
  CHECK_CUDA(cudaMalloc(&device_output, output_bytes));
  context->setTensorAddress(input_name, device_input);
  context->setTensorAddress(output_name, device_output);

  if (!options.input_raw.empty()) {
    std::vector<char> frame = ReadFile(options.input_raw);
    if (frame.size() != input_size) Fail("--input-raw has the wrong size");
    std::copy(frame.begin(), frame.end(), host_input);
  } else {
    std::mt19937 rng(0);
    std::uniform_int_distribution<int> pixel(0, 255);
    for (size_t i = 0; i < input_size; ++i) host_input[i] = pixel(rng);
  }

  cudaStream_t stream;
  CHECK_CUDA(cudaStreamCreate(&stream));
  auto enqueue_frame = [&]() {
    CHECK_CUDA(cudaMemcpyAsync(device_input, host_input, input_size,
                               cudaMemcpyHostToDevice, stream));
    if (!context->enqueueV3(stream)) Fail("enqueueV3 failed");
    CHECK_CUDA(cudaMemcpyAsync(host_output, device_output, output_bytes,
                               cudaMemcpyDeviceToHost, stream));
  };
  // One run outside any capture, so TensorRT finishes its lazy setup first.
  enqueue_frame();
  CHECK_CUDA(cudaStreamSynchronize(stream));

  cudaGraphExec_t graph_exec = nullptr;
  if (options.cuda_graph) {
    cudaGraph_t graph;
    CHECK_CUDA(cudaStreamBeginCapture(stream, cudaStreamCaptureModeGlobal));
    enqueue_frame();
    CHECK_CUDA(cudaStreamEndCapture(stream, &graph));
    CHECK_CUDA(cudaGraphInstantiate(&graph_exec, graph, 0));
    CHECK_CUDA(cudaGraphDestroy(graph));
  }
  auto run_frame = [&]() {
    if (graph_exec) {
      CHECK_CUDA(cudaGraphLaunch(graph_exec, stream));
    } else {
      enqueue_frame();
    }
    CHECK_CUDA(cudaStreamSynchronize(stream));
  };

  for (int i = 0; i < options.warmup; ++i) run_frame();
  std::vector<double> latencies_ms;
  latencies_ms.reserve(options.iterations);
  for (int i = 0; i < options.iterations; ++i) {
    auto start = std::chrono::steady_clock::now();
    run_frame();
    latencies_ms.push_back(std::chrono::duration<double, std::milli>(
                               std::chrono::steady_clock::now() - start)
                               .count());
  }
  std::printf(
      "latency (ms, %d frames, %s%s): median %.3f, p90 %.3f, p99 %.3f, "
      "max %.3f\n",
      options.iterations,
      options.fp16 ? "weakly typed fp16" : "graph precision",
      options.cuda_graph ? ", CUDA graph" : "", Percentile(latencies_ms, 0.5),
      Percentile(latencies_ms, 0.9), Percentile(latencies_ms, 0.99),
      Percentile(latencies_ms, 1.0));

  if (!options.output_raw.empty()) {
    std::ofstream(options.output_raw, std::ios::binary)
        .write(static_cast<const char*>(host_output), output_bytes);
  }

  if (graph_exec) CHECK_CUDA(cudaGraphExecDestroy(graph_exec));
  CHECK_CUDA(cudaStreamDestroy(stream));
  CHECK_CUDA(cudaFree(device_input));
  CHECK_CUDA(cudaFree(device_output));
  CHECK_CUDA(cudaFreeHost(host_input));
  CHECK_CUDA(cudaFreeHost(host_output));
  return 0;
}
