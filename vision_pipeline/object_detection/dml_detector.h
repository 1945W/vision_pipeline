#ifndef DIRECTML_DETECTOR_H
#define DIRECTML_DETECTOR_H

#include <onnxruntime_cxx_api.h>
#include <opencv2/opencv.hpp>
#include <array>
#include <atomic>
#include <condition_variable>
#include <mutex>
#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

#include "postProcess.h"
#include "nodes/node_graph.h"
#include "inference_hotpath.h"

extern std::atomic<std::uint64_t> dmlPendingFramesReplaced;

class DirectMLDetector
{
public:
    DirectMLDetector(const std::string& model_path = "", int deviceId = 0, bool cpuOnly = false);
    ~DirectMLDetector();

    std::vector<std::vector<Detection>> detectBatch(const std::vector<cv::Mat>& frames, const NodeGraph::Node& settings);

    void dmlInferenceThread();
    void processFrame(
        const cv::Mat& detection_frame,
        const cv::Mat& source_frame = cv::Mat(),
        std::chrono::steady_clock::time_point frameTimestamp = {});

    bool isReady() const;

    std::chrono::duration<double, std::milli> lastInferenceTimeDML;
    std::chrono::duration<double, std::milli> lastPreprocessTimeDML;
    std::chrono::duration<double, std::milli> lastCopyTimeDML;
    std::chrono::duration<double, std::milli> lastPostprocessTimeDML;
    std::chrono::duration<double, std::milli> lastNmsTimeDML;

    std::condition_variable inferenceCV;
    std::atomic<bool> shouldExit = false;

private:
    Ort::Env env;
    Ort::Session session{ nullptr };
    std::vector<float, InferenceAlignedAllocator<float, 64>> input_tensor_values;
    std::vector<uint16_t, InferenceAlignedAllocator<uint16_t, 64>> input_tensor_half_values;
    std::vector<std::vector<float, InferenceAlignedAllocator<float, 64>>> output_tensor_values;
    std::unique_ptr<Ort::IoBinding> io_binding;
    Ort::Value input_tensor{ nullptr };
    std::vector<Ort::Value> bound_output_tensors;
    Ort::AllocatorWithDefaultOptions allocator;
    std::atomic<bool> model_ready = false;
    bool using_directml_provider = false;

    std::string input_name;
    std::string output_name;
    std::vector<std::string> output_names;
    std::vector<const char*> output_name_ptrs;
    std::vector<int64_t> input_shape;
    std::vector<std::vector<int64_t>> output_shapes;
    std::vector<int64_t> yolo_output_shape{ 0, 0 };
    std::array<int64_t, 4> bound_input_shape{};
    bool has_bound_input_shape = false;
    bool sunpoint_raw_output = false;
    int heat_output_index = -1;
    int box_output_index = -1;
    int offset_output_index = -1;
    int model_input_h = -1;
    int model_input_w = -1;
    bool model_input_static = false;
    bool input_is_float16 = false;
    bool outputs_prebound = false;
    int device_id = 0;
    bool cpu_only = false;
    std::string loaded_model_path;

    cv::Mat preprocessResizeBuffer;
    std::vector<Detection> candidate_buffer;

    std::mutex inferenceMutex;
    bool frameReady = false;
    NodeGraph::FrameStream currentGraphFrame;

    bool initializeModel(const std::string& model_path);
    bool tryInitializeModel(
        const std::string& model_path,
        bool useDirectML,
        GraphOptimizationLevel graphOptimizationLevel,
        const char* providerLabel,
        std::string* error);
    Ort::SessionOptions createSessionOptions(
        bool useDirectML,
        GraphOptimizationLevel graphOptimizationLevel,
        bool enableMemPattern);
    void preprocessFrameToTensor(const cv::Mat& frame, float* dst, int Object_w, int Object_h);
    Ort::MemoryInfo memory_info;
};

#endif // DIRECTML_DETECTOR_H
