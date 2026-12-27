#define _WINSOCKAPI_
#include <winsock2.h>
#include <Windows.h>
#include <dml_provider_factory.h>
#include <wrl/client.h>
#include <iostream>
#include <thread>
#include <atomic>
#include <chrono>
#include <limits>
#include <algorithm>
#include <cmath>
#include <opencv2/dnn.hpp>
#include <dxgi.h>
#include <utility>
#include <filesystem>
#include "path_utf8.h"
#include <memory>
#include <unordered_map>
#include <stdexcept>

#include "dml_detector.h"
#include "runtime/thread_loops.h"
#include "cv_vision_pipeline.h"
#include "nodes/vision_runtime.h"

std::atomic<std::uint64_t> dmlPendingFramesReplaced{0};
#include "postProcess.h"
#include "capture.h"
#include "runtime/input_state.h"
#include "other_tools.h"

namespace
{
bool tryInt64ToInt(int64_t value, int* out)
{
    if (!out)
    {
        return false;
    }

    if (value < static_cast<int64_t>(std::numeric_limits<int>::min()) ||
        value > static_cast<int64_t>(std::numeric_limits<int>::max()))
    {
        return false;
    }

    *out = static_cast<int>(value);
    return true;
}

float sigmoidFloat(float x)
{
    if (x >= 0.0f)
    {
        const float z = std::exp(-x);
        return 1.0f / (1.0f + z);
    }
    const float z = std::exp(x);
    return z / (1.0f + z);
}

float softplusFloat(float x)
{
    if (x > 20.0f) return x;
    if (x < -20.0f) return std::exp(x);
    return std::log1p(std::exp(x));
}

bool isShape4(const std::vector<int64_t>& shape)
{
    return shape.size() == 4 && shape[0] > 0 && shape[1] > 0 && shape[2] > 0 && shape[3] > 0;
}

size_t nchwOffset(int batch, int channel, int y, int x, int channels, int height, int width)
{
    return (((static_cast<size_t>(batch) * static_cast<size_t>(channels) + static_cast<size_t>(channel))
        * static_cast<size_t>(height) + static_cast<size_t>(y)) * static_cast<size_t>(width))
        + static_cast<size_t>(x);
}

int findOutputIndex(const std::vector<std::string>& names, const char* wanted)
{
    for (int i = 0; i < static_cast<int>(names.size()); ++i)
    {
        if (names[i] == wanted)
            return i;
    }
    return -1;
}

OrtLoggingLevel getDmlOrtLogLevel()
{
    return config.verbose ? ORT_LOGGING_LEVEL_WARNING : ORT_LOGGING_LEVEL_ERROR;
}

std::vector<Detection> decodeSunPointRaw(
    const float* heat,
    const std::vector<int64_t>& heatShape,
    const float* box,
    const std::vector<int64_t>& boxShape,
    const float* offset,
    const std::vector<int64_t>& offsetShape,
    int batchIndex,
    int ObjectW,
    int ObjectH,
    float confThreshold,
    float nmsThreshold,
    int maxDetections,
    std::chrono::duration<double, std::milli>* nmsTime)
{
    std::vector<Detection> detections;
    if (!heat || !box || !offset || !isShape4(heatShape) || !isShape4(boxShape) || !isShape4(offsetShape))
        return detections;

    const int batch = static_cast<int>(heatShape[0]);
    const int classes = static_cast<int>(heatShape[1]);
    const int gridH = static_cast<int>(heatShape[2]);
    const int gridW = static_cast<int>(heatShape[3]);
    if (batchIndex < 0 || batchIndex >= batch || classes <= 0 || gridH <= 0 || gridW <= 0)
        return detections;
    if (boxShape[0] != heatShape[0] || boxShape[1] != 4 || boxShape[2] != heatShape[2] || boxShape[3] != heatShape[3])
        return detections;
    if (offsetShape[0] != heatShape[0] || offsetShape[1] != 2 || offsetShape[2] != heatShape[2] || offsetShape[3] != heatShape[3])
        return detections;

    const float strideX = static_cast<float>(ObjectW) / static_cast<float>(gridW);
    const float strideY = static_cast<float>(ObjectH) / static_cast<float>(gridH);
    detections.reserve(static_cast<size_t>(std::max(maxDetections, 16)));

    for (int c = 0; c < classes; ++c)
    {
        for (int y = 0; y < gridH; ++y)
        {
            for (int x = 0; x < gridW; ++x)
            {
                const size_t heatIdx = nchwOffset(batchIndex, c, y, x, classes, gridH, gridW);
                const float heatLogit = heat[heatIdx];
                const float score = sigmoidFloat(heatLogit);
                if (score <= confThreshold)
                    continue;

                bool isPeak = true;
                for (int yy = std::max(0, y - 1); yy <= std::min(gridH - 1, y + 1) && isPeak; ++yy)
                {
                    for (int xx = std::max(0, x - 1); xx <= std::min(gridW - 1, x + 1); ++xx)
                    {
                        if (yy == y && xx == x)
                            continue;
                        const size_t neighborIdx = nchwOffset(batchIndex, c, yy, xx, classes, gridH, gridW);
                        if (heat[neighborIdx] > heatLogit)
                        {
                            isPeak = false;
                            break;
                        }
                    }
                }
                if (!isPeak)
                    continue;

                const float offX = sigmoidFloat(offset[nchwOffset(batchIndex, 0, y, x, 2, gridH, gridW)]);
                const float offY = sigmoidFloat(offset[nchwOffset(batchIndex, 1, y, x, 2, gridH, gridW)]);
                const float centerX = (static_cast<float>(x) + offX) * strideX;
                const float centerY = (static_cast<float>(y) + offY) * strideY;

                const float left = softplusFloat(box[nchwOffset(batchIndex, 0, y, x, 4, gridH, gridW)]) * strideX;
                const float top = softplusFloat(box[nchwOffset(batchIndex, 1, y, x, 4, gridH, gridW)]) * strideY;
                const float right = softplusFloat(box[nchwOffset(batchIndex, 2, y, x, 4, gridH, gridW)]) * strideX;
                const float bottom = softplusFloat(box[nchwOffset(batchIndex, 3, y, x, 4, gridH, gridW)]) * strideY;

                const float x1 = std::clamp(centerX - left, 0.0f, static_cast<float>(ObjectW));
                const float y1 = std::clamp(centerY - top, 0.0f, static_cast<float>(ObjectH));
                const float x2 = std::clamp(centerX + right, 0.0f, static_cast<float>(ObjectW));
                const float y2 = std::clamp(centerY + bottom, 0.0f, static_cast<float>(ObjectH));
                if (x2 <= x1 || y2 <= y1)
                    continue;

                cv::Rect rect;
                rect.x = static_cast<int>(x1);
                rect.y = static_cast<int>(y1);
                rect.width = std::max(1, static_cast<int>(x2 - x1));
                rect.height = std::max(1, static_cast<int>(y2 - y1));
                detections.push_back(Detection{ rect, score, c });
            }
        }
    }

    if (maxDetections > 0 && detections.size() > static_cast<size_t>(maxDetections))
    {
        const auto kth = detections.begin() + maxDetections;
        std::nth_element(
            detections.begin(),
            kth,
            detections.end(),
            [](const Detection& a, const Detection& b) { return a.confidence > b.confidence; });
        detections.resize(static_cast<size_t>(maxDetections));
    }

    std::sort(
        detections.begin(),
        detections.end(),
        [](const Detection& a, const Detection& b) { return a.confidence > b.confidence; });
    NMS(detections, nmsThreshold, nmsTime);
    return detections;
}

}

std::string GetDMLDeviceName(int deviceId)
{
    Microsoft::WRL::ComPtr<IDXGIFactory1> dxgiFactory;
    if (FAILED(CreateDXGIFactory1(IID_PPV_ARGS(&dxgiFactory))))
        return "Unknown";

    Microsoft::WRL::ComPtr<IDXGIAdapter1> adapter;
    if (FAILED(dxgiFactory->EnumAdapters1(deviceId, &adapter)))
        return "Invalid device ID";

    DXGI_ADAPTER_DESC1 desc;
    if (FAILED(adapter->GetDesc1(&desc)))
        return "Failed to get description";

    std::wstring wname(desc.Description);
    return WideToUtf8(wname);
}

DirectMLDetector::DirectMLDetector(const std::string& model_path, int deviceId, bool cpuOnly)
    :
    env(getDmlOrtLogLevel(), "DML_Detector"),
    memory_info(Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault))
{
    device_id=std::max(0,deviceId);
    cpu_only=cpuOnly;
    if (!model_path.empty()&&!initializeModel(model_path))
    {
        std::cerr << "[DML] Detector started without an active model. "
                  << "Select another ONNX model or fix the model/provider compatibility." << std::endl;
    }
}

DirectMLDetector::~DirectMLDetector()
{
    shouldExit = true;
    inferenceCV.notify_all();
}

bool DirectMLDetector::isReady() const
{
    return model_ready.load();
}

Ort::SessionOptions DirectMLDetector::createSessionOptions(
    bool useDirectML,
    GraphOptimizationLevel graphOptimizationLevel,
    bool enableMemPattern)
{
    Ort::SessionOptions options;
    options.SetLogId("DML_Detector");
    options.SetLogSeverityLevel(static_cast<int>(getDmlOrtLogLevel()));
    options.SetGraphOptimizationLevel(graphOptimizationLevel);
    options.SetExecutionMode(ExecutionMode::ORT_SEQUENTIAL);
    if (enableMemPattern)
        options.EnableMemPattern();
    else
        options.DisableMemPattern();
    options.SetIntraOpNumThreads(1);
    options.SetInterOpNumThreads(1);

    if (useDirectML)
    {
        Ort::ThrowOnError(OrtSessionOptionsAppendExecutionProvider_DML(options, device_id));
    }

    return options;
}

bool DirectMLDetector::tryInitializeModel(
    const std::string& model_path,
    bool useDirectML,
    GraphOptimizationLevel graphOptimizationLevel,
    const char* providerLabel,
    std::string* error)
{
    try
    {
        Ort::SessionOptions options = createSessionOptions(useDirectML, graphOptimizationLevel, false);
        std::wstring model_path_wide=vision_pipeline::utf8Path(model_path).wstring();
        Ort::Session newSession(env, model_path_wide.c_str(), options);

        std::string newInputName = newSession.GetInputNameAllocated(0, allocator).get();

        std::vector<std::string> newOutputNames;
        const size_t outputCount = newSession.GetOutputCount();
        newOutputNames.reserve(outputCount);
        for (size_t i = 0; i < outputCount; ++i)
        {
            newOutputNames.emplace_back(newSession.GetOutputNameAllocated(i, allocator).get());
        }

        const int newHeatOutputIndex = findOutputIndex(newOutputNames, "heat");
        const int newBoxOutputIndex = findOutputIndex(newOutputNames, "box");
        const int newOffsetOutputIndex = findOutputIndex(newOutputNames, "offset");
        const bool newSunpointRawOutput =
            newHeatOutputIndex >= 0 &&
            newBoxOutputIndex >= 0 &&
            newOffsetOutputIndex >= 0;

        Ort::TypeInfo input_type_info = newSession.GetInputTypeInfo(0);
        auto input_tensor_info = input_type_info.GetTensorTypeAndShapeInfo();
        std::vector<int64_t> newInputShape = input_tensor_info.GetShape();
        const auto newInputElementType = input_tensor_info.GetElementType();
        if (newInputElementType != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT &&
            newInputElementType != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT16)
            throw std::runtime_error("DML inference supports only FP32 and FP16 model inputs.");

        int newModelInputH = -1;
        int newModelInputW = -1;
        if (newInputShape.size() > 2)
        {
            int converted = 0;
            if (tryInt64ToInt(newInputShape[2], &converted))
                newModelInputH = converted;
        }
        if (newInputShape.size() > 3)
        {
            int converted = 0;
            if (tryInt64ToInt(newInputShape[3], &converted))
                newModelInputW = converted;
        }

        bool isStatic = true;
        for (auto d : newInputShape) if (d <= 0) isStatic = false;

        // DirectML requires memory pattern optimizations to remain disabled.
        if (isStatic && !useDirectML)
        {
            options = createSessionOptions(useDirectML, graphOptimizationLevel, true);
            newSession = Ort::Session(env, model_path_wide.c_str(), options);
        }

        auto newIoBinding = std::make_unique<Ort::IoBinding>(newSession);
        std::vector<Ort::Value> newBoundOutputTensors;
        std::vector<std::vector<float, InferenceAlignedAllocator<float, 64>>> newOutputTensorValues;
        std::vector<std::vector<int64_t>> newOutputShapes;
        cv::Mat newPreprocessResizeBuffer;
        bool newOutputsPrebound = true;
        std::vector<float, InferenceAlignedAllocator<float, 64>> newInputTensorValues;
        std::vector<uint16_t, InferenceAlignedAllocator<uint16_t, 64>> newInputTensorHalfValues;
        Ort::Value newInputTensor{ nullptr };
        std::array<int64_t, 4> newBoundInputShape{};
        bool newHasBoundInputShape = false;
        newBoundOutputTensors.reserve(outputCount);
        newOutputTensorValues.reserve(outputCount);
        newOutputShapes.reserve(outputCount);
        for (size_t i = 0; i < outputCount; ++i)
        {
            const auto outputInfo = newSession.GetOutputTypeInfo(i).GetTensorTypeAndShapeInfo();
            const auto outputShape = outputInfo.GetShape();
            newOutputShapes.push_back(outputShape);
            bool staticFloatOutput = outputInfo.GetElementType() == ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT;
            size_t outputElements = 1;
            for (const int64_t dimension : outputShape)
            {
                if (dimension <= 0 ||
                    static_cast<uint64_t>(dimension) > std::numeric_limits<size_t>::max() / outputElements)
                {
                    staticFloatOutput = false;
                    break;
                }
                outputElements *= static_cast<size_t>(dimension);
            }

            if (staticFloatOutput)
            {
                newOutputTensorValues.emplace_back(outputElements);
                auto& values = newOutputTensorValues.back();
                newBoundOutputTensors.push_back(Ort::Value::CreateTensor<float>(
                    memory_info, values.data(), values.size(), outputShape.data(), outputShape.size()));
                newIoBinding->BindOutput(newOutputNames[i].c_str(), newBoundOutputTensors.back());
            }
            else
            {
                newIoBinding->BindOutput(newOutputNames[i].c_str(), memory_info);
                newOutputsPrebound = false;
            }
        }

        if (newInputShape.size() == 4 && newInputShape[1] == 3 &&
            newModelInputH > 0 && newModelInputW > 0)
        {
            newPreprocessResizeBuffer.create(
                newModelInputH,
                newModelInputW,
                CV_8UC3);
            const int64_t initialBatch = newInputShape[0] > 0 ? newInputShape[0] : 1;
            newBoundInputShape = { initialBatch, 3, newModelInputH, newModelInputW };
            size_t initialElements = 1;
            for (const int64_t dimension : newBoundInputShape)
            {
                if (static_cast<uint64_t>(dimension) > std::numeric_limits<size_t>::max() / initialElements)
                    throw std::runtime_error("Model input tensor is too large to allocate.");
                initialElements *= static_cast<size_t>(dimension);
            }
            if (newInputElementType == ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT16)
            {
                newInputTensorHalfValues.resize(initialElements);
                newInputTensor = Ort::Value::CreateTensor(
                    memory_info, newInputTensorHalfValues.data(), newInputTensorHalfValues.size() * sizeof(uint16_t),
                    newBoundInputShape.data(), newBoundInputShape.size(), ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT16);
            }
            else
            {
                newInputTensorValues.resize(initialElements);
                newInputTensor = Ort::Value::CreateTensor<float>(
                    memory_info, newInputTensorValues.data(), newInputTensorValues.size(),
                    newBoundInputShape.data(), newBoundInputShape.size());
            }
            newIoBinding->BindInput(newInputName.c_str(), newInputTensor);
            newHasBoundInputShape = true;
        }

        io_binding.reset();
        input_tensor = Ort::Value{ nullptr };
        bound_output_tensors.clear();
        output_tensor_values.clear();
        session = std::move(newSession);
        input_name = std::move(newInputName);
        output_names = std::move(newOutputNames);
        output_name = output_names.empty() ? std::string() : output_names.front();
        output_name_ptrs.clear();
        output_name_ptrs.reserve(output_names.size());
        for (const auto& name : output_names)
            output_name_ptrs.push_back(name.c_str());

        input_shape = std::move(newInputShape);
        input_is_float16 = newInputElementType == ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT16;
        model_input_h = newModelInputH;
        model_input_w = newModelInputW;
        model_input_static = isStatic;
        loaded_model_path=model_path;
        heat_output_index = newHeatOutputIndex;
        box_output_index = newBoxOutputIndex;
        offset_output_index = newOffsetOutputIndex;
        sunpoint_raw_output = newSunpointRawOutput;
        using_directml_provider = useDirectML;
        input_tensor_values = std::move(newInputTensorValues);
        input_tensor_half_values = std::move(newInputTensorHalfValues);
        input_tensor = std::move(newInputTensor);
        bound_input_shape = newBoundInputShape;
        has_bound_input_shape = newHasBoundInputShape;
        bound_output_tensors = std::move(newBoundOutputTensors);
        output_tensor_values = std::move(newOutputTensorValues);
        output_shapes = std::move(newOutputShapes);
        preprocessResizeBuffer = std::move(newPreprocessResizeBuffer);
        outputs_prebound = newOutputsPrebound;
        if (!output_shapes.empty() && output_shapes.front().size() == 3 &&
            output_shapes.front()[1] > 0 && output_shapes.front()[2] > 0)
        {
            candidate_buffer.reserve(static_cast<size_t>(
                std::max(output_shapes.front()[1], output_shapes.front()[2])));
        }
        io_binding = std::move(newIoBinding);
        model_ready.store(true);

        std::cout << "[DML] Model initialized with " << providerLabel
                  << " provider: " << model_path << std::endl;

        if (useDirectML && config.verbose)
            std::cout << "[DirectML] Using adapter: " << GetDMLDeviceName(device_id) << std::endl;

        if (config.verbose)
        {
            std::cout << "[DML] Outputs:";
            for (const auto& name : output_names)
                std::cout << " " << name;
            std::cout << (sunpoint_raw_output ? " (SunPoint raw)" : "") << std::endl;
        }

        return true;
    }
    catch (const Ort::Exception& e)
    {
        if (error) *error = e.what();
    }
    catch (const std::exception& e)
    {
        if (error) *error = e.what();
    }
    catch (...)
    {
        if (error) *error = "unknown exception";
    }

    return false;
}

bool DirectMLDetector::initializeModel(const std::string& model_path)
{
    env.UpdateEnvWithCustomLogLevel(getDmlOrtLogLevel());
    const bool hadReadySession = model_ready.load();

    if(cpu_only)
    {
        std::string error;
        if(tryInitializeModel(model_path,false,GraphOptimizationLevel::ORT_ENABLE_ALL,"CPU",&error))return true;
        std::cerr << "[DML] CPU initialization failed: " << error << std::endl;
        return false;
    }

    std::string directMlError;
    if (tryInitializeModel(
        model_path,
        true,
        GraphOptimizationLevel::ORT_ENABLE_ALL,
        "DirectML",
        &directMlError))
    {
        return true;
    }

    std::cerr << "[DML] DirectML initialization failed for " << model_path
              << ": " << directMlError << std::endl;

    std::string directMlCompatError;
    std::cerr << "[DML] Retrying DirectML with compatibility graph optimizations." << std::endl;
    if (tryInitializeModel(
        model_path,
        true,
        GraphOptimizationLevel::ORT_ENABLE_BASIC,
        "DirectML compatibility",
        &directMlCompatError))
    {
        return true;
    }

    std::cerr << "[DML] DirectML compatibility initialization failed for " << model_path
              << ": " << directMlCompatError << std::endl;

    std::string cpuError;
    std::cerr << "[DML] Falling back to ONNX Runtime CPU provider. Detection may be slower." << std::endl;
    if (tryInitializeModel(
        model_path,
        false,
        GraphOptimizationLevel::ORT_ENABLE_ALL,
        "CPU",
        &cpuError))
    {
        return true;
    }

    std::cerr << "[DML] CPU fallback initialization failed for " << model_path
              << ": " << cpuError << std::endl;

    if (hadReadySession)
    {
        std::cerr << "[DML] Keeping the previous working detector session." << std::endl;
    }
    else
    {
        model_ready.store(false);
        using_directml_provider = false;
    }

    return false;
}

void DirectMLDetector::preprocessFrameToTensor(const cv::Mat& frame, float* dst, int Object_w, int Object_h)
{
    InferenceHotPath::preprocess(frame, preprocessResizeBuffer, dst, Object_w, Object_h);
}

std::vector<std::vector<Detection>> DirectMLDetector::detectBatch(const std::vector<cv::Mat>& frames, const NodeGraph::Node& settings)
{
    std::vector<std::vector<Detection>> empty;
    if (!isReady()) return empty;
    if (frames.empty()) return empty;
    const size_t batch_size = frames.size();

    const int model_h = model_input_h;
    const int model_w = model_input_w;
    const bool useFixed = (model_input_static||NodeGraph::parameter(settings,"fixed_input_size")!=0) && model_h > 0 && model_w > 0;

    const int Object_h = useFixed ? model_h : frames.front().rows;
    const int Object_w = useFixed ? model_w : frames.front().cols;
    if(Object_h<=0||Object_w<=0)return empty;

    auto t0 = std::chrono::steady_clock::now();
    const size_t frameTensorSize =
        static_cast<size_t>(3) * static_cast<size_t>(Object_h) * static_cast<size_t>(Object_w);
    const size_t tensorElements = batch_size * frameTensorSize;
    const std::array<int64_t, 4> ort_input_shape{
        static_cast<int64_t>(batch_size),
        3,
        static_cast<int64_t>(Object_h),
        static_cast<int64_t>(Object_w)
    };
    if (!has_bound_input_shape || bound_input_shape != ort_input_shape)
    {
        io_binding->ClearBoundInputs();
        input_tensor = Ort::Value{ nullptr };
        has_bound_input_shape = false;
    }

    if (input_is_float16)
    {
        input_tensor_half_values.resize(tensorElements);
        for (size_t b = 0; b < batch_size; ++b)
            InferenceHotPath::preprocess(frames[b], preprocessResizeBuffer,
                input_tensor_half_values.data() + b * frameTensorSize, Object_w, Object_h);
    }
    else
    {
        input_tensor_values.resize(tensorElements);
        for (size_t b = 0; b < batch_size; ++b)
            preprocessFrameToTensor(frames[b], input_tensor_values.data() + b * frameTensorSize, Object_w, Object_h);
    }
    auto t1 = std::chrono::steady_clock::now();

    if (!has_bound_input_shape)
    {
        if (input_is_float16)
        {
            input_tensor = Ort::Value::CreateTensor(
                memory_info, input_tensor_half_values.data(), input_tensor_half_values.size() * sizeof(uint16_t),
                ort_input_shape.data(), ort_input_shape.size(), ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT16);
        }
        else
        {
            input_tensor = Ort::Value::CreateTensor<float>(
                memory_info, input_tensor_values.data(), input_tensor_values.size(),
                ort_input_shape.data(), ort_input_shape.size());
        }
        io_binding->ClearBoundInputs();
        io_binding->BindInput(input_name.c_str(), input_tensor);
        bound_input_shape = ort_input_shape;
        has_bound_input_shape = true;
    }

    if (output_name_ptrs.empty())
    {
        std::cerr << "[DirectMLDetector] No output tensors are defined." << std::endl;
        return empty;
    }

    auto t2 = std::chrono::steady_clock::now();
    io_binding->SynchronizeInputs();
    session.Run(Ort::RunOptions{ nullptr }, *io_binding);
    io_binding->SynchronizeOutputs();
    std::vector<Ort::Value> allocatedOutputTensors;
    const std::vector<Ort::Value>* outputTensors = &bound_output_tensors;
    if (!outputs_prebound)
    {
        allocatedOutputTensors = io_binding->GetOutputValues();
        outputTensors = &allocatedOutputTensors;
    }
    auto t3 = std::chrono::steady_clock::now();

    std::vector<std::vector<Detection>> batchDetections(batch_size);
    const float conf_thr = static_cast<float>(NodeGraph::parameter(settings,"confidence_threshold"));
    const float nms_thr = static_cast<float>(NodeGraph::parameter(settings,"nms_threshold"));
    const int max_detections = std::max(1, static_cast<int>(NodeGraph::parameter(settings,"max_detections")));

    auto t4 = std::chrono::steady_clock::now();
    std::chrono::duration<double, std::milli> nmsTimeTmp{ 0 };

    if (sunpoint_raw_output)
    {
        const int heatIdx = heat_output_index;
        const int boxIdx = box_output_index;
        const int offsetIdx = offset_output_index;
        if (heatIdx < 0 || boxIdx < 0 || offsetIdx < 0)
        {
            std::cerr << "[DirectMLDetector] SunPoint raw outputs are missing." << std::endl;
            return empty;
        }

        const float* heatData = (*outputTensors)[heatIdx].GetTensorData<float>();
        const float* boxData = (*outputTensors)[boxIdx].GetTensorData<float>();
        const float* offsetData = (*outputTensors)[offsetIdx].GetTensorData<float>();
        std::vector<int64_t> dynamicHeatShape;
        std::vector<int64_t> dynamicBoxShape;
        std::vector<int64_t> dynamicOffsetShape;
        const auto* heatShape = &output_shapes[heatIdx];
        const auto* boxShape = &output_shapes[boxIdx];
        const auto* offsetShape = &output_shapes[offsetIdx];
        if (std::any_of(heatShape->begin(), heatShape->end(), [](int64_t dim) { return dim <= 0; }))
        {
            dynamicHeatShape = (*outputTensors)[heatIdx].GetTensorTypeAndShapeInfo().GetShape();
            heatShape = &dynamicHeatShape;
        }
        if (std::any_of(boxShape->begin(), boxShape->end(), [](int64_t dim) { return dim <= 0; }))
        {
            dynamicBoxShape = (*outputTensors)[boxIdx].GetTensorTypeAndShapeInfo().GetShape();
            boxShape = &dynamicBoxShape;
        }
        if (std::any_of(offsetShape->begin(), offsetShape->end(), [](int64_t dim) { return dim <= 0; }))
        {
            dynamicOffsetShape = (*outputTensors)[offsetIdx].GetTensorTypeAndShapeInfo().GetShape();
            offsetShape = &dynamicOffsetShape;
        }

        for (size_t b = 0; b < batch_size; ++b)
        {
            std::vector<Detection> detections = decodeSunPointRaw(
                heatData,
                *heatShape,
                boxData,
                *boxShape,
                offsetData,
                *offsetShape,
                static_cast<int>(b),
                Object_w,
                Object_h,
                conf_thr,
                nms_thr,
                max_detections,
                &nmsTimeTmp);

            if (Object_w != frames[b].cols || Object_h != frames[b].rows)
            {
                float scaleX = static_cast<float>(frames[b].cols) / Object_w;
                float scaleY = static_cast<float>(frames[b].rows) / Object_h;
                for (auto& d : detections)
                {
                    d.box.x = static_cast<int>(d.box.x * scaleX);
                    d.box.y = static_cast<int>(d.box.y * scaleY);
                    d.box.width = static_cast<int>(d.box.width * scaleX);
                    d.box.height = static_cast<int>(d.box.height * scaleY);
                }
            }

            batchDetections[b] = std::move(detections);
        }

        auto t5 = std::chrono::steady_clock::now();
        lastPreprocessTimeDML = t1 - t0;
        lastInferenceTimeDML = t3 - t2;
        lastCopyTimeDML = t4 - t3;
        lastPostprocessTimeDML = t5 - t4;
        lastNmsTimeDML = nmsTimeTmp;
        return batchDetections;
    }

    const float* outData = outputTensors->front().GetTensorData<float>();
    Ort::TensorTypeAndShapeInfo outInfo = outputTensors->front().GetTensorTypeAndShapeInfo();
    std::vector<int64_t> dynamicOutputShape;
    const std::vector<int64_t>* outShape = &output_shapes.front();
    if (std::any_of(outShape->begin(), outShape->end(), [](int64_t dim) { return dim <= 0; }))
    {
        dynamicOutputShape = outInfo.GetShape();
        outShape = &dynamicOutputShape;
    }
    if (outShape->size() < 3)
    {
        std::cerr << "[DirectMLDetector] Unexpected output tensor rank." << std::endl;
        return empty;
    }

    int rows = 0;
    int cols = 0;
    if (!tryInt64ToInt((*outShape)[1], &rows) || !tryInt64ToInt((*outShape)[2], &cols) || rows <= 0 || cols <= 0)
    {
        std::cerr << "[DirectMLDetector] Output tensor dimensions are invalid." << std::endl;
        return empty;
    }
    const int explicitClasses=static_cast<int>(NodeGraph::parameter(settings,"class_count"));
    const int num_classes = explicitClasses>0?explicitClasses:rows-4;

    for (size_t b = 0; b < batch_size; ++b)
    {
        const float* ptr = outData + b * rows * cols;
        std::vector<Detection> detections;

        yolo_output_shape[0] = rows;
        yolo_output_shape[1] = cols;
        postProcessYoloDMLInto(ptr, yolo_output_shape, num_classes, conf_thr, nms_thr, max_detections, candidate_buffer, &nmsTimeTmp);
        detections = candidate_buffer;

        if (Object_w != frames[b].cols || Object_h != frames[b].rows)
        {
            float scaleX = static_cast<float>(frames[b].cols) / Object_w;
            float scaleY = static_cast<float>(frames[b].rows) / Object_h;
            for (auto& d : detections)
            {
                d.box.x = static_cast<int>(d.box.x * scaleX);
                d.box.y = static_cast<int>(d.box.y * scaleY);
                d.box.width = static_cast<int>(d.box.width * scaleX);
                d.box.height = static_cast<int>(d.box.height * scaleY);
            }
        }

        batchDetections[b] = std::move(detections);
    }
    auto t5 = std::chrono::steady_clock::now();

    lastPreprocessTimeDML = t1 - t0;
    lastInferenceTimeDML = t3 - t2;
    lastCopyTimeDML = t4 - t3;
    lastPostprocessTimeDML = t5 - t4;
    lastNmsTimeDML = nmsTimeTmp;

    return batchDetections;
}

void DirectMLDetector::processFrame(
    const cv::Mat& detection_frame,
    const cv::Mat& source_frame,
    std::chrono::steady_clock::time_point frameTimestamp)
{
    const auto generation=detectionBuffer.currentGeneration();
    detectionBuffer.withCurrentGeneration(generation,[&] {
        auto packet=NodeVision::makeFrame(detection_frame,source_frame,frameTimestamp,generation);
        std::lock_guard<std::mutex> lock(inferenceMutex);
        if (frameReady)
            ++dmlPendingFramesReplaced;
        currentGraphFrame=std::move(packet);
        frameReady=true;
        inferenceCV.notify_one();
    });
}

void DirectMLDetector::dmlInferenceThread()
{
    struct ModelSlot
    {
        std::unique_ptr<DirectMLDetector> detector;
        std::string fingerprint;
        std::string error;
        std::chrono::steady_clock::time_point attemptedAt{};
    };
    std::unordered_map<int,ModelSlot> models;
    auto infer=[&](int nodeKey,const NodeGraph::FrameStream& packet,const NodeGraph::Node& settings)->NodeGraph::DetectionStream {
        try
        {
            const std::string backend=NodeGraph::textParameter(settings,"backend");
            if(backend!="DML"&&backend!="CPU")throw std::runtime_error("This build supports DML/CPU inference, not "+backend);
            const std::string path=NodeVision::resolveModelPath(settings);
            if(path.empty())throw std::runtime_error("Select a model for this Inference node.");
            const int device=static_cast<int>(NodeGraph::parameter(settings,"dml_device_id"));
            const std::string fingerprint=path+"|"+std::to_string(device)+"|"+backend;
            auto& slot=models[nodeKey];
            const auto now=std::chrono::steady_clock::now();
            if(slot.fingerprint!=fingerprint||!slot.detector||!slot.detector->isReady())
            {
                if(slot.fingerprint==fingerprint&&now-slot.attemptedAt<std::chrono::seconds(2))
                {NodeVision::reportError(nodeKey,slot.error);return {};}
                slot.fingerprint=fingerprint;slot.attemptedAt=now;
                slot.detector.reset();
                slot.detector=std::make_unique<DirectMLDetector>(path,device,backend=="CPU");
                if(!slot.detector->isReady())throw std::runtime_error("The selected model/provider could not be initialized.");
            }
            const cv::Mat image=NodeVision::cpuImage(packet);
            if(image.empty())throw std::runtime_error("Inference received an empty image.");
            const auto detected=slot.detector->detectBatch({image},settings);
            if(detected.empty())throw std::runtime_error("Model inference produced no output batch.");
            auto result=std::make_shared<NodeGraph::DetectionFrame>();
            result->version=packet->version;result->generation=packet->generation;
            result->timestampSeconds=packet->timestampSeconds;result->width=packet->width;result->height=packet->height;result->fresh=true;
            result->modelName=NodeGraph::textParameter(settings,"model_path");
            result->objects.reserve(detected.back().size());
            for(const auto& detection:detected.back())result->objects.push_back({static_cast<double>(detection.box.x),static_cast<double>(detection.box.y),
                static_cast<double>(detection.box.width),static_cast<double>(detection.box.height),detection.classId,detection.confidence});
            lastPreprocessTimeDML=slot.detector->lastPreprocessTimeDML;lastInferenceTimeDML=slot.detector->lastInferenceTimeDML;
            lastCopyTimeDML=slot.detector->lastCopyTimeDML;lastPostprocessTimeDML=slot.detector->lastPostprocessTimeDML;lastNmsTimeDML=slot.detector->lastNmsTimeDML;
            g_preprocessStageMs.store(lastPreprocessTimeDML.count());
            g_inferenceStageMs.store(lastInferenceTimeDML.count());
            g_postprocessStageMs.store(lastPostprocessTimeDML.count());
            slot.error.clear();NodeVision::reportError(nodeKey,"");
            return result;
        }
        catch(const std::exception& error)
        {
            const auto slot=models.find(nodeKey);if(slot!=models.end())slot->second.error=error.what();
            NodeVision::reportError(nodeKey,error.what());return {};
        }
    };
    try
    {
        std::uint64_t providerRevision=0;
        while(!shouldExit)
        {
            const auto revision=NodeGraph::service().revision();
            if(revision!=providerRevision)
            {
                const auto active=NodeGraph::service().providerNodes(NodeGraph::NodeKind::Inference);
                for(auto it=models.begin();it!=models.end();)
                {
                    const bool keep=std::any_of(active.begin(),active.end(),[&](const NodeGraph::Node& node){
                        return node.runtimeKey==it->first&&NodeGraph::parameter(node,"enabled")!=0;});
                    if(!keep)it=models.erase(it);else ++it;
                }
                providerRevision=revision;
            }
            NodeGraph::FrameStream frame;
            {
                std::unique_lock<std::mutex> lock(inferenceMutex);
                inferenceCV.wait_for(lock,std::chrono::milliseconds(50),[&]{return frameReady||shouldExit;});
                if(shouldExit)break;
                if(!frameReady)continue;
                frame=std::move(currentGraphFrame);frameReady=false;
            }
            if(!frame||detectionBuffer.isPaused()||!detectionBuffer.withCurrentGeneration(frame->generation,[]{}))continue;
            NodeVision::processFrame(frame,infer);
        }
    }
    catch(const std::exception& error)
    {
        std::cerr<<"[DML] Vision thread failed: "<<error.what()<<std::endl;
        shouldExit=true;inferenceCV.notify_all();detectionBuffer.cv.notify_all();
    }
}
