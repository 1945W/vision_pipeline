#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <vector>

#include <opencv2/dnn.hpp>

#include "inference_hotpath.h"
#include "postProcess.h"

namespace
{
void require(bool condition, const char* message)
{
    if (!condition)
        throw std::runtime_error(message);
}

float halfToFloat(uint16_t half)
{
    const uint32_t sign = static_cast<uint32_t>(half & 0x8000u) << 16;
    int exponent = static_cast<int>((half >> 10) & 0x1fu);
    uint32_t mantissa = half & 0x03ffu;
    uint32_t bits = 0;
    if (exponent == 0)
    {
        if (mantissa == 0)
            bits = sign;
        else
        {
            exponent = 1;
            while ((mantissa & 0x0400u) == 0)
            {
                mantissa <<= 1;
                --exponent;
            }
            mantissa &= 0x03ffu;
            bits = sign | (static_cast<uint32_t>(exponent + 112) << 23) | (mantissa << 13);
        }
    }
    else if (exponent == 0x1fu)
        bits = sign | 0x7f800000u | (mantissa << 13);
    else
        bits = sign | (static_cast<uint32_t>(exponent + 112) << 23) | (mantissa << 13);

    float value = 0;
    std::memcpy(&value, &bits, sizeof(value));
    return value;
}

void checkPreprocessing()
{
    cv::Mat frame(13, 19, CV_8UC3);
    for (int y = 0; y < frame.rows; ++y)
    {
        auto* row = frame.ptr<cv::Vec3b>(y);
        for (int x = 0; x < frame.cols; ++x)
            row[x] = cv::Vec3b(
                static_cast<unsigned char>((x * 17 + y * 3) & 255),
                static_cast<unsigned char>((x * 5 + y * 29) & 255),
                static_cast<unsigned char>((x * 11 + y * 7) & 255));
    }

    constexpr int width = 11;
    constexpr int height = 7;
    const int dimensions[] = { 1, 3, height, width };
    cv::Mat reference(4, dimensions, CV_32F);
    cv::dnn::blobFromImage(frame, reference, 1.0 / 255.0, cv::Size(width, height), cv::Scalar(), true, false, CV_32F);

    cv::Mat resized;
    std::vector<float, InferenceAlignedAllocator<float, 64>> actual(3 * width * height);
    InferenceHotPath::preprocess(frame, resized, actual.data(), width, height);
    const float* expected = reference.ptr<float>();
    float maximumError = 0;
    for (size_t i = 0; i < actual.size(); ++i)
        maximumError = std::max(maximumError, std::fabs(actual[i] - expected[i]));
    require(maximumError < 1e-5f, "FP32 preprocessing differs from OpenCV reference");

    std::vector<uint16_t, InferenceAlignedAllocator<uint16_t, 64>> half(3 * width * height);
    InferenceHotPath::preprocess(frame, resized, half.data(), width, height);
    maximumError = 0;
    for (size_t i = 0; i < half.size(); ++i)
        maximumError = std::max(maximumError, std::fabs(halfToFloat(half[i]) - expected[i]));
    require(maximumError < 1e-3f, "FP16 preprocessing differs from OpenCV reference");
}

std::vector<Detection> referenceDecode(
    const std::vector<float>& values,
    int anchors,
    int classes,
    bool featureMajor,
    float confidenceThreshold,
    float nmsThreshold)
{
    const int features = 4 + classes;
    std::vector<Detection> result;
    for (int anchor = 0; anchor < anchors; ++anchor)
    {
        auto at = [&](int feature)
        {
            return featureMajor
                ? values[static_cast<size_t>(feature) * anchors + anchor]
                : values[static_cast<size_t>(anchor) * features + feature];
        };
        float score = 0;
        int classId = 0;
        for (int classIndex = 0; classIndex < classes; ++classIndex)
        {
            const float current = at(4 + classIndex);
            if (current > score)
            {
                score = current;
                classId = classIndex;
            }
        }
        if (score <= confidenceThreshold)
            continue;

        const float centerX = at(0);
        const float centerY = at(1);
        const float width = at(2);
        const float height = at(3);
        if (width <= 0 || height <= 0)
            continue;
        cv::Rect box(
            static_cast<int>(centerX - width * 0.5f),
            static_cast<int>(centerY - height * 0.5f),
            static_cast<int>(width),
            static_cast<int>(height));
        if (box.width > 0 && box.height > 0)
            result.push_back({ box, score, classId });
    }
    NMS(result, nmsThreshold);
    return result;
}

void compareDecoderCase(int classes, int anchors, bool featureMajor)
{
    const int features = 4 + classes;
    std::vector<float> output(static_cast<size_t>(anchors) * features, 0.0f);
    auto set = [&](int anchor, int feature, float value)
    {
        const size_t index = featureMajor
            ? static_cast<size_t>(feature) * anchors + anchor
            : static_cast<size_t>(anchor) * features + feature;
        output[index] = value;
    };

    for (int i = 0; i < 5; ++i)
    {
        set(i, 0, i < 2 ? 40.0f : 100.0f + i * 30.0f);
        set(i, 1, i < 2 ? 40.0f : 90.0f + i * 20.0f);
        set(i, 2, i == 1 ? 35.0f : 30.0f);
        set(i, 3, i == 1 ? 35.0f : 28.0f);
        set(i, 4 + (i == 2 ? 1 : 0), 0.95f - static_cast<float>(i) * 0.1f);
    }
    set(5, 0, 40.0f);
    set(5, 1, 40.0f);
    set(5, 2, 30.0f);
    set(5, 3, 28.0f);
    set(5, 4, 0.01f);

    const float threshold = 0.25f;
    const float nmsThreshold = 0.5f;
    std::vector<int64_t> shape = featureMajor
        ? std::vector<int64_t>{ features, anchors }
        : std::vector<int64_t>{ anchors, features };
    std::vector<Detection> expected = referenceDecode(output, anchors, classes, featureMajor, threshold, nmsThreshold);
    std::vector<Detection> actual;
    size_t stableCapacity = 0;
    for (int iteration = 0; iteration < 200; ++iteration)
    {
        postProcessYoloDMLInto(output.data(), shape, classes, threshold, nmsThreshold, 100, actual);
        if (iteration == 0)
            stableCapacity = actual.capacity();
        else
            require(actual.capacity() == stableCapacity, "YOLO candidate buffer reallocated during reuse");
    }

    require(actual.size() == expected.size(), "YOLO decoder detection count differs from reference");
    for (size_t i = 0; i < expected.size(); ++i)
    {
        require(actual[i].classId == expected[i].classId, "YOLO decoder class differs from reference");
        require(std::fabs(actual[i].confidence - expected[i].confidence) < 1e-6f,
            "YOLO decoder confidence differs from reference");
        require(std::abs(actual[i].box.x - expected[i].box.x) < 1 &&
            std::abs(actual[i].box.y - expected[i].box.y) < 1 &&
            std::abs(actual[i].box.width - expected[i].box.width) < 1 &&
            std::abs(actual[i].box.height - expected[i].box.height) < 1,
            "YOLO decoder box differs from reference");
    }
}

void checkRepeatedPreprocessing()
{
    cv::Mat frame(8, 12, CV_8UC3, cv::Scalar(10, 90, 240));
    cv::Mat resized;
    std::vector<float, InferenceAlignedAllocator<float, 64>> tensor(3 * 16 * 16);
    const float* previous = nullptr;
    const unsigned char* previousResizeBuffer = nullptr;
    for (int i = 0; i < 200; ++i)
    {
        InferenceHotPath::preprocess(frame, resized, tensor.data(), 16, 16);
        if (previous)
        {
            require(std::equal(tensor.begin(), tensor.end(), previous), "Repeated preprocessing changed its output");
            require(resized.data == previousResizeBuffer, "Preprocessing resize storage was reallocated");
        }
        previous = tensor.data();
        previousResizeBuffer = resized.data;
    }
}
}

int main()
{
    try
    {
        checkPreprocessing();
        compareDecoderCase(2, 8, true);
        compareDecoderCase(80, 100, false);
        checkRepeatedPreprocessing();
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
