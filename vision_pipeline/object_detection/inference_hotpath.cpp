#include "inference_hotpath.h"

#include <algorithm>
#include <cstring>

namespace
{
template <typename T, typename Convert>
void preprocessImpl(
    const cv::Mat& frame,
    cv::Mat& resized,
    T* destination,
    int width,
    int height,
    Convert convert)
{
    if (!destination || width <= 0 || height <= 0)
        return;

    const size_t planeSize = static_cast<size_t>(width) * static_cast<size_t>(height);
    if (frame.empty() || (frame.channels() != 1 && frame.channels() != 3 && frame.channels() != 4))
    {
        std::fill_n(destination, planeSize * 3, T{});
        return;
    }

    const cv::Mat* source = &frame;
    if (frame.cols != width || frame.rows != height)
    {
        cv::resize(frame, resized, cv::Size(width, height), 0, 0, cv::INTER_LINEAR);
        source = &resized;
    }

    const int channels = source->channels();
    for (int y = 0; y < height; ++y)
    {
        const unsigned char* row = source->ptr<unsigned char>(y);
        for (int x = 0; x < width; ++x)
        {
            const size_t pixel = static_cast<size_t>(y) * static_cast<size_t>(width) + static_cast<size_t>(x);
            const unsigned char* values = row + static_cast<size_t>(x) * static_cast<size_t>(channels);
            if (channels == 1)
            {
                const T value = convert(static_cast<float>(values[0]) * (1.0f / 255.0f));
                destination[pixel] = value;
                destination[planeSize + pixel] = value;
                destination[planeSize * 2 + pixel] = value;
            }
            else
            {
                destination[pixel] = convert(static_cast<float>(values[2]) * (1.0f / 255.0f));
                destination[planeSize + pixel] = convert(static_cast<float>(values[1]) * (1.0f / 255.0f));
                destination[planeSize * 2 + pixel] = convert(static_cast<float>(values[0]) * (1.0f / 255.0f));
            }
        }
    }
}
}

namespace InferenceHotPath
{
uint16_t floatToHalf(float value)
{
    uint32_t bits = 0;
    std::memcpy(&bits, &value, sizeof(bits));
    const uint32_t sign = (bits >> 16) & 0x8000u;
    const uint32_t exponent = (bits >> 23) & 0xffu;
    uint32_t mantissa = bits & 0x7fffffu;

    if (exponent == 0xffu)
        return static_cast<uint16_t>(sign | 0x7c00u | (mantissa ? 0x0200u : 0u));

    const int halfExponent = static_cast<int>(exponent) - 127 + 15;
    if (halfExponent >= 31)
        return static_cast<uint16_t>(sign | 0x7c00u);
    if (halfExponent <= 0)
    {
        if (halfExponent < -10)
            return static_cast<uint16_t>(sign);
        mantissa |= 0x800000u;
        const int shift = 14 - halfExponent;
        const uint32_t rounded = mantissa + ((1u << (shift - 1)) - 1u) + ((mantissa >> shift) & 1u);
        return static_cast<uint16_t>(sign | (rounded >> shift));
    }

    mantissa += 0x0fffu + ((mantissa >> 13) & 1u);
    if (mantissa & 0x800000u)
    {
        mantissa = 0;
        if (halfExponent + 1 >= 31)
            return static_cast<uint16_t>(sign | 0x7c00u);
        return static_cast<uint16_t>(sign | (static_cast<uint32_t>(halfExponent + 1) << 10));
    }
    return static_cast<uint16_t>(sign | (static_cast<uint32_t>(halfExponent) << 10) | (mantissa >> 13));
}

void preprocess(const cv::Mat& frame, cv::Mat& resized, float* destination, int width, int height)
{
    preprocessImpl(frame, resized, destination, width, height, [](float value) { return value; });
}

void preprocess(const cv::Mat& frame, cv::Mat& resized, uint16_t* destination, int width, int height)
{
    preprocessImpl(frame, resized, destination, width, height, floatToHalf);
}
}
