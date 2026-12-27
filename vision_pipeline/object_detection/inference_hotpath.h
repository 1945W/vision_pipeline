#ifndef INFERENCE_HOTPATH_H
#define INFERENCE_HOTPATH_H

#include <cstddef>
#include <cstdint>
#include <new>
#include <opencv2/opencv.hpp>
#include <type_traits>
#include <vector>

#include "postProcess.h"

template <typename T, std::size_t Alignment>
class InferenceAlignedAllocator
{
public:
    using value_type = T;
    using is_always_equal = std::true_type;
    template <typename U>
    struct rebind
    {
        using other = InferenceAlignedAllocator<U, Alignment>;
    };

    InferenceAlignedAllocator() noexcept = default;
    template <typename U>
    InferenceAlignedAllocator(const InferenceAlignedAllocator<U, Alignment>&) noexcept {}

    T* allocate(std::size_t count)
    {
        return static_cast<T*>(::operator new(count * sizeof(T), std::align_val_t(Alignment)));
    }

    void deallocate(T* pointer, std::size_t) noexcept
    {
        ::operator delete(pointer, std::align_val_t(Alignment));
    }
};

template <typename T, typename U, std::size_t Alignment>
bool operator==(const InferenceAlignedAllocator<T, Alignment>&, const InferenceAlignedAllocator<U, Alignment>&) noexcept
{
    return true;
}

namespace InferenceHotPath
{
void preprocess(
    const cv::Mat& frame,
    cv::Mat& resized,
    float* destination,
    int width,
    int height);

void preprocess(
    const cv::Mat& frame,
    cv::Mat& resized,
    uint16_t* destination,
    int width,
    int height);

uint16_t floatToHalf(float value);
}

#endif
