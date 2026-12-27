#ifndef INFERENCE_HOTPATH_H
#define INFERENCE_HOTPATH_H

#include <cstdint>
#include <opencv2/opencv.hpp>
#include <vector>

#include "postProcess.h"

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
