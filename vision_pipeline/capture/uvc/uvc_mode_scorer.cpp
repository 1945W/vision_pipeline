#include "capture/uvc/uvc_mode_scorer.h"

#include <algorithm>
#include <cmath>

namespace uvc {

namespace {

int formatBonus(PixelFormat format, PixelFormat requested)
{
    if (format == requested)
        return 500;
    if (requested == PixelFormat::NV12 && format == PixelFormat::YUY2)
        return 200;
    if (requested == PixelFormat::NV12 && format == PixelFormat::MJPEG)
        return -200;
    if (format == PixelFormat::MJPEG)
        return -100;
    return 0;
}

} // namespace

int scoreCaptureMode(const CaptureMode& mode, const CaptureConfig& config)
{
    int score = 0;
    if (mode.width == config.width && mode.height == config.height)
        score += 1000;
    else
    {
        const int dw = std::abs(mode.width - config.width);
        const int dh = std::abs(mode.height - config.height);
        score -= dw / 4 + dh / 4;
    }

    if (mode.fps == config.fps)
        score += 800;
    else if (mode.fps >= config.fps - 5)
        score += 500;
    else if (mode.fps >= static_cast<int>(config.fps * 0.75))
        score += 100;
    else
        score -= 400;

    score += formatBonus(mode.format, config.requestedFormat);

    if (config.fps >= 100 && mode.format == PixelFormat::MJPEG && !config.allowMjpegAtHighFps)
        score -= 1000;

    if (mode.backend == CaptureBackend::MediaFoundation)
        score += 30;
    else if (mode.backend == CaptureBackend::DirectShow)
        score += 10;

    return score;
}

std::vector<ModeScore> rankModes(const std::vector<CaptureMode>& modes, const CaptureConfig& config)
{
    std::vector<ModeScore> ranked;
    ranked.reserve(modes.size());
    for (const CaptureMode& mode : modes)
        ranked.push_back({mode, scoreCaptureMode(mode, config)});
    std::sort(ranked.begin(), ranked.end(), [](const ModeScore& a, const ModeScore& b) {
        if (a.score != b.score)
            return a.score > b.score;
        if (a.mode.fps != b.mode.fps)
            return a.mode.fps > b.mode.fps;
        return a.mode.width * a.mode.height > b.mode.width * b.mode.height;
    });
    return ranked;
}

std::optional<CaptureMode> selectBestMode(
    const std::vector<CaptureMode>& modes,
    const CaptureConfig& config)
{
    const auto ranked = rankModes(modes, config);
    if (ranked.empty())
        return std::nullopt;
    if (ranked.front().score < 0)
        return std::nullopt;
    return ranked.front().mode;
}

} // namespace uvc