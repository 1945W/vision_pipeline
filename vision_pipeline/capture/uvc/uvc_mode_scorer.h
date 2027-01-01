#pragma once

#include "capture/uvc/uvc_common.h"

#include <optional>
#include <vector>

namespace uvc {

struct ModeScore
{
    CaptureMode mode{};
    int score = 0;
};

int scoreCaptureMode(const CaptureMode& mode, const CaptureConfig& config);
std::vector<ModeScore> rankModes(const std::vector<CaptureMode>& modes, const CaptureConfig& config);
std::optional<CaptureMode> selectBestMode(
    const std::vector<CaptureMode>& modes,
    const CaptureConfig& config);

} // namespace uvc