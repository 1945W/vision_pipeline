#pragma once

#include "capture/uvc/uvc_common.h"

#include <vector>

namespace uvc {

std::vector<DeviceInfo> listDevices();
std::vector<CaptureMode> listModes(const DeviceInfo& device);
int resolveOpenCvIndex(const DeviceInfo& device, CaptureBackend backend);

} // namespace uvc