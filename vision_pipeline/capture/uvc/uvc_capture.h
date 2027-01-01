#pragma once

#include "capture/uvc/uvc_common.h"

#include <memory>
#include <mutex>
#include <optional>

namespace uvc {

class Capture final
{
public:
    Capture();
    ~Capture();

    Capture(const Capture&) = delete;
    Capture& operator=(const Capture&) = delete;

    bool open(const CaptureConfig& config);
    void close();
    bool isOpen() const;

    std::optional<Frame> tryPopLatest();
    Frame waitLatest(std::chrono::milliseconds timeout);

    NegotiatedMode negotiated() const;
    Diagnostics diagnostics() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

std::optional<DeviceInfo> findDeviceBySubstring(const std::vector<DeviceInfo>& devices, const std::string& match);

} // namespace uvc