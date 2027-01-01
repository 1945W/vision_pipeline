#pragma once

#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

namespace uvc {

enum class PixelFormat
{
    Unknown,
    NV12,
    YUY2,
    MJPEG,
    RGB,
};

enum class CaptureBackend
{
    Auto,
    MediaFoundation,
    DirectShow,
    OpenCv,
};

struct CaptureMode
{
    int width = 0;
    int height = 0;
    int fps = 0;
    PixelFormat format = PixelFormat::Unknown;
    int fourcc = 0;
    CaptureBackend backend = CaptureBackend::Auto;
    std::string backendLabel;
};

struct DeviceInfo
{
    std::string friendlyName;
    std::string devicePath;
    int opencvIndex = -1;
    CaptureBackend preferredBackend = CaptureBackend::Auto;
};

struct CaptureConfig
{
    std::string deviceMatch;
    int width = 1920;
    int height = 1080;
    int fps = 120;
    PixelFormat requestedFormat = PixelFormat::NV12;
    int bufferSize = 1;
    CaptureBackend backend = CaptureBackend::Auto;
    bool latestFrameOnly = true;
    bool allowMjpegAtHighFps = true;
    bool verbose = false;
};

struct NegotiatedMode
{
    CaptureMode mode{};
    double reportedFps = 0.0;
    std::string fourccLabel;
    bool verified = false;
};

struct Diagnostics
{
    NegotiatedMode negotiated{};
    double measuredFps = 0.0;
    std::uint64_t framesCaptured = 0;
    std::uint64_t framesDelivered = 0;
    std::uint64_t framesDropped = 0;
    double avgFrameAgeMs = 0.0;
    std::string activeBackend;
    std::string lastError;
};

struct Frame
{
    std::uint64_t sequence = 0;
    std::chrono::steady_clock::time_point hostTime{};
    int width = 0;
    int height = 0;
    PixelFormat format = PixelFormat::Unknown;
    std::vector<std::uint8_t> data;
};

int fourccFromChars(char a, char b, char c, char d);
std::string fourccToString(int fourcc);
PixelFormat pixelFormatFromFourcc(int fourcc);
int fourccFromPixelFormat(PixelFormat format);

} // namespace uvc