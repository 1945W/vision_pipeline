#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>

#include <opencv2/opencv.hpp>

#include "capture/uvc/uvc_capture.h"
#include "capture/uvc/uvc_device_enumerator.h"
#include "capture/uvc/uvc_mode_scorer.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cctype>
#include <condition_variable>
#include <iostream>
#include <thread>

namespace uvc {
namespace {

int even(int value)
{
    return (value % 2 == 0) ? value : value + 1;
}

int openCvBackend(CaptureBackend backend)
{
    switch (backend)
    {
    case CaptureBackend::DirectShow:
        return cv::CAP_DSHOW;
    case CaptureBackend::MediaFoundation:
        return cv::CAP_MSMF;
    default:
        return cv::CAP_ANY;
    }
}

bool containsInsensitive(const std::string& haystack, const std::string& needle)
{
    if (needle.empty())
        return true;
    auto lower = [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); };
    std::string lhs = haystack;
    std::string rhs = needle;
    std::transform(lhs.begin(), lhs.end(), lhs.begin(), lower);
    std::transform(rhs.begin(), rhs.end(), rhs.begin(), lower);
    return lhs.find(rhs) != std::string::npos;
}

} // namespace

std::optional<DeviceInfo> findDeviceBySubstring(
    const std::vector<DeviceInfo>& devices,
    const std::string& match)
{
    for (const DeviceInfo& device : devices)
    {
        if (containsInsensitive(device.friendlyName, match) ||
            containsInsensitive(device.devicePath, match))
            return device;
    }
  return std::nullopt;
}

struct Capture::Impl
{
    CaptureConfig config{};
    NegotiatedMode negotiated{};
    Diagnostics diagnostics{};

    std::unique_ptr<cv::VideoCapture> cap;
    CaptureBackend activeBackend = CaptureBackend::Auto;
    int openCvIndex = -1;

    std::atomic<bool> stopReader{false};
    std::thread readerThread;

    std::mutex frameMutex;
    std::condition_variable frameCv;
    Frame latestFrame{};
    std::uint64_t frameSeq = 0;
    std::uint64_t consumedSeq = 0;
    std::atomic<std::uint64_t> readerFrames{0};
    std::chrono::steady_clock::time_point readerStart{};

    bool applyMode(const CaptureMode& mode)
    {
        if (!cap || !cap->isOpened())
            return false;
        cap->set(cv::CAP_PROP_BUFFERSIZE, std::max(1, config.bufferSize));
        if (mode.fourcc != 0)
            cap->set(cv::CAP_PROP_FOURCC, mode.fourcc);
        cap->set(cv::CAP_PROP_FRAME_WIDTH, even(mode.width));
        cap->set(cv::CAP_PROP_FRAME_HEIGHT, even(mode.height));
        if (mode.fps > 0)
            cap->set(cv::CAP_PROP_FPS, mode.fps);

        const int actualFourcc = static_cast<int>(cap->get(cv::CAP_PROP_FOURCC));
        const double actualFps = cap->get(cv::CAP_PROP_FPS);
        const int actualWidth = static_cast<int>(cap->get(cv::CAP_PROP_FRAME_WIDTH));
        const int actualHeight = static_cast<int>(cap->get(cv::CAP_PROP_FRAME_HEIGHT));
        negotiated.mode = mode;
        negotiated.mode.width = actualWidth > 0 ? actualWidth : mode.width;
        negotiated.mode.height = actualHeight > 0 ? actualHeight : mode.height;
        negotiated.reportedFps = actualFps;
        negotiated.fourccLabel = fourccToString(actualFourcc);
        negotiated.verified = actualFourcc == mode.fourcc || mode.fourcc == 0;
        cap->set(cv::CAP_PROP_CONVERT_RGB, negotiated.fourccLabel == "NV12" ? 0 : 1);
        diagnostics.negotiated = negotiated;
        return actualWidth > 0 && actualHeight > 0;
    }

    bool openWithBackend(const DeviceInfo& device, CaptureBackend backend, const CaptureMode& wantedMode)
    {
        cap = std::make_unique<cv::VideoCapture>();
        const int index = resolveOpenCvIndex(device, backend);
        cap->open(index, openCvBackend(backend));
        if (!cap->isOpened())
            return false;
        activeBackend = backend;
        openCvIndex = device.opencvIndex;
        cap->set(cv::CAP_PROP_BUFFERSIZE, std::max(1, config.bufferSize));
        cap->set(cv::CAP_PROP_READ_TIMEOUT_MSEC, 500);
        if (!applyMode(wantedMode))
        {
            cap->release();
            return false;
        }
        diagnostics.activeBackend = backend == CaptureBackend::MediaFoundation ? "MSMF" : "DSHOW";
        return true;
    }

    void readerLoop()
    {
        SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_ABOVE_NORMAL);
        readerStart = std::chrono::steady_clock::now();
        cv::Mat raw;
        std::uint64_t localFrames = 0;
        auto statsWindowStart = readerStart;

        while (!stopReader.load(std::memory_order_relaxed))
        {
            bool gotFrame = false;
            while (!stopReader.load(std::memory_order_relaxed) && cap && cap->grab())
            {
                if (!cap->retrieve(raw) || raw.empty())
                    continue;
                Frame frame;
                frame.sequence = ++frameSeq;
                frame.hostTime = std::chrono::steady_clock::now();
                frame.width = raw.cols;
                frame.height = raw.rows;
                frame.format = pixelFormatFromFourcc(static_cast<int>(cap->get(cv::CAP_PROP_FOURCC)));
                if (raw.isContinuous())
                    frame.data.assign(raw.data, raw.data + raw.total() * raw.elemSize());
                else
                {
                    cv::Mat continuous = raw.clone();
                    frame.data.assign(continuous.data, continuous.data + continuous.total() * continuous.elemSize());
                }
                {
                    std::lock_guard<std::mutex> lock(frameMutex);
                    if (config.latestFrameOnly && frameSeq > consumedSeq + 1)
                        diagnostics.framesDropped += frameSeq - consumedSeq - 1;
                    latestFrame = std::move(frame);
                }
                frameCv.notify_all();
                ++localFrames;
                gotFrame = true;
            }
            if (!gotFrame)
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            const auto now = std::chrono::steady_clock::now();
            const double seconds = std::chrono::duration<double>(now - statsWindowStart).count();
            if (seconds >= 1.0)
            {
                diagnostics.measuredFps = static_cast<double>(localFrames) / seconds;
                diagnostics.framesCaptured = localFrames;
                readerFrames.store(localFrames, std::memory_order_relaxed);
                statsWindowStart = now;
                localFrames = 0;
            }
        }
    }
};

Capture::Capture() : impl_(std::make_unique<Impl>()) {}
Capture::~Capture()
{
    close();
}

bool Capture::open(const CaptureConfig& config)
{
    close();
    impl_->config = config;
    const auto devices = listDevices();
    if (devices.empty())
    {
        impl_->diagnostics.lastError = "No UVC devices found";
        return false;
    }

    DeviceInfo selectedDevice;
    if (auto match = findDeviceBySubstring(devices, config.deviceMatch))
        selectedDevice = *match;
    else if (!config.deviceMatch.empty())
    {
        impl_->diagnostics.lastError = "Device not found: " + config.deviceMatch;
        return false;
    }
    else
        selectedDevice = devices.front();

    const auto modes = listModes(selectedDevice);
  const auto ranked = rankModes(modes, config);
    CaptureMode wanted{};
    if (!ranked.empty())
        wanted = ranked.front().mode;
    else
    {
        wanted.width = config.width;
        wanted.height = config.height;
        wanted.fps = config.fps;
        wanted.format = config.requestedFormat;
        wanted.fourcc = fourccFromPixelFormat(config.requestedFormat);
    }

    const std::vector<CaptureBackend> backendOrder = [&]() {
        if (config.backend != CaptureBackend::Auto)
            return std::vector<CaptureBackend>{config.backend};
        if (wanted.backend != CaptureBackend::Auto)
            return std::vector<CaptureBackend>{wanted.backend};
        return std::vector<CaptureBackend>{
            CaptureBackend::MediaFoundation,
            CaptureBackend::DirectShow};
    }();

    bool opened = false;
    for (CaptureBackend backend : backendOrder)
    {
        if (impl_->openWithBackend(selectedDevice, backend, wanted))
        {
            opened = true;
            break;
        }
    }

    if (!opened)
    {
        impl_->diagnostics.lastError = "Unable to open capture device with selected backends";
        return false;
    }

    if (config.fps >= 100 && impl_->negotiated.reportedFps > 0.0 &&
        impl_->negotiated.reportedFps < static_cast<double>(config.fps) * 0.75)
    {
        impl_->diagnostics.lastError =
            "Negotiated FPS below target (" + std::to_string(impl_->negotiated.reportedFps) + ")";
        if (config.verbose)
            std::cerr << "[UvcCapture] Warning: " << impl_->diagnostics.lastError << std::endl;
    }

    impl_->stopReader.store(false);
    impl_->readerThread = std::thread([this] { impl_->readerLoop(); });
    return true;
}

void Capture::close()
{
    if (!impl_)
        return;
    impl_->stopReader.store(true);
    impl_->frameCv.notify_all();
    if (impl_->readerThread.joinable())
        impl_->readerThread.join();
    if (impl_->cap && impl_->cap->isOpened())
        impl_->cap->release();
    impl_->cap.reset();
}

bool Capture::isOpen() const
{
    return impl_ && impl_->cap && impl_->cap->isOpened();
}

std::optional<Frame> Capture::tryPopLatest()
{
    std::lock_guard<std::mutex> lock(impl_->frameMutex);
    if (impl_->frameSeq <= impl_->consumedSeq || impl_->latestFrame.data.empty())
        return std::nullopt;
    impl_->consumedSeq = impl_->frameSeq;
    impl_->diagnostics.framesDelivered++;
    return impl_->latestFrame;
}

Frame Capture::waitLatest(std::chrono::milliseconds timeout)
{
    std::unique_lock<std::mutex> lock(impl_->frameMutex);
    impl_->frameCv.wait_for(lock, timeout, [this] {
        return impl_->frameSeq > impl_->consumedSeq || impl_->stopReader.load();
    });
    if (impl_->frameSeq <= impl_->consumedSeq || impl_->latestFrame.data.empty())
        return {};
    impl_->consumedSeq = impl_->frameSeq;
    impl_->diagnostics.framesDelivered++;
    return impl_->latestFrame;
}

NegotiatedMode Capture::negotiated() const
{
    return impl_->negotiated;
}

Diagnostics Capture::diagnostics() const
{
    return impl_->diagnostics;
}

} // namespace uvc