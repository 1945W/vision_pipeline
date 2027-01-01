#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>

#include "capture/uvc/uvc_capture.h"
#include "capture/uvc/uvc_device_enumerator.h"
#include "capture/uvc/uvc_mode_scorer.h"

#include <chrono>
#include <iostream>
#include <string>
#include <thread>

namespace {

std::string formatName(uvc::PixelFormat format)
{
    switch (format)
    {
    case uvc::PixelFormat::NV12:
        return "NV12";
    case uvc::PixelFormat::YUY2:
        return "YUY2";
    case uvc::PixelFormat::MJPEG:
        return "MJPEG";
    case uvc::PixelFormat::RGB:
        return "RGB";
    default:
        return "unknown";
    }
}

void printUsage()
{
    std::cout
        << "uvc_probe -- list UVC modes and verify low-latency capture\n\n"
        << "Usage:\n"
        << "  uvc_probe --list-devices\n"
        << "  uvc_probe --list-modes [--device NVision]\n"
        << "  uvc_probe --probe <seconds> [--device NVision] [--width 1920 --height 1080 --fps 120]\n";
}

} // namespace

int main(int argc, char** argv)
{
    std::string deviceMatch = "NVision";
    int width = 1920;
    int height = 1080;
    int fps = 120;
    int probeSeconds = 10;
    bool listDevices = false;
    bool listModes = false;
    bool probe = false;

    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];
        if (arg == "--list-devices")
            listDevices = true;
        else if (arg == "--list-modes")
            listModes = true;
        else if (arg == "--probe")
        {
            probe = true;
            if (i + 1 < argc)
                probeSeconds = std::stoi(argv[++i]);
        }
        else if (arg == "--device" && i + 1 < argc)
            deviceMatch = argv[++i];
        else if (arg == "--width" && i + 1 < argc)
            width = std::stoi(argv[++i]);
        else if (arg == "--height" && i + 1 < argc)
            height = std::stoi(argv[++i]);
        else if (arg == "--fps" && i + 1 < argc)
            fps = std::stoi(argv[++i]);
        else if (arg == "--help" || arg == "-h")
        {
            printUsage();
            return 0;
        }
    }

    if (!listDevices && !listModes && !probe)
    {
        printUsage();
        return 1;
    }

    const auto devices = uvc::listDevices();
    if (listDevices)
    {
        std::cout << "UVC devices:\n";
        for (const auto& device : devices)
        {
            std::cout << "  - " << device.friendlyName << "\n"
                      << "    path: " << device.devicePath << "\n";
        }
        return devices.empty() ? 1 : 0;
    }

    const auto selected = uvc::findDeviceBySubstring(devices, deviceMatch);
    if (!selected)
    {
        std::cerr << "Device not found for match: " << deviceMatch << std::endl;
        return 1;
    }

    if (listModes)
    {
        const auto modes = uvc::listModes(*selected);
        uvc::CaptureConfig config;
        config.width = width;
        config.height = height;
        config.fps = fps;
        config.requestedFormat = uvc::PixelFormat::NV12;
        const auto ranked = uvc::rankModes(modes, config);

        std::cout << "Modes for: " << selected->friendlyName << "\n";
        for (const auto& entry : ranked)
        {
            const auto& mode = entry.mode;
            std::cout << "  score=" << entry.score << " "
                      << mode.width << 'x' << mode.height << '@' << mode.fps << " "
                      << formatName(mode.format) << ' ' << mode.backendLabel << '\n';
        }
        return ranked.empty() ? 1 : 0;
    }

    uvc::Capture capture;
    uvc::CaptureConfig config;
    config.deviceMatch = deviceMatch;
    config.width = width;
    config.height = height;
    config.fps = fps;
    config.requestedFormat = uvc::PixelFormat::NV12;
    config.bufferSize = 1;
    config.verbose = true;

    if (!capture.open(config))
    {
        std::cerr << "Open failed: " << capture.diagnostics().lastError << std::endl;
        return 1;
    }

    const auto negotiated = capture.negotiated();
    std::cout << "Negotiated: " << negotiated.mode.width << 'x' << negotiated.mode.height
              << " @" << negotiated.reportedFps << " FPS, fourcc=" << negotiated.fourccLabel
              << ", backend=" << capture.diagnostics().activeBackend << '\n';

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(probeSeconds);
    std::uint64_t popped = 0;
    while (std::chrono::steady_clock::now() < deadline)
    {
        if (capture.tryPopLatest())
            ++popped;
        else
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    const auto diag = capture.diagnostics();
    std::cout << "Probe " << probeSeconds << "s: measured_reader_fps=" << diag.measuredFps
              << " delivered=" << popped << " dropped=" << diag.framesDropped << '\n';
    capture.close();
    return negotiated.reportedFps >= static_cast<double>(fps) * 0.75 ? 0 : 2;
}