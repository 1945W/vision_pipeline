#include "capture/uvc/uvc_mode_scorer.h"

#include <iostream>
#include <stdexcept>

int main()
{
    uvc::CaptureConfig config;
    config.width = 1920;
    config.height = 1080;
    config.fps = 120;
    config.requestedFormat = uvc::PixelFormat::NV12;

    std::vector<uvc::CaptureMode> modes;
    uvc::CaptureMode nv12{};
    nv12.width = 1920;
    nv12.height = 1080;
    nv12.fps = 120;
    nv12.format = uvc::PixelFormat::NV12;
    modes.push_back(nv12);

    uvc::CaptureMode mjpeg{};
    mjpeg.width = 1920;
    mjpeg.height = 1080;
    mjpeg.fps = 120;
    mjpeg.format = uvc::PixelFormat::MJPEG;
    modes.push_back(mjpeg);

    uvc::CaptureMode hd60{};
    hd60.width = 1920;
    hd60.height = 1080;
    hd60.fps = 60;
    hd60.format = uvc::PixelFormat::NV12;
    modes.push_back(hd60);

    const auto best = uvc::selectBestMode(modes, config);
    if (!best || best->format != uvc::PixelFormat::NV12 || best->fps != 120)
        throw std::runtime_error("NV12 1080p120 should win over MJPEG and 60 FPS");

    config.allowMjpegAtHighFps = false;
    const auto ranked = uvc::rankModes(modes, config);
    if (ranked.front().mode.format != uvc::PixelFormat::NV12)
        throw std::runtime_error("NV12 must outrank MJPEG when MJPEG is disallowed");

    std::cout << "UVC mode scorer tests passed\n";
    return 0;
}