#include "capture/uvc/uvc_common.h"

namespace uvc {

int fourccFromChars(char a, char b, char c, char d)
{
    return static_cast<int>(static_cast<unsigned char>(a)) |
        (static_cast<int>(static_cast<unsigned char>(b)) << 8) |
        (static_cast<int>(static_cast<unsigned char>(c)) << 16) |
        (static_cast<int>(static_cast<unsigned char>(d)) << 24);
}

std::string fourccToString(int fourcc)
{
    if (fourcc <= 0)
        return "????";
    std::string value(4, '\0');
    for (int i = 0; i < 4; ++i)
        value[i] = static_cast<char>((fourcc >> (8 * i)) & 0xff);
    return value;
}

PixelFormat pixelFormatFromFourcc(int fourcc)
{
    const std::string label = fourccToString(fourcc);
    if (label == "NV12")
        return PixelFormat::NV12;
    if (label == "YUY2" || label == "YUYV")
        return PixelFormat::YUY2;
    if (label == "MJPG" || label == "MJPE")
        return PixelFormat::MJPEG;
    if (label == "RGB3" || label == "BGR3")
        return PixelFormat::RGB;
    return PixelFormat::Unknown;
}

int fourccFromPixelFormat(PixelFormat format)
{
    switch (format)
    {
    case PixelFormat::NV12:
        return fourccFromChars('N', 'V', '1', '2');
    case PixelFormat::YUY2:
        return fourccFromChars('Y', 'U', 'Y', '2');
    case PixelFormat::MJPEG:
        return fourccFromChars('M', 'J', 'P', 'G');
    default:
        return 0;
    }
}

} // namespace uvc