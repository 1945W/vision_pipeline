#include "capture/uvc/uvc_win_string.h"

#ifdef _WIN32

namespace uvc {

std::string wideToUtf8(const wchar_t* value)
{
    if (!value || !*value)
        return {};
    const int needed = WideCharToMultiByte(
        CP_UTF8, 0, value, -1, nullptr, 0, nullptr, nullptr);
    if (needed <= 1)
        return {};
    std::string out(static_cast<std::size_t>(needed - 1), '\0');
    WideCharToMultiByte(CP_UTF8, 0, value, -1, out.data(), needed, nullptr, nullptr);
    return out;
}

std::string wideToUtf8(const std::wstring& value)
{
    return wideToUtf8(value.c_str());
}

} // namespace uvc

#endif