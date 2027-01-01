#pragma once

#include <string>

#ifdef _WIN32
#include <windows.h>
#endif

namespace uvc {

#ifdef _WIN32
std::string wideToUtf8(const wchar_t* value);
std::string wideToUtf8(const std::wstring& value);
#endif

} // namespace uvc