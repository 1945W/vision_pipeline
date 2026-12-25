#pragma once

#include <filesystem>
#include <string>
#include <string_view>

namespace vision_pipeline
{
inline std::filesystem::path utf8Path(std::string_view value)
{
#if defined(__cpp_char8_t)
    const auto* characters = reinterpret_cast<const char8_t*>(value.data());
    return std::filesystem::path(std::u8string(characters, value.size()));
#else
    return std::filesystem::u8path(value);
#endif
}

inline std::string utf8String(const std::filesystem::path& value)
{
#if defined(__cpp_char8_t)
    const auto characters = value.u8string();
    return std::string(reinterpret_cast<const char*>(characters.data()), characters.size());
#else
    return value.u8string();
#endif
}

inline std::string genericUtf8String(const std::filesystem::path& value)
{
#if defined(__cpp_char8_t)
    const auto characters = value.generic_u8string();
    return std::string(reinterpret_cast<const char*>(characters.data()), characters.size());
#else
    return value.generic_u8string();
#endif
}
}
