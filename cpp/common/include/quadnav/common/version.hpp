#pragma once

#include <string_view>

namespace quadnav {

/// Project version, taken from the top-level CMakeLists.txt.
inline constexpr std::string_view version() noexcept { return QUADNAV_VERSION; }

}  // namespace quadnav
