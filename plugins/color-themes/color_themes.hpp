#pragma once
// Color profiles for the map that laser scanning software commonly uses. See README.md.
#include <array>

namespace lio_sam_offline {

enum class Theme { Rainbow, Grayscale, ShadedRainbow };
constexpr int kThemes = 3;

const char* themeName(Theme theme);   // Theme-1, Theme-2, Theme-3
const char* themeAbout(Theme theme);  // its colors, what they show and where they are common

// The color of a point. `height` and `intensity` are fractions of the spread shown, 0 to 1; outside it, the end colors.
std::array<unsigned char, 3> themeColor(Theme theme, double height, double intensity);

}  // namespace lio_sam_offline
