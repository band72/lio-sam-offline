// See color_themes.hpp.
#include "color_themes.hpp"

#include <algorithm>
#include <cmath>

namespace lio_sam_offline {

namespace {

// Blue, cyan, green, yellow, red: the elevation ramp of most point cloud software.
std::array<double, 3> rainbow(double f) {
  static constexpr double kStops[][3] = {{0, 0, 1}, {0, 1, 1}, {0, 1, 0}, {1, 1, 0}, {1, 0, 0}};
  const double at = std::clamp(f, 0.0, 1.0) * 4;
  const int below = std::min(int(at), 3);
  const double t = at - below;
  std::array<double, 3> out{};
  for (int c = 0; c < 3; ++c) out[c] = kStops[below][c] + (kStops[below + 1][c] - kStops[below][c]) * t;
  return out;
}

std::array<unsigned char, 3> bytes(const std::array<double, 3>& rgb) {
  std::array<unsigned char, 3> out{};
  for (int c = 0; c < 3; ++c) out[c] = static_cast<unsigned char>(std::lround(std::clamp(rgb[c], 0.0, 1.0) * 255));
  return out;
}

}  // namespace

const char* themeName(Theme theme) {
  switch (theme) {
    case Theme::Rainbow: return "Theme-1";
    case Theme::Grayscale: return "Theme-2";
    case Theme::ShadedRainbow: return "Theme-3";
  }
  return "";
}

const char* themeAbout(Theme theme) {
  switch (theme) {
    case Theme::Rainbow:
      return "Rainbow elevation: blue low, then cyan, green, yellow, red high. The classic elevation view of CloudCompare, "
             "TerraScan and Cyclone";
    case Theme::Grayscale:
      return "Grayscale intensity: black for weak returns, white for strong. How FARO SCENE, RealWorks and Cyclone show "
             "scans; paint, signs and text read clearly";
    case Theme::ShadedRainbow:
      return "Shaded elevation: the rainbow of Theme-1 by height, darker where intensity is low. Heights at a glance, with "
             "road markings still visible, as in TerraScan and Quick Terrain Modeler";
  }
  return "";
}

std::array<unsigned char, 3> themeColor(Theme theme, double height, double intensity) {
  const double i = std::clamp(intensity, 0.0, 1.0);
  switch (theme) {
    case Theme::Rainbow: return bytes(rainbow(height));
    case Theme::Grayscale: return bytes({i, i, i});
    case Theme::ShadedRainbow: {
      auto rgb = rainbow(height);
      for (double& c : rgb) c *= 0.25 + 0.75 * i;  // a quarter at the least, so the color still shows
      return bytes(rgb);
    }
  }
  return {};
}

}  // namespace lio_sam_offline
