// Color profiles for the map that laser scanning software commonly uses: Theme-1, Theme-2 and Theme-3.
#include <gtest/gtest.h>

#include "color_themes.hpp"

using namespace lio_sam_offline;

namespace {
using Rgb = std::array<unsigned char, 3>;
}

TEST(ColorThemes, AreNamedAsAsked) {
  ASSERT_EQ(kThemes, 3);
  EXPECT_STREQ(themeName(Theme::Rainbow), "Theme-1");
  EXPECT_STREQ(themeName(Theme::Grayscale), "Theme-2");
  EXPECT_STREQ(themeName(Theme::ShadedRainbow), "Theme-3");
  for (int i = 0; i < kThemes; ++i) EXPECT_GT(std::string(themeAbout(Theme(i))).size(), 20u);
}

TEST(ColorThemes, RainbowGoesFromBlueLowToRedHigh) {
  EXPECT_EQ(themeColor(Theme::Rainbow, 0, 0.3), (Rgb{0, 0, 255}));
  EXPECT_EQ(themeColor(Theme::Rainbow, 0.25, 0.3), (Rgb{0, 255, 255}));
  EXPECT_EQ(themeColor(Theme::Rainbow, 0.5, 0.3), (Rgb{0, 255, 0}));
  EXPECT_EQ(themeColor(Theme::Rainbow, 0.75, 0.3), (Rgb{255, 255, 0}));
  EXPECT_EQ(themeColor(Theme::Rainbow, 1, 0.3), (Rgb{255, 0, 0}));
  EXPECT_EQ(themeColor(Theme::Rainbow, 0.125, 0.3), (Rgb{0, 128, 255}));
  // Outside the spread, the end colors.
  EXPECT_EQ(themeColor(Theme::Rainbow, -1, 0), (Rgb{0, 0, 255}));
  EXPECT_EQ(themeColor(Theme::Rainbow, 2, 0), (Rgb{255, 0, 0}));
}

TEST(ColorThemes, GrayscaleFollowsIntensityOnly) {
  EXPECT_EQ(themeColor(Theme::Grayscale, 0.9, 0), (Rgb{0, 0, 0}));
  EXPECT_EQ(themeColor(Theme::Grayscale, 0.1, 1), (Rgb{255, 255, 255}));
  EXPECT_EQ(themeColor(Theme::Grayscale, 0.1, 0.5), (Rgb{128, 128, 128}));
}

TEST(ColorThemes, ShadedRainbowIsDarkerWhereIntensityIsLow) {
  EXPECT_EQ(themeColor(Theme::ShadedRainbow, 1, 1), (Rgb{255, 0, 0}));
  const Rgb dim = themeColor(Theme::ShadedRainbow, 1, 0);
  EXPECT_GT(dim[0], 0);  // still red, never black
  EXPECT_LT(dim[0], 100);
  EXPECT_EQ(themeColor(Theme::ShadedRainbow, 0.5, 0.5)[1], 159);  // green, at 0.25 + 0.75 / 2 of full
}
