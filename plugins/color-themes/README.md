# Color themes

Three color profiles for the map in the viewer's **Color by** box, after Height, Intensity, Class and File color. Each is
one that laser scanning software commonly uses.

| Choice | Colors | By | Common in |
|---|---|---|---|
| **Theme-1** Rainbow elevation | blue low, then cyan, green, yellow, red high | height | The classic elevation view of CloudCompare, TerraScan and Leica Cyclone |
| **Theme-2** Grayscale intensity | black for weak returns, white for strong | intensity | How FARO SCENE, Trimble RealWorks and Cyclone show scans: paint, signs and text read clearly |
| **Theme-3** Shaded elevation | Theme-1's rainbow by height, darker where intensity is low (a quarter of full at the least) | height and intensity | TerraScan and Quick Terrain Modeler: heights at a glance, with road markings still visible |

- Like Height and Intensity, the colors spread over the middle 96% of the values, so a few stray points do not wash
  them out; points beyond take the end colors.
- Where every point has the same intensity, as in many maps made from a recording, Theme-2 is all white and Theme-3 is
  Theme-1.
- They work for maps and for LAS and LAZ files alike. Hover over a choice for its description.

## Code

- [color_themes.hpp](color_themes.hpp): `themeName`, `themeAbout` and `themeColor`, in the core library
- The viewer colors each point with them in `Scene::colorMap` ([scene.cpp](../viewer/scene.cpp))
- Tests: [tests/test_color_themes.cpp](../../tests/test_color_themes.cpp), and `colorsByTheThreeThemes` in the viewer's tests
