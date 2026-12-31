# LAS and LAZ

Opens any maker's LAS or LAZ, to look at and measure; nothing is changed or written. How to use it:
[docs/guide/viewer.md](../../docs/guide/viewer.md#las-and-laz-files).

| File | Purpose |
|---|---|
| [las_read](las_read.hpp) | `openLas()` for the viewer, and `lasFrame()` and `forEachLasPoint()`, used by [certifying-cloud](../certifying-cloud/). The colours of the classes. No Qt |
| [las_window](las_window.cpp) | The main window's part: File → Open → LAS or LAZ file, colours, the height slice and what is said of the file |

Writing LAS is in [the export](../../src/las.cpp).
