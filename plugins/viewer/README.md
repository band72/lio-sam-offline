# Viewer

Desktop window for building, viewing, correcting and exporting maps, with no ROS. Built on Qt 5 and VTK.

- How to use it: [The viewer](../../docs/guide/viewer.md), [Editing the path](../../docs/guide/editing.md),
  [Control points](../../docs/guide/control-points.md)
- How to install it: [Install](../../docs/guide/install.md)

| File | Purpose |
|---|---|
| `main_window.*` | The window, what each button does, and Undo |
| `main_menu.cpp` | The menu bar. Its lines press the same buttons |
| `help_window.*`, `guide.qrc` | The Help window, and which pages of `docs/guide` are built in. A new page goes into both; the tests check that, and every link |
| `scene.*` | Drawing, the 2D and 3D views, picking and handles |
| `landmark_panel.*`, `path_panel.*` | The panels on the right |
| `settings_dialog.*` | The settings form |
| `desktop/` | Icon and menu entry |
| `test_viewer.cpp` | Tests. They need no screen: `ctest --test-dir build -R viewer` |

It is skipped if Qt 5 or VTK is missing, or with `-DLIO_SAM_BUILD_VIEWER=OFF`.
