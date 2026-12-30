# Audit trail

The window and the question for reasons in the viewer. The trail itself is [audit.hpp](../../src/include/lio_sam_offline/audit.hpp) in the library.

- **Whoever changes a map adds a step** with `record()`. In the viewer that is `MainWindow::note()`, after `remember()` and the change. It compares
  the maps before and after by itself: where the path moved, how far, and the errors at surveyed points.
- The viewer keeps the trail outside the states that Undo and Reset go back to, so neither takes anything out of it. Both add a step.
- `saveMap()` and `replaceMap()` add the last step, with the hash of every file, and write `audit-trail.csv`. `openMap()` compares.
- Lines are kept as they were read, also broken ones, so that a break stays visible. Never rewrite them.
- **Whoever writes a file from a map** calls `MainWindow::exported()`, or `keepExport()` on the command line. For a saved map, `addToFolder()` puts the step
  into its folder at once, unless there are steps there that this trail does not have. `replaceMap()` names such steps before it saves over them.
- [seal_dialog.cpp](seal_dialog.cpp) asks what to seal. [seal.hpp](../../src/include/lio_sam_offline/seal.hpp) writes and checks signature files.
- A reason that is given later is a step of its own that names the others.

How to use it: [docs/guide/audit.md](../../docs/guide/audit.md).
Tests: [test_audit.cpp](../../tests/test_audit.cpp), [test_seal.cpp](../../tests/test_seal.cpp), the viewer's tests, and [check_audit.py](../../tests/independent/check_audit.py), which shares no code.
