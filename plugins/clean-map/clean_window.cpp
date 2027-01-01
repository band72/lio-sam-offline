// Clean map in the main window.
#include <QStatusBar>

#include "clean.hpp"
#include "main_window.hpp"

namespace lio_sam_offline {

void MainWindow::cleanTheMap() {
  if (map_.sizes.empty()) return;
  CleanOptions options;
  for (int i = 0; i < 6; ++i) options.selfBox[std::size_t(i)] = config_.selfBox[i];
  inBackground<Cleaned>(
      "Removing the vehicle and moving things …", [map = map_, options] { return cleanMap(map, options); },
      [this](Cleaned c) {
        const QString said = QString("Removed %1 points of the vehicle and of things that moved").arg(c.removed);
        if (c.removed) {
          remember();
          map_ = std::move(c.map);
          base_ = map_;
          note("clean", said, {}, false);
          showMap(false);
          updateControls();
          redraw();
        }
        statusBar()->showMessage(said);
      });
}

}  // namespace lio_sam_offline
