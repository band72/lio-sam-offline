// Clean map in the main window.
#include <QInputDialog>
#include <QStatusBar>

#include "clean.hpp"
#include "main_window.hpp"

namespace lio_sam_offline {

void MainWindow::cleanTheMap() {
  if (map_.sizes.empty()) return;
  QStringList now;
  const LengthUnit u = unit();
  for (int i = 0; i < 6; ++i) now << QString::number(config_.selfBox[i] / u.meters);
  bool ok = false;
  const QString typed = QInputDialog::getText(
      this, "Clean map",
      QString("Box around the vehicle, as the lidar sees it (%1): x from, x to, y from, y to, z from, z to.\n").arg(u.label) +
          "All 0 removes only things that moved.",
      QLineEdit::Normal, now.join(", "), &ok);
  if (!ok) return;
  const QStringList cells = typed.split(',');
  CleanOptions options;
  for (int i = 0; i < 6; ++i) {
    bool number = cells.size() == 6;
    const double v = number ? cells[i].trimmed().toDouble(&number) : 0;
    if (!number) return statusBar()->showMessage("The box needs six numbers separated by commas. Nothing was removed.");
    // Untouched numbers keep what their rounding hides.
    if (cells[i].trimmed() != now[i].trimmed()) config_.selfBox[i] = v * u.meters;
    options.selfBox[std::size_t(i)] = config_.selfBox[i];
  }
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
