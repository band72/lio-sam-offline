// The measuring tool in the main window: turning it on and off, and what the mouse and keys do meanwhile.
#include <QAction>
#include <QDockWidget>
#include <QKeyEvent>
#include <QStatusBar>

#include "landmark_panel.hpp"
#include "main_window.hpp"
#include "measure_overlay.hpp"
#include "measure_panel.hpp"
#include "path_panel.hpp"
#include "snap_marker.hpp"

namespace lio_sam_offline {

void MainWindow::setMeasuring(bool on) {
  if (on && (busy_ || !map_.cloud)) on = false;
  if (on != measuring_) {
    if (on) {
      setEditor(false);
      landmarks_->stopPlacing();
      path_->stopSelecting();
      clearSelection();  // whose handles would catch the clicks
      setView(View::Top);
      measureHid_ = !pathDock_->isHidden();
      pathDock_->hide();
      statusBar()->showMessage("Measure: click two places in the map. Distances are horizontal.");
    } else {
      measure_->finish();
      if (measureHid_) pathDock_->show();
    }
    measuring_ = on;
    measureDock_->setVisible(on);
  }
  drawMeasurements({});
  updateControls();
  redraw();
}

void MainWindow::drawMeasurements(const std::optional<Eigen::Vector2d>& cursor) {
  measuring_ ? overlay_->show(measure_->all(), cursor, measure_->unit()) : overlay_->hide();
  if (!measuring_ || !snapping()) snapMarker_->show({});
}

bool MainWindow::snapping() const { return snapAction_->isChecked(); }

void MainWindow::setSnapping(bool on) {
  snapAction_->setChecked(on);
  measure_->setSnaps(on);
  drawMeasurements({});
  redraw();
  statusBar()->showMessage(!on          ? "Snap is off: measuring takes exactly the place you click"
                           : measuring_ ? "Snap is on: to building corners, the centre of round things, landmarks and walls"
                                        : "Snap is on. It works while you measure: Tools → Measure in 2D");
}

std::optional<Snap> MainWindow::snapAt(int x, int y) const {
  constexpr double kReach = 10;  // pixels
  const Eigen::Vector2d at = scene_.fromAbove(x, y);
  const double reach = kReach * (scene_.fromAbove(x + 1, y) - at).norm();
  // The places of the unfinished measurement come first, so that a path can end and an area can close.
  if (measure_->measuring())
    if (const auto own = snapTo(at, reach / 2, measure_->all().back().at, {}, {})) return own;
  if (!snapping()) return std::nullopt;
  std::vector<Eigen::Vector2d> marks;
  if (scene_.isVisible(Layer::Landmarks))
    for (const auto& l : map_.landmarks)
      for (const auto& s : l.seen) marks.push_back(positionOf(map_, s).head<2>());
  static const MapCloud none;
  return snapTo(at, reach, marks, scene_.isVisible(Layer::Map) ? *map_.cloud : none,
                [this](std::size_t i) { return scene_.shows(i); });
}

void MainWindow::measureAt(int x, int y) {
  const auto snap = snapAt(x, y);
  measure_->add(snap ? snap->at : scene_.fromAbove(x, y));
}

void MainWindow::measureHover(int x, int y) {
  if (!measuring_ || busy_ || (!snapping() && !measure_->measuring())) return;
  const auto snap = snapAt(x, y);
  const Eigen::Vector2d at = snap ? snap->at : scene_.fromAbove(x, y);
  if (measure_->measuring()) measure_->point(at);
  drawMeasurements(at);
  snapMarker_->show(snapping() ? snap : std::nullopt);
  redraw();
}

bool MainWindow::measureKey(int key) {
  if (!measuring_) return false;
  if (key == Qt::Key_Return || key == Qt::Key_Enter)
    measure_->finish();
  else if (key == Qt::Key_Backspace)
    measure_->removeLast();
  else if (key == Qt::Key_Escape && !measure_->measuring())
    setMeasuring(false);
  else if (key == Qt::Key_Escape)  // first only the unfinished measurement
    while (measure_->measuring()) measure_->removeLast();
  else
    return false;
  return true;
}

}  // namespace lio_sam_offline
