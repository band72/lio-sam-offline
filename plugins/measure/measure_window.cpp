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

std::vector<std::string> MainWindow::measureLabels() const { return overlay_->labels(); }

void MainWindow::setMeasuring(bool on, bool solid) {
  if (on && (busy_ || !map_.cloud)) on = false;
  if (on != measuring_) {
    if (on) {
      setDrawingArea(false);
      setEditor(false);
      landmarks_->stopPlacing();
      path_->stopSelecting();
      clearSelection();  // whose handles would catch the clicks
      measureHid_ = !pathDock_->isHidden();
      pathDock_->hide();
    } else {
      measure_->finish();
      if (statusBar()->currentMessage().startsWith("Measure")) statusBar()->clearMessage();
      if (measureHid_) pathDock_->show();
    }
    measuring_ = on;
    measureDock_->setVisible(on);
  }
  if (on) {
    solid_ = solid;  // before the view changes, which would end the tool from above
    overlay_->setSolid(solid);
    measure_->setSolid(solid);
    if (!solid)
      setView(View::Top);
    else if (scene_.isFlat())
      setView(View::Perspective);
    measureDock_->setWindowTitle(solid ? "Measure in 3D" : "Measure in 2D");
    statusBar()->showMessage(solid ? "Measure in 3D: click two places in the map."
                                   : "Measure: click two places in the map. Distances are horizontal.");
  }
  drawMeasurements({});
  updateControls();
  redraw();
}

void MainWindow::drawMeasurements(const std::optional<Eigen::Vector2d>& cursor, std::optional<double> height) {
  measuring_ ? overlay_->show(measure_->all(), cursor, measure_->unit(), height) : overlay_->hide();
  if (!measuring_ || !snapping()) snapMarker_->show({});
}

std::optional<Snap> MainWindow::snapAt(int x, int y) const {
  const Eigen::Vector2d at = scene_.fromAbove(x, y);
  const double reach = snapReach(x, y);
  // The places of the unfinished measurement come first, so that a path can end and an area can close.
  if (measure_->measuring())
    if (const auto own = snapTo(at, reach / 2, measure_->all().back().at, {}, {})) return own;
  if (!snapping()) return std::nullopt;
  if (const auto end = lineEndAt(x, y, false)) return end;
  std::vector<Eigen::Vector2d> marks;
  if (scene_.isVisible(Layer::Landmarks))
    for (const auto& l : map_.landmarks)
      for (const auto& s : l.seen) marks.push_back(positionOf(map_, s).head<2>());
  static const MapCloud none;
  return snapTo(at, reach, marks, scene_.isVisible(Layer::Map) ? *map_.cloud : none,
                [this](std::size_t i) { return scene_.shows(i); });
}

std::optional<Snap> MainWindow::measure3At(int x, int y) const {
  // The places of the unfinished measurement come first, so that a path can end where it is.
  if (measure_->measuring()) {
    const Measurement& own = measure_->all().back();
    std::optional<Snap> nearest;
    double least = 5;                                    // pixels
    for (std::size_t i = 0; i < own.height.size(); ++i)  // of equally near ones, the latest
      if (const double d = (scene_.toPixels({own.at[i].x(), own.at[i].y(), own.height[i]}) - Eigen::Vector2d(x, y)).norm();
          d <= least)
        least = d, nearest = Snap{own.at[i], SnapKind::Mark, {}, own.height[i]};
    if (nearest) return nearest;
  }
  if (const auto end = lineEndAt(x, y, true)) return end;
  return snap3At(x, y);
}

void MainWindow::measureAt(int x, int y) {
  if (solid_) {
    const auto snap = measure3At(x, y);
    if (snap)
      measure_->add(snap->at, snap->height);
    else
      statusBar()->showMessage("No map point there");
    return;
  }
  const auto snap = snapAt(x, y);
  measure_->add(snap ? snap->at : scene_.fromAbove(x, y));
}

void MainWindow::measureHover(int x, int y) {
  if (!measuring_ || busy_ || (!snapping() && !measure_->measuring())) return;
  if (solid_) {
    const auto snap = measure3At(x, y);
    if (measure_->measuring()) snap ? measure_->point(snap->at, snap->height) : measure_->point(std::nullopt);
    snap ? drawMeasurements(snap->at, snap->height) : drawMeasurements({});
    snapMarker_->show(snapping() ? snap : std::nullopt);
    redraw();
    return;
  }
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
