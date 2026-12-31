// Snap in the main window: its switch, and landmarks that are placed with it. Measuring uses it in plugins/measure.
#include <QAction>
#include <QStatusBar>

#include "landmark_panel.hpp"
#include "main_window.hpp"
#include "measure_panel.hpp"
#include "snap_marker.hpp"

namespace lio_sam_offline {

bool MainWindow::snapping() const { return snapAction_->isChecked(); }
std::string MainWindow::snapShown() const { return snapMarker_->label(); }

void MainWindow::setSnapping(bool on) {
  snapAction_->setChecked(on);
  measure_->setSnaps(on);
  snapMarker_->show({});  // until the mouse moves again
  drawMeasurements({});
  redraw();
  statusBar()->showMessage(
      scene_.isEditor() && !on ? "Snap is off: a node goes where you drop it"
      : landmarks_->placing()  ? on ? "Snap is on: click near a building corner or the centre of something round"
                                    : "Snap is off: a landmark goes to the very point you click"
      : !on                    ? "Snap is off: measuring takes exactly the place you click"
      : scene_.isEditor()      ? "Snap is on: the node under the mouse is marked, and a dragged node lands on another"
      : measuring_             ? "Snap is on: to building corners, the centre of round things, landmarks and walls"
                               : "Snap is on. It works while you measure or place landmarks, seen from above");
}

double MainWindow::snapReach(int x, int y) const {
  constexpr double kReach = 10;  // pixels
  return kReach * (scene_.fromAbove(x + 1, y) - scene_.fromAbove(x, y)).norm();
}

std::optional<SnappedLandmark> MainWindow::objectAt(int x, int y) const {
  if (!snapping() || !scene_.isFlat() || !scene_.isVisible(Layer::Map)) return std::nullopt;
  return snapLandmark(map_, scene_.fromAbove(x, y), snapReach(x, y), [this](std::size_t i) { return scene_.shows(i); });
}

void MainWindow::placeHover(int x, int y) {
  if (!landmarks_->placing() || busy_) return;
  const auto object = objectAt(x, y);
  if (!object && snapMarker_->label().empty()) return;
  snapMarker_->show(object ? std::optional(Snap{object->at.head<2>(), object->kind}) : std::nullopt);
  redraw();
}

}  // namespace lio_sam_offline
