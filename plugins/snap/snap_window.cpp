// Snap in the main window: its switch, and landmarks that are placed with it. Measuring uses it in plugins/measure.
#include <QAction>
#include <QStatusBar>
#include <vtkCamera.h>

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
      : landmarks_->placing()  ? on ? "Snap is on: click near a building corner or the center of something round"
                                    : "Snap is off: a landmark goes to the very point you click"
      : !on                    ? "Snap is off: measuring takes exactly the place you click"
      : scene_.isEditor()      ? "Snap is on: the node under the mouse is marked, and a dragged node lands on another"
      : isMeasuring3d()        ? "Snap is on: to the foot of corners and round things, landmarks, and the point under the mouse"
      : measuring_             ? "Snap is on: to building corners, the center of round things, landmarks and walls"
                               : "Snap is on. It works while you measure or place landmarks");
}

double MainWindow::snapReach(int x, int y) const {
  constexpr double kReach = 10;  // pixels
  return kReach * (scene_.fromAbove(x + 1, y) - scene_.fromAbove(x, y)).norm();
}

// How many pixels 1 m across the line of sight takes at `place`.
double MainWindow::pixelsPerMeter(const Eigen::Vector3d& place) const {
  auto* camera = scene_.renderer()->GetActiveCamera();
  const Eigen::Vector3d way(camera->GetDirectionOfProjection()), up(camera->GetViewUp());
  return (scene_.toPixels(place + way.cross(up).normalized()) - scene_.toPixels(place)).norm();
}

std::optional<SnappedLandmark> MainWindow::objectAt(int x, int y) const {
  constexpr double kReach = 10;  // pixels
  if (!snapping() || !scene_.isVisible(Layer::Map)) return std::nullopt;
  const auto shown = [this](std::size_t i) { return scene_.shows(i); };
  if (scene_.isFlat()) return snapLandmark(map_, scene_.fromAbove(x, y), snapReach(x, y), shown);
  // In 3D: the corner or center that the point under the mouse belongs to, at whatever height it was pointed at.
  const auto point = scene_.pick(x, y);
  if (!point) return std::nullopt;
  const auto& p = (*map_.cloud)[*point];
  const double pixels = pixelsPerMeter({p.x, p.y, p.z});
  if (pixels <= 0) return std::nullopt;
  return snapLandmark(map_, {p.x, p.y}, kReach / pixels, shown);
}

std::optional<Snap> MainWindow::snap3At(int x, int y) const {
  constexpr double kReach = 10;  // pixels, on screen as nothing is flat here
  const Eigen::Vector2d mouse(x, y);
  const auto away = [&](const Eigen::Vector3d& place) { return (scene_.toPixels(place) - mouse).norm(); };
  if (snapping() && scene_.isVisible(Layer::Landmarks)) {
    std::optional<Eigen::Vector3d> nearest;
    for (const auto& l : map_.landmarks)
      for (const auto& s : l.seen)
        if (const Eigen::Vector3d at = positionOf(map_, s); away(at) <= kReach && (!nearest || away(at) < away(*nearest)))
          nearest = at;
    if (nearest) return Snap{nearest->head<2>(), SnapKind::Mark, {}, nearest->z()};
  }
  const auto point = scene_.pick(x, y);
  if (!point) return std::nullopt;
  const auto& p = (*map_.cloud)[*point];
  const Eigen::Vector3d pointed(p.x, p.y, p.z);
  if (snapping()) {
    // A corner or center counts where its foot is under the mouse, not higher up.
    const double pixels = pixelsPerMeter(pointed);
    if (pixels > 0) {
      const auto object =
          snapLandmark(map_, pointed.head<2>(), kReach / pixels, [this](std::size_t i) { return scene_.shows(i); });
      // Its height comes from the ground there, which the height slice may hide: then it is not to be had.
      const auto footShown = [&] {
        for (std::size_t i = 0; i < map_.cloud->size(); ++i) {
          const auto& q = (*map_.cloud)[i];
          if (std::abs(q.z - object->at.z()) <= 0.1 && scene_.shows(i) &&
              (Eigen::Vector2d(q.x, q.y) - object->at.head<2>()).norm() <= 1.5)
            return true;
        }
        return false;
      };
      if (object && away(object->at) <= kReach && footShown())
        return Snap{object->at.head<2>(), object->kind, {}, object->at.z()};
    }
  }
  return Snap{pointed.head<2>(), SnapKind::Point, {}, pointed.z()};
}

void MainWindow::placeHover(int x, int y) {
  if (busy_) return;
  if (pickingLasPoint()) {
    const auto at = snapping() ? snap3At(x, y) : std::nullopt;
    const bool object = at && at->kind != SnapKind::Point;
    if (!object && snapMarker_->label().empty()) return;
    snapMarker_->show(object ? std::optional(Snap{at->at, at->kind, {}, scene_.isFlat() ? 0 : at->height}) : std::nullopt);
    redraw();
    return;
  }
  if (!landmarks_->placing()) return;
  const auto object = objectAt(x, y);
  if (!object && snapMarker_->label().empty()) return;
  snapMarker_->show(object ? std::optional(Snap{object->at.head<2>(), object->kind, {}, scene_.isFlat() ? 0 : object->at.z()})
                           : std::nullopt);
  redraw();
}

}  // namespace lio_sam_offline
