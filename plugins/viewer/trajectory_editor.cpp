// The trajectory editor: the path alone, from above, with its nodes, the control points and a grid.
#include <QAction>
#include <QCheckBox>
#include <QDockWidget>
#include <QStatusBar>
#include <algorithm>

#include "control_lines.hpp"
#include "landmark_panel.hpp"
#include "main_window.hpp"
#include "node_panel.hpp"
#include "path_panel.hpp"
#include "trajectory_panel.hpp"

namespace lio_sam_offline {

void MainWindow::setEditor(bool on) {
  if (on && (busy_ || map_.trajectory.empty())) on = false;
  if (on != scene_.isEditor()) {
    if (on) {
      setMeasuring(false);
      if (shifting_) setShift(false);
      landmarks_->stopPlacing();
      path_->stopSelecting();
      selection_.reset();
      viewBefore_ = scene_.view();
      editorHid_ = !pathDock_->isHidden();
      pathDock_->hide();
      node_ = std::min(node_, map_.trajectory.size() - 1);
      setView(View::Top);
      scene_.setEditor(true);
      showTies(map_.trajectory);
      showScans();
      scene_.frameAll();
      statusBar()->showMessage(map_.scans.empty()
                                   ? "Trajectory editor: this map did not record its scans. Process the recording again to "
                                     "insert nodes."
                                   : "Trajectory editor: drag a node, or click it and type its coordinates");
    } else {
      scene_.setEditor(false);
      scene_.setMarker({});
      if (statusBar()->currentMessage().startsWith("Trajectory editor:")) statusBar()->clearMessage();
      if (editorHid_) pathDock_->show();
      if (scene_.view() == View::Top) setView(viewBefore_);
    }
    nodeDock_->setVisible(on);
    showNode();
  }
  updateControls();
  redraw();
}

void MainWindow::showNode() {
  if (!scene_.isEditor() || map_.trajectory.empty()) return;
  node_ = std::min(node_, map_.trajectory.size() - 1);
  const Eigen::Vector3d at = map_.trajectory[node_].position;
  nodes_->show(int(node_), int(map_.trajectory.size()), at + map_.origin.value_or(Eigen::Vector3d::Zero()), unit());
  scene_.setMarker(at);
  QStringList control, check;
  for (const auto& t : ties_)
    if (t.keyframe == node_ && t.role != TieRole::None)
      (t.role == TieRole::Control ? control : check) << QString::fromStdString(t.name);
  QStringList tied;
  if (!control.isEmpty()) tied << "Control: " + control.join(", ");
  if (!check.isEmpty()) tied << "Check only: " + check.join(", ");
  nodes_->setTied(tied.join(". "));
}

void MainWindow::selectNode(std::size_t node) {
  if (node >= map_.trajectory.size()) return;
  node_ = node;
  scan_.reset();
  nodes_->setScan({}, !map_.scans.empty());
  showNode();
  showTime(map_.trajectory[node]);
  trajectory_->setMarker(node);
  redraw();
}

void MainWindow::showScans() {
  scan_.reset();
  nodes_->setScan({}, !map_.scans.empty());
  if (!scene_.isEditor()) return;
  ticks_.clear();
  std::vector<Eigen::Vector3d> places;
  if (!map_.sizes.empty()) {
    const auto at = scanPoses(map_);
    for (std::size_t i = 0; i < map_.scans.size(); ++i)
      if (map_.scans[i].after < map_.trajectory.size() && !isNode(map_, i))
        ticks_.push_back(i), places.push_back(at[i].translation());
  }
  scene_.setScans(places);
}

void MainWindow::selectScan(std::size_t scan) {
  if (busy_ || !scene_.isEditor() || scan >= map_.scans.size() || isNode(map_, scan)) return;
  scan_ = scan;
  nodes_->setScan(QString("Scan at %1 s").arg(secondsOf(scan), 0, 'f', 2));
  scene_.setMarker(scanPoses(map_)[scan].translation());
  redraw();
}

double MainWindow::secondsOf(std::size_t scan) const {
  return double(map_.scans[scan].timeNs) * 1e-9 - map_.trajectory.front().time;
}

void MainWindow::insertNodeThere() {
  if (busy_ || !scene_.isEditor() || !scan_) return;
  const std::size_t scan = *scan_, node = std::size_t(map_.scans[scan].after) + 1;
  const QString about = QString("Node %1 at %2 s").arg(node).arg(secondsOf(scan), 0, 'f', 2);
  node_ = node;
  changePath(
      "Inserting a node …", [map = map_, scan] { return insertNode(map, scan); },
      QString("Inserted node %1. Undo goes back.").arg(node), {}, "insert", about, false);
}

void MainWindow::showTies(const std::vector<TrajectoryPoint>& path) {
  if (!scene_.isEditor()) return;
  if (&path == &map_.trajectory) ties_ = controlTies(map_);
  std::vector<Scene::Tie> lines;
  for (const auto& t : ties_)
    lines.push_back({path.at(t.keyframe).position, path[t.keyframe].transform() * t.local, t.control, t.check, t.role});
  scene_.setTies(lines);
  scene_.setCoordinates(map_.origin.value_or(Eigen::Vector3d::Zero()), unit().metres);
}

void MainWindow::dragNode(std::size_t node, const Eigen::Vector2d& shift, bool done) {
  if (busy_ || node >= map_.trajectory.size()) return;
  if (node != node_) selectNode(node);
  const Eigen::Vector3d move(shift.x(), shift.y(), 0);
  if (done) return moveNode(node, move);
  if (map_.sizes.empty()) return;
  // The map points follow once the node is let go.
  const auto path = movedPath(map_, {node, node}, {move, {0, 0, 0}}, nodes_->fade());
  scene_.setLine(Layer::Path, path);
  showTies(path);
  scene_.setMarker(path[node].position);
  nodes_->show(int(node), int(path.size()), path[node].position + map_.origin.value_or(Eigen::Vector3d::Zero()), unit());
  redraw();
}

void MainWindow::moveNode(std::size_t node, const Eigen::Vector3d& shift) {
  if (busy_ || node >= map_.trajectory.size()) return;
  if (map_.sizes.empty()) {
    statusBar()->showMessage("This map does not record its scans. Process the bag again to edit its path.");
    return;
  }
  if (shift.isZero()) return selectNode(node);
  changePath(
      "Moving the node …",
      [map = map_, node, shift, fade = nodes_->fade()] { return moveStretch(map, {node, node}, {shift, {0, 0, 0}}, fade); },
      QString("Moved node %1 by %2 %3. Undo goes back.").arg(node).arg(shift.norm() / unit().metres, 0, 'f', 3).arg(unit().label),
      {}, "edit",
      QString("Node %1 shifted by %2, %3, %4 m, fading out over %5 m of path on each side")
          .arg(node)
          .arg(shift.x(), 0, 'f', 4)
          .arg(shift.y(), 0, 'f', 4)
          .arg(shift.z(), 0, 'f', 4)
          .arg(nodes_->fade(), 0, 'f', 2));
}

void MainWindow::deleteNode() {
  if (busy_ || !scene_.isEditor() || map_.sizes.empty()) return;
  if (isInsertedNode(map_, node_))
    return changePath(
        "Removing the node …", [map = map_, node = node_] { return removeNode(map, node); },
        QString("Removed the inserted node %1. Undo goes back.").arg(node_), {}, "remove-node", QString("Node %1").arg(node_),
        false);
  changePath(
      "Deleting the node …", [map = map_, node = node_] { return deleteStretch(map, {node, node}); },
      QString("Deleted node %1. Undo goes back.").arg(node_), {}, "delete", QString("Node %1, with its points").arg(node_));
}

}  // namespace lio_sam_offline
