// The approved area in the main window: its panel, turning it on and off, and its keys.
#include <QAction>
#include <QDockWidget>
#include <QFileDialog>
#include <QStatusBar>
#include <algorithm>
#include <limits>

#include "area_tool.hpp"
#include "landmark_panel.hpp"
#include "main_window.hpp"
#include "path_panel.hpp"
#include "scroll_panel.hpp"

namespace lio_sam_offline {

void MainWindow::makeAreaTool() {
  area_ = new AreaTool(scene_.renderer());
  areaDock_ = new QDockWidget("Approved area");
  areaDock_->setObjectName("areaDock");
  areaDock_->setFeatures(QDockWidget::NoDockWidgetFeatures);
  areaDock_->setWidget(new ScrollPanel(area_));
  addDockWidget(Qt::RightDockWidgetArea, areaDock_);
  areaDock_->hide();
  areaAction_ = new QAction("Approved area", this);
  areaAction_->setObjectName("approvedArea");
  areaAction_->setCheckable(true);
  areaAction_->setToolTip("Outline the only part of the site to certify, for Certifying map");
  connect(areaAction_, &QAction::triggered, this, &MainWindow::setDrawingArea);
  connect(area_, &AreaTool::changed, this, [this] { redraw(); });
  connect(area_, &AreaTool::failed, this, &MainWindow::failed);
  connect(area_, &AreaTool::openAsked, this, [this] { chooseAreaFile(false); });
  connect(area_, &AreaTool::saveAsked, this, [this] { chooseAreaFile(true); });
}

void MainWindow::setDrawingArea(bool on) {
  if (on && (busy_ || !map_.cloud)) on = false;
  if (on == drawingArea_) return;
  if (on) {
    setMeasuring(false);
    setEditor(false);
    landmarks_->stopPlacing();
    path_->stopSelecting();
    clearSelection();  // whose handles would catch the clicks
    setView(View::Top);
    float floor = std::numeric_limits<float>::max();
    for (const auto& p : *map_.cloud) floor = std::min(floor, p.z);
    area_->setMap(map_.origin, unit(), map_.cloud->empty() ? 0 : floor);
    statusBar()->showMessage("Approved area: click its corners in order.");
  } else if (statusBar()->currentMessage().startsWith("Approved area")) {
    statusBar()->clearMessage();
  }
  drawingArea_ = on;
  areaDock_->setVisible(on);
  updateControls();
  redraw();
}

bool MainWindow::areaKey(int key) {
  if (!drawingArea_) return false;
  if (key == Qt::Key_Backspace)
    area_->removeLast();
  else if (key == Qt::Key_Escape || key == Qt::Key_Return || key == Qt::Key_Enter)
    setDrawingArea(false);
  else
    return false;
  return true;
}

void MainWindow::chooseAreaFile(bool save) {
  const QString kind = "Approved area (*.csv)";
  const QString path = save ? QFileDialog::getSaveFileName(this, "Save approved area", "approved-area.csv", kind)
                            : QFileDialog::getOpenFileName(this, "Open approved area", {}, kind);
  if (path.isEmpty()) return;
  save ? area_->save(path) : area_->open(path);
}

}  // namespace lio_sam_offline
