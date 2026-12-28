// The path shift view in the main window: what it compares, and when it opens and closes.
#include <QAction>
#include <QDockWidget>
#include <QFileDialog>
#include <QImage>
#include <QScrollArea>
#include <QScrollBar>
#include <QStatusBar>
#include <QTimer>
#include <QVTKOpenGLNativeWidget.h>

#include "main_window.hpp"
#include "shift_overlay.hpp"
#include "shift_panel.hpp"

namespace lio_sam_offline {

std::optional<PathShift> MainWindow::shiftSince(ShiftSince since) const {
  const auto& now = map_.trajectory;
  if (since == ShiftSince::Adjust)
    return map_.unadjusted.size() == now.size() ? pathShift(map_.unadjusted, map_.origin, now, map_.origin) : std::nullopt;
  const auto moved = [&](const Map& before) {
    if (before.trajectory.size() != now.size() || before.origin != map_.origin) return true;
    for (std::size_t k = 0; k < now.size(); ++k)
      if (before.trajectory[k].position != now[k].position) return true;
    return false;
  };
  if (since == ShiftSince::Opened)
    return moved(original_) ? pathShift(original_.trajectory, original_.origin, now, map_.origin) : std::nullopt;
  for (auto s = undo_.rbegin(); s != undo_.rend(); ++s)  // not every step moves the path
    if (moved(s->map)) return pathShift(s->map.trajectory, s->map.origin, now, map_.origin);
  return std::nullopt;
}

void MainWindow::setShift(bool on) {
  if (!on) return closeShift();
  for (const auto since : {ShiftSince::Adjust, ShiftSince::LastChange, ShiftSince::Opened})
    if (shiftSince(since)) return openShift(since);
  updateControls();  // the menu line was ticked by the click
}

void MainWindow::openShift(ShiftSince since) {
  if (busy_ || !shiftSince(since)) return updateControls();
  if (!shifting_) {
    setEditor(false);
    shiftHid_ = !trajectoryDock_->isHidden();
    trajectoryDock_->hide();
    shifting_ = true;
    shiftDock_->show();
    // Once it is laid out: as high as it takes to see all of the panel, if the window has room.
    QTimer::singleShot(0, this, [this] {
      const auto* scroll = qobject_cast<QScrollArea*>(shiftDock_->widget());
      if (const int hidden = scroll->verticalScrollBar()->maximum(); shifting_ && hidden > 0)
        resizeDocks({shiftDock_}, {shiftDock_->height() + hidden}, Qt::Vertical);
    });
    scene_.setBackdrop(true);
  }
  shiftPanel_->setSince(since);
  showShift();
  updateControls();
  shiftPanel_->play();
}

void MainWindow::closeShift() {
  if (shifting_) {
    shifting_ = false;
    shiftPanel_->stop();
    shiftOverlay_->hide();
    scene_.setBackdrop(false);
    scene_.setMarker({});
    shiftDock_->hide();
    if (shiftHid_) trajectoryDock_->show();
  }
  updateControls();
  redraw();
}

void MainWindow::showShift() {
  if (!shifting_) return;
  shift_ = shiftSince(shiftPanel_->since());
  for (const auto since : {ShiftSince::Adjust, ShiftSince::LastChange, ShiftSince::Opened})
    if (!shift_ && (shift_ = shiftSince(since))) shiftPanel_->setSince(since);
  if (!shift_) return closeShift();
  shiftPanel_->setChoices(shiftSince(ShiftSince::Adjust).has_value(), shiftSince(ShiftSince::LastChange).has_value(),
                          shiftSince(ShiftSince::Opened).has_value());
  shiftPanel_->show(*shift_, unit());
  drawShift();
}

void MainWindow::drawShift() {
  if (!shifting_ || !shift_) return;
  static const char* const kWas[] = {"before Adjust", "before the last change", "as opened"};
  shiftOverlay_->show(*shift_, shiftPanel_->part(), shiftPanel_->lines(), shiftPanel_->enlarged(), shiftPanel_->progress(),
                      unit(), kWas[int(shiftPanel_->since())]);
  redraw();
}

void MainWindow::afterCorrection(ShiftSince since) {
  if (shifting_ || shiftPanel_->opensByItself()) openShift(since);
}

bool MainWindow::saveViewTo(const QString& path) {
  redraw();
  return view_->grabFramebuffer().save(path);
}

void MainWindow::chooseShiftPicture() {
  QFileDialog dialog(this, "Save picture", "path-shift.png", "PNG (*.png)");
  dialog.setAcceptMode(QFileDialog::AcceptSave);
  dialog.setDefaultSuffix("png");
  if (!dialog.exec()) return;
  const QString path = dialog.selectedFiles().value(0);
  statusBar()->showMessage(saveViewTo(path) ? "Saved " + path : "Could not write " + path);
}

}  // namespace lio_sam_offline
