// Looking at a LAS or LAZ file in the main window: opening one, what it offers to color and slice by, and what is said of it.
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QLabel>
#include <QLocale>
#include <QStandardItemModel>
#include <cmath>
#include <limits>

#include "audit_window.hpp"
#include "color_themes.hpp"
#include "las_read.hpp"
#include "main_window.hpp"

namespace lio_sam_offline {

void MainWindow::chooseLas() {
  if (!mayDiscard()) return;
  const auto path = QFileDialog::getOpenFileName(this, "Open LAS or LAZ file", {}, "LiDAR points (*.las *.laz *.LAS *.LAZ)");
  if (!path.isEmpty()) openMapAt(path);
}

void MainWindow::showLas() {
  const LasInfo* las = map_.las.get();
  scene_.setLooks(map_.las);
  if (las && audit_) audit_->hide();  // a file has no trail
  // Colors that the file has; the others cannot be chosen.
  auto* items = qobject_cast<QStandardItemModel*>(colorBox_->model());
  const bool has[] = {true, true, las && !las->classes.empty(), las && !las->colors.empty(), true, true, true};
  static_assert(sizeof has / sizeof *has == 4 + kThemes, "one for each choice in Color by");
  for (int i = 0; items && i < colorBox_->count(); ++i) items->item(i)->setEnabled(has[i]);
  if (!has[colorBox_->currentIndex()]) colorBox_->setCurrentIndex(0);

  // A map's slice is measured from its path; a file's is its own elevations, in its own unit.
  if (!las && !lasSlice_) return;
  lasSlice_ = las != nullptr;
  slice_->setChecked(false);
  sliceUnit_ = unit().meters;
  double low = -3 / sliceUnit_, high = 1 / sliceUnit_;
  if (las) {
    float least = std::numeric_limits<float>::max(), most = std::numeric_limits<float>::lowest();
    for (const auto& p : *map_.cloud) least = std::min(least, p.z), most = std::max(most, p.z);
    low = std::floor(least / sliceUnit_), high = std::ceil(most / sliceUnit_);
  }
  for (auto* box : {sliceFrom_, sliceTo_}) {
    const QSignalBlocker quiet(box);
    box->setRange(las ? -100000 : -1000, las ? 100000 : 10000);
    box->setSuffix(QString(" ") + unit().label);
    box->setValue(box == sliceFrom_ ? low : high);
  }
  slice_->setToolTip(las ? "Hides roofs and trees, or the ground. Heights are the file's elevations."
                         : "Hides roofs and trees, or the ground. Heights are measured from the path nearby.");
}

void MainWindow::showLasInfo() {
  const LasInfo& las = *map_.las;
  const QLocale english(QLocale::English);
  QString text = english.toString(qulonglong(map_.cloud->size())) + " points";
  if (las.every > 1) text += QString(", 1 in %1 of %2").arg(las.every).arg(english.toString(qulonglong(las.total)));
  text += "\nView only\n" + title_;
  if (!las.system.empty()) text += "\n" + QString::fromStdString(las.system);
  text += QString("\nIn ") + unit().name;
  if (las.noise > 0) text += "\n" + english.toString(qulonglong(las.noise)) + " noise or withheld points left out";
  if (!las.classes.empty())
    text += "\nClass colors: ground brown, vegetation green, building red, water blue, bridge yellow, other gray";
  if (!las.note.empty()) text += "\n" + QString::fromStdString(las.note);
  mapInfo_->setText(text);
}

}  // namespace lio_sam_offline
