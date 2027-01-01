// Localizing an opened LAS or LAZ file in the main window: the dialog, and the clicks that give it its points.
#include <QFileDialog>
#include <QStatusBar>
#include <filesystem>
#include <fstream>

#include "localize_las_dialog.hpp"
#include "main_window.hpp"
#include "snap_marker.hpp"

namespace lio_sam_offline {

void MainWindow::chooseLocalizeLas() {
  if (busy_ || !map_.las) return;
  if (lasLocalize_) {
    lasLocalize_->show(), lasLocalize_->raise();
    return;
  }
  LasFrame frame;
  try {
    frame = lasFrame(lasPath_.toStdString());
  } catch (const std::exception& e) {
    emit failed(QString::fromUtf8(e.what()));
    return;
  }
  setMeasuring(false);
  setDrawingArea(false);
  lasLocalize_ = new LasLocalizeDialog(lasPath_, frame, this);
  connect(lasLocalize_, &LasLocalizeDialog::loadAsked, this, [this] {
    const QString path = QFileDialog::getOpenFileName(lasLocalize_, "Coordinates that points must have", {}, "CSV (*.csv)");
    if (!path.isEmpty() && lasLocalize_) lasLocalize_->loadTargets(path);
  });
  connect(lasLocalize_, &LasLocalizeDialog::saveAsked, this, [this] {
    const QString path = QFileDialog::getSaveFileName(lasLocalize_, "Save the localized file", "localized.las", "LAS (*.las)");
    if (!path.isEmpty()) localizeLasTo(path);
  });
  connect(lasLocalize_, &LasLocalizeDialog::lookAsked, this, [this](const Eigen::Vector3d& full) {
    if (!map_.origin) return;
    scene_.zoomTo(full - *map_.origin);
    redraw();
  });
  connect(lasLocalize_, &LasLocalizeDialog::pickAsked, this, [this] {
    setMeasuring(false);
    setDrawingArea(false);
    statusBar()->showMessage("Click the point in the map. With Snap on, a building corner or pole gives its foot");
  });
  lasLocalize_->show();
}

bool MainWindow::pickingLasPoint() const {
  return lasLocalize_ && lasLocalize_->isVisible() && lasLocalize_->waiting() && !measuring_ && !drawingArea_;
}

void MainWindow::pickLasPoint(int x, int y) {
  const auto at = snap3At(x, y);
  if (!at || !map_.origin) {
    statusBar()->showMessage("No point there: click directly on a point, or zoom in");
    return;
  }
  lasLocalize_->picked(Eigen::Vector3d(at->at.x(), at->at.y(), at->height) + *map_.origin);
}

void MainWindow::localizeLasTo(const QString& out) {
  if (busy_ || !lasLocalize_) return;
  const std::filesystem::path made(out.toStdString());
  const std::string picks = (made.parent_path() / (made.stem().string() + "-picked.csv")).string();
  LasLocalizeOptions options;
  options.scale = lasLocalize_->scale();
  inBackground<LasLocalized>(
      "Localizing …",
      [in = lasLocalize_->file().toStdString(), targets = lasLocalize_->targets().toStdString(), text = lasLocalize_->picks(),
       picks, made = out.toStdString(), options] {
        std::error_code ec;
        if (std::filesystem::equivalent(picks, targets, ec))
          throw std::runtime_error(picks + " holds the coordinates that were loaded: choose another name for the new file");
        std::ofstream file(picks, std::ios::binary);
        file << text;
        file.close();
        if (!file) throw std::runtime_error(picks + ": cannot be written");
        try {
          return localizeLas(in, picks, targets, made, options);
        } catch (...) {
          std::filesystem::remove(picks, ec);
          throw;
        }
      },
      [this, out](LasLocalized done) {
        statusBar()->showMessage(QString("Saved %1: %2 points. Open it to look at it.").arg(out).arg(qulonglong(done.points)));
      });
}

}  // namespace lio_sam_offline
