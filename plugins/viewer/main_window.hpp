#pragma once
#include <QMainWindow>
#include <functional>
#include <optional>

#include "lio_sam_offline/bag_summary.hpp"
#include "scene.hpp"

class QAction;
class QCheckBox;
class QLabel;
class QProgressBar;
class QVTKOpenGLNativeWidget;

namespace lio_sam_offline {

class MainWindow : public QMainWindow {
  Q_OBJECT
 public:
  MainWindow();
  ~MainWindow() override;

  // Each starts background work and ends in finished() or failed(). Ignored while busy.
  void openMapAt(const QString& path);
  void importBagAt(const QString& bag, const QString& config);
  void exportMapTo(const QString& path);

  Scene& scene() { return scene_; }

 signals:
  void finished();
  void failed(const QString& message);

 private:
  void chooseMapFolder();
  void chooseMapFile();
  void chooseBag();
  void chooseExport();
  // Runs `work` on another thread, then `done` with its result on this one.
  template <class T>
  void inBackground(const QString& what, std::function<T()> work, std::function<void(T)> done);
  void setBusy(const QString& what);  // empty: idle
  void showGps();
  void redraw();
  void updateControls();

  Scene scene_;
  QVTKOpenGLNativeWidget* view_;
  QAction *import_, *run_, *openFolder_, *openFile_, *export_;
  QCheckBox* layers_[3];
  QLabel *mapInfo_, *bagInfo_;
  QProgressBar* progress_;
  bool busy_ = false;
  Map map_;
  std::optional<BagSummary> bag_;
};

}  // namespace lio_sam_offline
