#pragma once
#include <QMainWindow>
#include <functional>
#include <memory>
#include <optional>

#include "lio_sam_offline/bag_summary.hpp"
#include "lio_sam_offline/adjustment.hpp"
#include "scene.hpp"

class QAction;
class QCheckBox;
class QLabel;
class QProgressBar;
class QTimer;
class QVTKOpenGLNativeWidget;

namespace lio_sam_offline {

class LandmarkPanel;

class MainWindow : public QMainWindow {
  Q_OBJECT
 public:
  MainWindow();
  ~MainWindow() override;

  // Each ends in finished() or failed(), some after background work. Ignored while busy.
  void openMapAt(const QString& path);
  void importBagAt(const QString& bag, const QString& config);
  void runMapping();   // maps the imported bag; the result is shown but not saved
  void stopMapping();  // ends the run early, keeping the map so far
  void exportMapTo(const QString& path);
  void exportTrajectoryTo(const QString& path);
  void exportLandmarksTo(const QString& path);
  void saveMapTo(const QString& folder);

  // Places a landmark at a map point. An existing name gains another sighting.
  void addLandmark(std::size_t point, const QString& name, const std::optional<Eigen::Vector3d>& surveyed);
  void setSurveyed(int landmark, const std::optional<Eigen::Vector3d>& surveyed);
  void removeLandmark(int landmark);
  void importLandmarksFrom(const QString& path);  // surveyed coordinates from CSV
  void adjustMap();                               // always starts from the map as opened
  void resetMap();                                // back to the map as opened, keeping the landmarks

  const Map& map() const { return map_; }

  Scene& scene() { return scene_; }

 signals:
  void finished();
  void failed(const QString& message);
  void progressed(int scansRead, int scansTotal);

 protected:
  void closeEvent(QCloseEvent* event) override;

 private:
  void runOrStop();
  void chooseMapFolder();
  void chooseMapFile();
  void chooseBag();
  void chooseExport();
  void chooseTrajectoryExport();
  void chooseLandmarkExport();
  void chooseSave();
  void chooseLandmarkImport();
  void clicked(int x, int y);
  void editLandmark(int landmark);
  bool mayDiscard();  // asks if landmarks or an adjustment would be lost
  void showMap(const QString& title);
  void showLandmarks();
  void setMap(Map map, const QString& title, bool unsaved);
  void showProgress();
  void changeLandmarks(const std::function<void(std::vector<Landmark>&)>& change);
  // Runs `work` on another thread, then `done` with its result on this one.
  template <class T>
  void inBackground(const QString& what, std::function<T()> work, std::function<void(T)> done);
  void setBusy(const QString& what);  // empty: idle
  void showGps();
  void redraw();
  void updateControls();

  Scene scene_;
  QVTKOpenGLNativeWidget* view_;
  QAction *import_, *run_, *openFolder_, *openFile_, *export_, *exportTrajectory_, *exportLandmarks_, *save_;
  QCheckBox* layers_[kLayers];
  LandmarkPanel* landmarks_;
  QLabel *mapInfo_, *bagInfo_;
  QProgressBar* progress_;
  bool busy_ = false;
  Map map_;       // as shown
  Map original_;  // as opened
  QString title_;
  std::vector<LandmarkError> errors_;  // from the last adjustment
  bool adjusted_ = false, unsaved_ = false;
  std::optional<BagSummary> bag_;
  QString bagPath_;
  Config config_;  // the bag's settings
  struct Run;
  std::shared_ptr<Run> run_state_;  // shared with the mapping thread; empty when not mapping
  QTimer* poll_;
};

}  // namespace lio_sam_offline
