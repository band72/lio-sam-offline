#include "main_window.hpp"

#include <QVTKOpenGLNativeWidget.h>

#include <QAction>
#include <QCheckBox>
#include <QCloseEvent>
#include <QComboBox>
#include <QDockWidget>
#include <QFileDialog>
#include <QFutureWatcher>
#include <QLabel>
#include <QLocale>
#include <QMenu>
#include <QMessageBox>
#include <QProgressBar>
#include <QSpinBox>
#include <QStatusBar>
#include <QToolBar>
#include <QToolButton>
#include <QVBoxLayout>
#include <QtConcurrent>
#include <memory>

#include "landmark_panel.hpp"
#include "lio_sam_offline/gnss.hpp"

namespace lio_sam_offline {

MainWindow::MainWindow() {
  setWindowTitle("LIO-SAM Offline Viewer");
  resize(1200, 800);

  view_ = new QVTKOpenGLNativeWidget(this);
  view_->setRenderWindow(scene_.window());
  scene_.attach(view_->interactor());
  setCentralWidget(view_);

  const auto action = [this](const char* name, const QString& text, void (MainWindow::*slot)()) {
    auto* a = new QAction(text, this);
    a->setObjectName(name);
    if (slot) connect(a, &QAction::triggered, this, slot);
    return a;
  };
  import_ = action("import", "Import bag…", &MainWindow::chooseBag);
  run_ = action("run", "Run", nullptr);
  run_->setToolTip("Not available yet: use lio-sam-offline process");
  openFolder_ = action("openFolder", "Map folder…", &MainWindow::chooseMapFolder);
  openFile_ = action("openFile", "PCD or PLY file…", &MainWindow::chooseMapFile);
  save_ = action("saveMap", "Save map folder…", &MainWindow::chooseSave);
  export_ = action("export", "Map…", &MainWindow::chooseExport);
  exportTrajectory_ = action("exportTrajectory", "Trajectory…", &MainWindow::chooseTrajectoryExport);
  exportLandmarks_ = action("exportLandmarks", "Landmarks…", &MainWindow::chooseLandmarkExport);

  auto* bar = addToolBar("Main");
  bar->setMovable(false);
  bar->addAction(import_);
  bar->addAction(run_);
  const auto menu = [&](const QString& text, std::initializer_list<QAction*> actions) {
    auto* button = new QToolButton;
    button->setText(text);
    button->setPopupMode(QToolButton::InstantPopup);
    auto* list = new QMenu(button);
    for (auto* a : actions) list->addAction(a);
    button->setMenu(list);
    bar->addWidget(button);
  };
  menu("Open map", {openFolder_, openFile_});
  bar->addAction(save_);
  menu("Export", {export_, exportTrajectory_, exportLandmarks_});

  auto* panel = new QWidget;
  auto* column = new QVBoxLayout(panel);
  const auto heading = [&](const QString& text) { column->addWidget(new QLabel("<b>" + text + "</b>")); };
  heading("Layers");
  const char* names[] = {"layerMap", "layerPath", "layerGps", "layerLandmarks"};
  const char* labels[] = {"Map", "Path", "GPS", "Landmarks"};
  for (int i = 0; i < kLayers; ++i) {
    layers_[i] = new QCheckBox(labels[i]);
    layers_[i]->setObjectName(names[i]);
    layers_[i]->setChecked(true);
    connect(layers_[i], &QCheckBox::toggled, this, [this, i](bool on) {
      scene_.setVisible(static_cast<Layer>(i), on);
      redraw();
    });
    column->addWidget(layers_[i]);
  }
  heading("Color by");
  auto* color = new QComboBox;
  color->addItems({"Height", "Intensity"});
  connect(color, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int i) {
    scene_.setColorBy(static_cast<ColorBy>(i));
    redraw();
  });
  column->addWidget(color);
  heading("Point size");
  auto* size = new QSpinBox;
  size->setRange(1, 10);
  size->setValue(2);
  connect(size, QOverload<int>::of(&QSpinBox::valueChanged), this, [this](int px) {
    scene_.setPointSize(px);
    redraw();
  });
  column->addWidget(size);
  heading("Map");
  mapInfo_ = new QLabel("None open");
  mapInfo_->setObjectName("mapInfo");
  column->addWidget(mapInfo_);
  heading("Bag");
  bagInfo_ = new QLabel("None imported");
  bagInfo_->setObjectName("bagInfo");
  column->addWidget(bagInfo_);
  for (auto* l : {mapInfo_, bagInfo_}) l->setWordWrap(true);
  column->addStretch();
  auto* dock = new QDockWidget("Display");
  dock->setFeatures(QDockWidget::NoDockWidgetFeatures);
  dock->setWidget(panel);
  panel->setMinimumWidth(210);
  addDockWidget(Qt::LeftDockWidgetArea, dock);

  landmarks_ = new LandmarkPanel;
  auto* right = new QDockWidget("Landmarks");
  right->setFeatures(QDockWidget::NoDockWidgetFeatures);
  right->setWidget(landmarks_);
  addDockWidget(Qt::RightDockWidgetArea, right);
  resizeDocks({right}, {320}, Qt::Horizontal);
  connect(landmarks_, &LandmarkPanel::importRequested, this, &MainWindow::chooseLandmarkImport);
  connect(landmarks_, &LandmarkPanel::editRequested, this, &MainWindow::editLandmark);
  connect(landmarks_, &LandmarkPanel::removeRequested, this, &MainWindow::removeLandmark);
  connect(landmarks_, &LandmarkPanel::adjustRequested, this, &MainWindow::adjustMap);
  connect(landmarks_, &LandmarkPanel::resetRequested, this, &MainWindow::resetMap);
  // Leave VTK's event handling before opening a dialog.
  scene_.onClick([this](int x, int y) { QMetaObject::invokeMethod(this, [=] { clicked(x, y); }, Qt::QueuedConnection); });

  progress_ = new QProgressBar;
  progress_->setRange(0, 0);  // busy indicator
  progress_->setMaximumWidth(200);
  statusBar()->addPermanentWidget(progress_);
  setBusy({});
  statusBar()->showMessage("Open a map or import a bag to begin");
}

MainWindow::~MainWindow() = default;

template <class T>
void MainWindow::inBackground(const QString& what, std::function<T()> work, std::function<void(T)> done) {
  if (busy_) return;
  struct Outcome {
    std::optional<T> value;
    QString error;
  };
  using Result = std::shared_ptr<Outcome>;
  setBusy(what);
  // The watcher belongs to this window, so closing it mid-load simply drops the result.
  auto* watcher = new QFutureWatcher<Result>(this);
  connect(watcher, &QFutureWatcher<Result>::finished, this, [this, watcher, done] {
    const Result r = watcher->result();
    watcher->deleteLater();
    setBusy({});
    if (!r->value) {
      statusBar()->showMessage(r->error);
      emit failed(r->error);
      return;
    }
    done(std::move(*r->value));
    updateControls();
    redraw();
    emit finished();
  });
  watcher->setFuture(QtConcurrent::run([work]() -> Result {
    auto r = std::make_shared<Outcome>();
    try {
      r->value = work();
    } catch (const std::exception& e) {
      r->error = QString::fromUtf8(e.what());
    }
    return r;
  }));
}

void MainWindow::openMapAt(const QString& path) {
  inBackground<Map>(
      "Opening " + path + " …", [p = path.toStdString()] { return openMap(p); },
      [this, path](Map map) {
        original_ = map_ = std::move(map);
        errors_.clear();
        adjusted_ = unsaved_ = false;
        landmarks_->stopPlacing();
        title_ = QFileInfo(path).fileName();
        showMap(title_);
        statusBar()->showMessage("Opened " + path);
      });
}

void MainWindow::importBagAt(const QString& bag, const QString& config) {
  struct Imported {
    BagSummary summary;
    std::vector<std::string> unknownKeys;
  };
  inBackground<Imported>(
      "Reading " + bag + " …",
      [b = bag.toStdString(), c = config.toStdString()] {
        const Config settings = loadConfig(c);
        return Imported{summarizeBag(b, settings), settings.unknownKeys};
      },
      [this, bag](Imported in) {
        bag_ = std::move(in.summary);
        QString text = QString("%1\n%2 lidar scans, %3 s\n%4 IMU samples\n%5 GPS fixes")
                           .arg(QFileInfo(bag).fileName()).arg(bag_->scans).arg(bag_->lidarSpan, 0, 'f', 0)
                           .arg(bag_->imuSamples).arg(bag_->fixes.size());
        for (const auto& key : in.unknownKeys) text += "\nUnknown setting: " + QString::fromStdString(key);
        bagInfo_->setText(text);
        showGps();
        if (!map_.cloud) scene_.frameAll();
        statusBar()->showMessage("Imported " + bag);
      });
}

void MainWindow::exportMapTo(const QString& path) {
  if (!map_.cloud) return;
  inBackground<bool>(
      "Exporting " + path + " …",
      [cloud = map_.cloud, p = path.toStdString()] {
        exportCloud(*cloud, p);
        return true;
      },
      [this, path](bool) { statusBar()->showMessage("Exported " + path); });
}

void MainWindow::exportTrajectoryTo(const QString& path) {
  inBackground<bool>(
      "Exporting " + path + " …", [map = map_, p = path.toStdString()] { return exportTrajectory(map, p), true; },
      [this, path](bool) { statusBar()->showMessage("Exported " + path); });
}

void MainWindow::exportLandmarksTo(const QString& path) {
  inBackground<bool>(
      "Exporting " + path + " …", [map = map_, p = path.toStdString()] { return writeLandmarks(map, p), true; },
      [this, path](bool) { statusBar()->showMessage("Exported " + path); });
}

void MainWindow::saveMapTo(const QString& folder) {
  inBackground<bool>(
      "Saving " + folder + " …", [map = map_, p = folder.toStdString()] { return saveMap(map, p), true; },
      [this, folder](bool) {
        unsaved_ = false;
        statusBar()->showMessage("Saved " + folder);
      });
}

void MainWindow::changeLandmarks(const std::function<void(std::vector<Landmark>&)>& change) {
  if (busy_) return;
  try {
    if (map_.sizes.empty()) throw std::runtime_error("process the bag again to use landmarks: this map does not record its scans");
    auto landmarks = map_.landmarks;
    change(landmarks);
    map_.landmarks = std::move(landmarks);
  } catch (const std::exception& e) {
    statusBar()->showMessage(e.what());
    emit failed(e.what());
    return;
  }
  errors_.clear();  // they described the previous landmarks
  unsaved_ = true;
  showLandmarks();
  updateControls();
  redraw();
  emit finished();
}

void MainWindow::addLandmark(std::size_t point, const QString& name, const std::optional<Eigen::Vector3d>& surveyed) {
  changeLandmarks([&](std::vector<Landmark>& all) {
    const std::string n = name.trimmed().toStdString();
    checkLandmarkName(n);
    const Sighting seen = sightingOf(map_, point);
    auto l = std::find_if(all.begin(), all.end(), [&](const Landmark& o) { return o.name == n; });
    if (l == all.end()) l = all.insert(l, {n, {}, {}});
    l->seen.push_back(seen);
    if (surveyed) l->surveyed = surveyed;
  });
}

void MainWindow::setSurveyed(int landmark, const std::optional<Eigen::Vector3d>& surveyed) {
  changeLandmarks([&](std::vector<Landmark>& all) { all.at(landmark).surveyed = surveyed; });
}

void MainWindow::removeLandmark(int landmark) {
  changeLandmarks([&](std::vector<Landmark>& all) {
    all.at(landmark);
    all.erase(all.begin() + landmark);
  });
}

void MainWindow::importLandmarksFrom(const QString& path) {
  changeLandmarks([&](std::vector<Landmark>& all) { addSurveyed(all, readLandmarks(path.toStdString())); });
}

void MainWindow::adjustMap() {
  Map input = original_;
  input.landmarks = map_.landmarks;
  inBackground<Adjustment>(
      "Adjusting …", [input = std::move(input)] { return adjust(input); },
      [this](Adjustment a) {
        map_ = std::move(a.map);
        errors_ = std::move(a.errors);
        adjusted_ = unsaved_ = true;
        showMap(title_ + " (adjusted)");
        statusBar()->showMessage(QString("Adjusted: the path moved by up to %1 m").arg(a.largestMove, 0, 'f', 2));
      });
}

void MainWindow::resetMap() {
  if (busy_ || !adjusted_) return;
  auto landmarks = std::move(map_.landmarks);
  map_ = original_;
  map_.landmarks = std::move(landmarks);
  errors_.clear();
  adjusted_ = false;
  showMap(title_);
  updateControls();
  redraw();
  statusBar()->showMessage("Showing the map as opened");
  emit finished();
}

void MainWindow::showMap(const QString& title) {
  scene_.setMap(map_.cloud);
  scene_.setLine(Layer::Path, map_.trajectory);
  showGps();
  showLandmarks();
  scene_.frameAll();
  mapInfo_->setText(QLocale(QLocale::English).toString(qulonglong(map_.cloud->size())) + " points\n" +
                    QString::number(map_.trajectory.size()) + " path positions\n" + title);
}

void MainWindow::showLandmarks() {
  std::vector<std::pair<std::string, Eigen::Vector3d>> marks;
  for (const auto& l : map_.landmarks)
    for (const auto& s : l.seen) marks.emplace_back(l.name, positionOf(map_, s));
  scene_.setLandmarks(marks);
  landmarks_->show(map_, errors_);
}

void MainWindow::clicked(int x, int y) {
  if (busy_ || !landmarks_->placing()) return;
  // Mouse positions are in device pixels, as is the picture.
  const auto point = scene_.pick(x, y);
  if (!point) {
    statusBar()->showMessage("No map point there: click directly on a point, or zoom in");
    return;
  }
  const auto entry = askLandmark(this, map_.landmarks, nullptr);
  if (!entry) return;
  addLandmark(*point, entry->name, entry->surveyed);
}

void MainWindow::editLandmark(int landmark) {
  if (const auto entry = askLandmark(this, map_.landmarks, &map_.landmarks.at(landmark))) setSurveyed(landmark, entry->surveyed);
}

bool MainWindow::mayDiscard() {
  if (!unsaved_) return true;
  return QMessageBox::question(this, "Unsaved changes",
                               "The landmarks or adjustment have not been saved to a map folder. Discard them?",
                               QMessageBox::Discard | QMessageBox::Cancel, QMessageBox::Cancel) == QMessageBox::Discard;
}

void MainWindow::closeEvent(QCloseEvent* event) { event->setAccepted(mayDiscard()); }

void MainWindow::redraw() {
  // QWidget::update() would only repaint the previous image.
  if (view_->isVisible()) scene_.window()->Render();
}

void MainWindow::showGps() {
  std::vector<TrajectoryPoint> track;
  if (bag_) track = toLocalTrack(bag_->fixes);
  // Over a map, GPS only means something once it is lined up with the path.
  if (map_.cloud) track = fitTrack(track, map_.trajectory);
  scene_.setLine(Layer::Gps, track);
}

void MainWindow::setBusy(const QString& what) {
  busy_ = !what.isEmpty();
  progress_->setVisible(busy_);
  if (busy_) statusBar()->showMessage(what);
  updateControls();
}

void MainWindow::updateControls() {
  for (auto* a : {import_, openFolder_, openFile_}) a->setEnabled(!busy_);
  export_->setEnabled(!busy_ && map_.cloud);
  run_->setEnabled(false);
  const bool recorded = !map_.sizes.empty();
  save_->setEnabled(!busy_ && map_.cloud);
  exportTrajectory_->setEnabled(!busy_ && !map_.trajectory.empty());
  exportLandmarks_->setEnabled(!busy_ && !map_.landmarks.empty());
  landmarks_->setState(!busy_ && recorded, !map_.landmarks.empty(), adjusted_,
                       map_.cloud && !recorded ? "This map does not record which scan each point came from. "
                                                 "Process the bag again to use landmarks."
                                               : "");
  for (int i = 0; i < kLayers; ++i) layers_[i]->setEnabled(scene_.pointCount(static_cast<Layer>(i)) > 0);
}

void MainWindow::chooseMapFolder() {
  if (!mayDiscard()) return;
  const auto path = QFileDialog::getExistingDirectory(this, "Open map folder");
  if (!path.isEmpty()) openMapAt(path);
}

void MainWindow::chooseMapFile() {
  if (!mayDiscard()) return;
  const auto path = QFileDialog::getOpenFileName(this, "Open map file", {}, "Point clouds (*.pcd *.ply)");
  if (!path.isEmpty()) openMapAt(path);
}

void MainWindow::chooseBag() {
  const auto bag = QFileDialog::getOpenFileName(this, "Import bag: choose the recording", {}, "ROS 2 bags (*.mcap)");
  if (bag.isEmpty()) return;
  const auto config = QFileDialog::getOpenFileName(this, "Import bag: choose its settings file", {}, "Settings (*.yaml *.yml)");
  if (!config.isEmpty()) importBagAt(bag, config);
}

void MainWindow::chooseExport() {
  QFileDialog dialog(this, "Export map", "map.ply", "PLY (*.ply);;PCD (*.pcd)");
  dialog.setAcceptMode(QFileDialog::AcceptSave);
  dialog.setDefaultSuffix("ply");
  connect(&dialog, &QFileDialog::filterSelected, &dialog,
          [&](const QString& filter) { dialog.setDefaultSuffix(filter.startsWith("PCD") ? "pcd" : "ply"); });
  if (dialog.exec() == QDialog::Accepted) exportMapTo(dialog.selectedFiles().first());
}

namespace {

QString askCsv(QWidget* parent, const QString& title, const QString& name) {
  QFileDialog dialog(parent, title, name, "CSV (*.csv)");
  dialog.setAcceptMode(QFileDialog::AcceptSave);
  dialog.setDefaultSuffix("csv");
  return dialog.exec() == QDialog::Accepted ? dialog.selectedFiles().first() : QString();
}

}  // namespace

void MainWindow::chooseTrajectoryExport() {
  const auto path = askCsv(this, "Export trajectory", "trajectory.csv");
  if (!path.isEmpty()) exportTrajectoryTo(path);
}

void MainWindow::chooseLandmarkExport() {
  const auto path = askCsv(this, "Export landmarks", "landmarks.csv");
  if (!path.isEmpty()) exportLandmarksTo(path);
}

void MainWindow::chooseLandmarkImport() {
  const auto path = QFileDialog::getOpenFileName(this, "Import surveyed coordinates (name,x,y,z)", {}, "CSV (*.csv *.txt)");
  if (!path.isEmpty()) importLandmarksFrom(path);
}

void MainWindow::chooseSave() {
  const auto path = QFileDialog::getExistingDirectory(this, "Save map: choose or create an empty folder");
  if (!path.isEmpty()) saveMapTo(path);
}

}  // namespace lio_sam_offline
