#include "main_window.hpp"

#include <QVTKOpenGLNativeWidget.h>

#include <QAction>
#include <QActionGroup>
#include <QCheckBox>
#include <QCloseEvent>
#include <QComboBox>
#include <QDockWidget>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFutureWatcher>
#include <QInputDialog>
#include <QKeyEvent>
#include <QLabel>
#include <QLocale>
#include <QMenu>
#include <QMessageBox>
#include <QProgressBar>
#include <QSpinBox>
#include <QStatusBar>
#include <QTimer>
#include <QToolBar>
#include <QToolButton>
#include <QVBoxLayout>
#include <QtConcurrent>
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <set>

#include "landmark_panel.hpp"
#include "lio_sam_offline/bag_reader.hpp"
#include "lio_sam_offline/gnss.hpp"
#include "lio_sam_offline/mapper.hpp"
#include "path_panel.hpp"
#include "sensors.hpp"
#include "settings_dialog.hpp"

namespace lio_sam_offline {

// The mapping thread writes here and the window reads it on a timer. Neither needs the other to exist.
struct MainWindow::Run {
  using Clock = std::chrono::steady_clock;
  const Clock::time_point begin = Clock::now();
  std::atomic<bool> stop{false};
  std::atomic<std::size_t> read{0}, total{0}, loops{0};
  std::atomic<std::int64_t> stampNs{0};
  std::mutex mutex;  // for the preview
  MapCloud::Ptr cloud;
  std::vector<TrajectoryPoint> path;

  bool update(const RunProgress& p) {
    read = p.scansRead;
    total = p.scansTotal;
    stampNs = p.stampNs;
    const auto now = Clock::now();
    if (now >= nextPreview_ && !p.mapper.keyframes().empty()) {
      auto preview = previewCloud(p.mapper, 1000000);
      std::vector<TrajectoryPoint> track;
      for (const auto& k : p.mapper.keyframes()) track.push_back({double(k.stampNs) * 1e-9, {k.pose.x, k.pose.y, k.pose.z}});
      {
        const std::lock_guard<std::mutex> lock(mutex);
        cloud = std::move(preview);
        path = std::move(track);
      }
      const auto cost = Clock::now() - now;
      nextPreview_ = Clock::now() + std::max<Clock::duration>(std::chrono::seconds(1), 20 * cost);  // at most 5% of the time
    }
    return !stop;
  }

 private:
  Clock::time_point nextPreview_ = begin;
};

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
  run_ = action("run", "Run", &MainWindow::runOrStop);
  run_->setToolTip("Build the map from the imported bag");
  poll_ = new QTimer(this);
  poll_->setInterval(100);
  connect(poll_, &QTimer::timeout, this, &MainWindow::showProgress);
  openFolder_ = action("openFolder", "Map folder…", &MainWindow::chooseMapFolder);
  openFile_ = action("openFile", "PCD or PLY file…", &MainWindow::chooseMapFile);
  save_ = action("saveMap", "Save map folder…", &MainWindow::chooseSave);
  export_ = action("export", "Map…", &MainWindow::chooseExport);
  exportTrajectory_ = action("exportTrajectory", "Trajectory…", &MainWindow::chooseTrajectoryExport);
  exportLandmarks_ = action("exportLandmarks", "Landmarks…", &MainWindow::chooseLandmarkExport);

  settings_ = action("settings", "Settings…", &MainWindow::chooseSettings);
  settings_->setToolTip("Change how the next Run builds the map");
  undoAction_ = action("undo", "Undo", &MainWindow::undo);
  undoAction_->setShortcut(QKeySequence::Undo);
  view2d_ = action("view2d", "2D", nullptr);
  view2d_->setToolTip("From straight above. Editing changes only x, y and heading, never height or tilt.");
  view3d_ = action("view3d", "3D", nullptr);
  view3d_->setToolTip("Free view. Editing can change everything.");
  auto* views = new QActionGroup(this);
  for (auto* a : {view2d_, view3d_}) {
    a->setCheckable(true);
    views->addAction(a);
  }
  view3d_->setChecked(true);
  connect(views, &QActionGroup::triggered, this, [this](QAction* a) {
    choseView_ = true;
    setFlat(a == view2d_);
  });

  auto* bar = addToolBar("Main");
  bar->setMovable(false);
  bar->addAction(import_);
  bar->addAction(settings_);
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
  bar->addSeparator();
  bar->addAction(undoAction_);
  bar->addSeparator();
  bar->addAction(view2d_);
  bar->addAction(view3d_);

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
  heading("Height slice (2D)");
  slice_ = new QCheckBox("Show only heights");
  slice_->setObjectName("slice");
  slice_->setToolTip("Hides roofs and trees, or the ground. Heights are measured from the path nearby.");
  column->addWidget(slice_);
  auto* range = new QHBoxLayout;
  const auto height = [&](const char* name, double value) {
    auto* box = new QDoubleSpinBox;
    box->setObjectName(name);
    box->setRange(-1000, 10000);
    box->setDecimals(1);
    box->setSingleStep(0.5);
    box->setSuffix(" m");
    box->setValue(value);
    range->addWidget(box);
    connect(box, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, &MainWindow::showSlice);
    return box;
  };
  sliceFrom_ = height("sliceFrom", -3);
  range->addWidget(new QLabel("to"));
  sliceTo_ = height("sliceTo", 1);
  column->addLayout(range);
  connect(slice_, &QCheckBox::toggled, this, &MainWindow::showSlice);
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
  connect(landmarks_, &LandmarkPanel::placingToggled, this, [this](bool on) {
    if (on) path_->stopSelecting(), useFlatOnce();
  });
  connect(landmarks_, &LandmarkPanel::placeRequested, this, [this](int keyframe) {
    if (std::size_t(keyframe) >= map_.trajectory.size()) return;
    scene_.lookAt(map_.trajectory[keyframe].position);
    redraw();
  });

  path_ = new PathPanel;
  auto* below = new QDockWidget("Edit path");
  below->setFeatures(QDockWidget::NoDockWidgetFeatures);
  below->setWidget(path_);
  addDockWidget(Qt::RightDockWidgetArea, below);
  connect(path_, &PathPanel::selectingToggled, this, [this](bool on) {
    firstEnd_.reset();
    if (!on) return updateControls();
    landmarks_->stopPlacing();
    useFlatOnce();
    clearSelection();
    statusBar()->showMessage("Click the path at one end of the stretch");
  });
  connect(path_, &PathPanel::clearRequested, this, &MainWindow::clearSelection);
  connect(path_, &PathPanel::moveRequested, this, [this] { editPath(path_->change(), path_->fade()); });
  connect(path_, &PathPanel::deleteRequested, this, &MainWindow::deleteSelected);
  scene_.onDrag([this](const PathChange& c, bool done) { dragging(c, done); });
  // Leave VTK's event handling before opening a dialog.
  scene_.onClick([this](int x, int y) { QMetaObject::invokeMethod(this, [=] { clicked(x, y); }, Qt::QueuedConnection); });

  time_ = new QLabel;
  time_->setObjectName("time");
  time_->setToolTip("Recording time: of the scan being mapped, or of the path position last clicked");
  time_->setTextInteractionFlags(Qt::TextSelectableByMouse);
  statusBar()->addPermanentWidget(time_);
  progress_ = new QProgressBar;
  progress_->setMaximumWidth(200);
  statusBar()->addPermanentWidget(progress_);
  setBusy({});
  statusBar()->showMessage("Open a map or import a bag to begin");
}

MainWindow::~MainWindow() {
  if (run_state_) run_state_->stop = true;
}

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
    const bool ran = run_state_ != nullptr;
    if (ran) {
      showProgress();
      poll_->stop();
      run_state_.reset();
    }
    setBusy({});
    if (!r->value) {
      if (ran) {  // the growing map replaced what was on screen
        map_.cloud ? showMap(true) : scene_.setMap(MapCloud::Ptr(new MapCloud));
        if (!map_.cloud) scene_.setLine(Layer::Path, {}), showGps();
        updateControls();
        redraw();
      }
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
        setMap(std::move(map), QFileInfo(path).fileName(), false);
        statusBar()->showMessage("Opened " + path);
      });
}

void MainWindow::importBagAt(const QString& bag, const QString& config) {
  importWith(bag, [c = config.toStdString()] { return loadConfig(c); }, "Imported " + bag);
}

void MainWindow::importBagFrom(const QString& bag, const QString& model) {
  const auto settings = [b = bag.toStdString(), m = model.toStdString()] {
    Config c = presetConfig(m);
    findTopics(b, c);
    return c;
  };
  importWith(bag, settings, "Imported " + bag + ". Check the IMU's mounting in Settings before Run.");
}

void MainWindow::importWith(const QString& bag, std::function<Config()> settings, const QString& message) {
  struct Imported {
    Config config;
    BagSummary summary;
    std::vector<std::string> unknownKeys;
  };
  inBackground<Imported>(
      "Reading " + bag + " …",
      [b = bag.toStdString(), settings] {
        const Config c = settings();
        return Imported{c, summarizeBag(b, c), c.unknownKeys};
      },
      [this, bag, message](Imported in) {
        if (bag != bagPath_ || !bag_) imported_ = in.config;
        bag_ = std::move(in.summary);
        bagPath_ = bag;
        config_ = std::move(in.config);
        QString text = QString("%1\n%2 lidar scans, %3 s\n%4 IMU samples\n%5 GPS fixes")
                           .arg(QFileInfo(bag).fileName())
                           .arg(bag_->scans)
                           .arg(bag_->lidarSpan, 0, 'f', 0)
                           .arg(bag_->imuSamples)
                           .arg(bag_->fixes.size());
        for (const auto& key : in.unknownKeys) text += "\nUnknown setting: " + QString::fromStdString(key);
        bagInfo_->setText(text);
        showGps();
        if (!map_.cloud) scene_.frameAll();
        statusBar()->showMessage(message);
      });
}

void MainWindow::setConfig(const Config& config) {
  if (busy_ || !bag_) return;
  try {
    checkConfig(config);
  } catch (const std::exception& e) {
    statusBar()->showMessage(e.what());
    emit failed(e.what());
    return;
  }
  const QString message = "Settings changed: Run uses them. Save them in Settings to use them again.";
  if (config.pointCloudTopic != config_.pointCloudTopic || config.imuTopic != config_.imuTopic || config.sensor != config_.sensor)
    return importWith(bagPath_, [config] { return config; }, message);
  config_ = config;
  statusBar()->showMessage(message);
  emit finished();
}

void MainWindow::chooseSettings() {
  SettingsDialog dialog(config_, imported_, this);
  if (dialog.exec() == QDialog::Accepted) setConfig(dialog.config());
}

void MainWindow::setMap(Map map, const QString& title, bool unsaved) {
  original_ = base_ = map_ = std::move(map);
  errors_.clear();
  doubt_.reset();
  undo_.clear();
  selection_.reset();
  adjusted_ = edited_ = choseView_ = false;
  path_->stopSelecting();
  unsaved_ = unsaved;
  landmarks_->stopPlacing();
  title_ = title;
  map_.trajectory.empty() ? time_->clear() : showTime(map_.trajectory.front());
  showMap(true);
}

void MainWindow::runOrStop() {
  if (run_state_)
    stopMapping();
  else if (mayDiscard())
    runMapping();
}

void MainWindow::runMapping() {
  if (busy_ || !bag_) return;
  auto state = run_state_ = std::make_shared<Run>();
  poll_->start();
  const QString name = QFileInfo(bagPath_).completeBaseName();
  inBackground<Map>(
      "Mapping " + bagPath_ + " …",
      [state, bag = bagPath_.toStdString(), config = config_] {
        Mapper mapper(config);
        mapBag(bag, config, mapper, [&](const RunProgress& p) { return state->update(p); });
        state->loops = mapper.loops().size();
        return toMap(mapper);
      },
      [this, state, name](Map map) {
        const bool stopped = state->stop;
        setMap(std::move(map), name + (stopped ? " (stopped early)" : ""), true);
        const double seconds = std::chrono::duration<double>(Run::Clock::now() - state->begin).count();
        statusBar()->showMessage(QString("%1 after %2 s, %3 loops closed. Use Save map folder to keep the map.")
                                     .arg(stopped ? "Stopped" : "Finished")
                                     .arg(seconds, 0, 'f', 0)
                                     .arg(state->loops.load()));
      });
}

void MainWindow::stopMapping() {
  if (!run_state_) return;
  run_state_->stop = true;
  statusBar()->showMessage("Stopping …");
}

void MainWindow::showProgress() {
  const int read = int(run_state_->read), total = int(run_state_->total);
  if (read == 0) return;
  showTime({0, {}, {}, run_state_->stampNs});
  if (total > 0) progress_->setRange(0, total);
  progress_->setValue(read);
  if (!run_state_->stop) {
    const double seconds = std::chrono::duration<double>(Run::Clock::now() - run_state_->begin).count();
    QString text = QString("Mapping: %1 scans").arg(read);
    if (total > 0) text = QString("Mapping: %1 of %2 scans").arg(read).arg(total);
    if (total > 0 && seconds > 5) text += QString(", about %1 min left").arg(std::ceil(seconds / read * (total - read) / 60));
    statusBar()->showMessage(text);
  }
  MapCloud::Ptr cloud;
  std::vector<TrajectoryPoint> path;
  {
    const std::lock_guard<std::mutex> lock(run_state_->mutex);
    cloud = std::move(run_state_->cloud);
    run_state_->cloud.reset();
    path = std::move(run_state_->path);
  }
  if (cloud) {
    scene_.setMap(cloud);
    scene_.setLine(Layer::Path, path);
    scene_.setLine(Layer::Gps, {});
    scene_.setLandmarks({});
    scene_.setSelection({});
    if (!scene_.viewTouched()) scene_.frameAll();
    updateControls();
    redraw();
  }
  emit progressed(read, total);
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
    if (map_.sizes.empty())
      throw std::runtime_error("process the bag again to use landmarks: this map does not record its scans");
    auto landmarks = map_.landmarks;
    change(landmarks);
    remember();
    map_.landmarks = std::move(landmarks);
  } catch (const std::exception& e) {
    statusBar()->showMessage(e.what());
    emit failed(e.what());
    return;
  }
  errors_.clear();  // they described the previous landmarks
  doubt_.reset();
  unsaved_ = true;
  showLandmarks();
  updateControls();
  redraw();
  emit finished();
}

void MainWindow::addLandmark(std::size_t point, const QString& name, const std::optional<Eigen::Vector3d>& surveyed,
                             bool hasHeight) {
  changeLandmarks([&](std::vector<Landmark>& all) {
    const std::string n = name.trimmed().toStdString();
    checkLandmarkName(n);
    const Sighting seen = sightingOf(map_, point);
    auto l = std::find_if(all.begin(), all.end(), [&](const Landmark& o) { return o.name == n; });
    if (l == all.end()) l = all.insert(l, {n, {}, {}});
    l->seen.push_back(seen);
    if (surveyed) l->surveyed = surveyed, l->hasHeight = hasHeight;
  });
}

void MainWindow::setSurveyed(int landmark, const std::optional<Eigen::Vector3d>& surveyed, bool hasHeight) {
  changeLandmarks([&](std::vector<Landmark>& all) {
    all.at(landmark).surveyed = surveyed;
    all.at(landmark).hasHeight = hasHeight;
  });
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
  Map input = base_;
  input.landmarks = map_.landmarks;
  using Result = std::pair<Adjustment, std::optional<Doubt>>;
  inBackground<Result>(
      "Adjusting …", [input = std::move(input)] { return Result{adjust(input), doubtfulPoint(input)}; },
      [this](Result r) {
        remember();
        Adjustment& a = r.first;
        doubt_ = std::move(r.second);
        map_ = std::move(a.map);
        errors_ = std::move(a.errors);
        adjusted_ = unsaved_ = true;
        showMap(true);
        statusBar()->showMessage(QString("Adjusted: the path moved by up to %1 m").arg(a.largestMove, 0, 'f', 2));
      });
}

void MainWindow::resetMap() {
  if (busy_ || !(adjusted_ || edited_)) return;
  remember();
  auto landmarks = map_.landmarks;
  // Deleting keyframes renumbered the rest, but each still has its own time.
  const auto& was = original_.trajectory;
  for (auto& l : landmarks)
    for (auto& s : l.seen) {
      const double time = map_.trajectory.at(s.keyframe).time;
      const auto same = std::find_if(was.begin(), was.end(), [&](const TrajectoryPoint& p) { return p.time == time; });
      if (same != was.end()) s.keyframe = std::size_t(same - was.begin());
    }
  map_ = original_;
  map_.landmarks = std::move(landmarks);
  base_ = map_;
  errors_.clear();
  doubt_.reset();
  adjusted_ = edited_ = false;
  selection_.reset();
  showMap(true);
  updateControls();
  redraw();
  statusBar()->showMessage("Showing the map as opened");
  emit finished();
}

void MainWindow::remember() {
  constexpr std::size_t kMostSteps = 10, kMostBytes = std::size_t{2} << 30;
  undo_.push_back({map_, base_, errors_, doubt_, adjusted_, edited_});
  const auto bytes = [&] {
    std::set<const MapCloud*> clouds;
    for (const auto& s : undo_) clouds.insert({s.map.cloud.get(), s.base.cloud.get()});
    std::size_t points = 0;
    for (const auto* c : clouds) points += c->size();
    return points * sizeof(MapCloud::PointType);
  };
  while (undo_.size() > kMostSteps || (undo_.size() > 1 && bytes() > kMostBytes)) undo_.erase(undo_.begin());
}

void MainWindow::undo() {
  if (busy_ || undo_.empty()) return;
  State s = std::move(undo_.back());
  undo_.pop_back();
  const bool moved = s.map.cloud != map_.cloud, elsewhere = s.map.origin != map_.origin;
  if (s.map.trajectory.size() != map_.trajectory.size()) selection_.reset();
  map_ = std::move(s.map);
  base_ = std::move(s.base);
  errors_ = std::move(s.errors);
  doubt_ = std::move(s.doubt);
  adjusted_ = s.adjusted;
  edited_ = s.edited;
  unsaved_ = true;
  moved ? showMap(elsewhere) : showLandmarks();
  updateControls();
  redraw();
  statusBar()->showMessage("Undone");
  emit finished();
}

void MainWindow::setFlat(bool flat) {
  (flat ? view2d_ : view3d_)->setChecked(true);
  scene_.setFlat(flat);
  showSlice();
  showSelection();
  updateControls();
  redraw();
}

namespace {

QString seconds(std::int64_t ns) {  // every digit, which a double could not hold
  return QString("%1.%2").arg(ns / 1000000000).arg(ns % 1000000000, 9, 10, QChar('0'));
}
// Older maps kept only a rounded time.
std::int64_t nanoseconds(const TrajectoryPoint& p) { return p.timeNs != 0 ? p.timeNs : std::llround(p.time * 1e9); }

}  // namespace

void MainWindow::showTime(const TrajectoryPoint& at) {
  const std::int64_t ns = nanoseconds(at);
  time_->setText(QString("Time %1%2 s  =  %3 ns").arg(at.timeNs != 0 ? "" : "≈ ", seconds(ns)).arg(ns));
}

// Editing starts in 2D, but only until the user picks a view.
void MainWindow::useFlatOnce() {
  if (choseView_ || busy_) return;
  choseView_ = true;
  setFlat(true);
}

void MainWindow::showSlice() {
  const bool on = scene_.isFlat() && slice_->isChecked();
  if (on)
    scene_.setSlice(std::pair{float(sliceFrom_->value()), float(sliceTo_->value())});
  else
    scene_.setSlice({});
  redraw();
}

void MainWindow::selectStretch(std::size_t a, std::size_t b) {
  if (busy_ || std::max(a, b) >= map_.trajectory.size() || map_.sizes.empty()) return;
  selection_ = Stretch{a, b};
  path_->showChange({});
  showSelection();
  updateControls();
  redraw();
}

void MainWindow::clearSelection() {
  selection_.reset();
  path_->showChange({});
  showSelection();
  updateControls();
  redraw();
}

void MainWindow::showSelection() {
  std::vector<TrajectoryPoint> part;
  if (selection_)
    part.assign(map_.trajectory.begin() + long(selection_->first()), map_.trajectory.begin() + long(selection_->last()) + 1);
  scene_.setSelection(part);
  if (selection_ && !busy_)
    scene_.setHandles(middleOf(map_, *selection_));
  else
    scene_.setHandles({});
}

void MainWindow::dragging(const PathChange& change, bool done) {
  if (!selection_ || busy_) return;
  path_->showChange(change);
  if (done) return editPath(change, path_->fade());
  // The points follow once the handle is let go: moving millions at every step would stutter.
  const auto path = movedPath(map_, *selection_, change, path_->fade());
  scene_.setLine(Layer::Path, path);
  scene_.setSelection({path.begin() + long(selection_->first()), path.begin() + long(selection_->last()) + 1});
  redraw();
}

void MainWindow::changePath(const QString& what, std::function<Map()> work, const QString& done,
                            std::optional<Stretch> selected) {
  inBackground<Map>(what, std::move(work), [this, done, selected](Map map) {
    remember();
    base_ = map_ = std::move(map);
    errors_.clear();
    doubt_.reset();
    adjusted_ = false;
    edited_ = unsaved_ = true;
    selection_ = selected;
    path_->showChange({});
    showMap(false);
    statusBar()->showMessage(done);
  });
}

void MainWindow::editPath(const PathChange& change, double fade) {
  if (busy_ || !selection_) return;
  const PathChange c = scene_.isFlat() ? change.flat() : change;
  if (c.shift.isZero() && c.turn.isZero()) {
    scene_.setLine(Layer::Path, map_.trajectory);
    showSelection();
    redraw();
    return;
  }
  changePath(
      "Moving the stretch …", [map = map_, s = *selection_, c, fade] { return moveStretch(map, s, c, fade); },
      "Moved. Undo goes back.", selection_);
}

void MainWindow::deleteSelected() {
  if (busy_ || !selection_) return;
  changePath("Deleting the stretch …", [map = map_, s = *selection_] { return deleteStretch(map, s); },
             "Deleted. Undo brings it back.", {});
}

void MainWindow::keyPressEvent(QKeyEvent* event) {
  if (event->key() != Qt::Key_Escape) return QMainWindow::keyPressEvent(event);
  landmarks_->stopPlacing();
  path_->stopSelecting();
}

void MainWindow::showMap(bool frame) {
  scene_.setMap(map_.cloud, heightsAbovePath(map_));
  scene_.setLine(Layer::Path, map_.trajectory);
  showGps();
  showLandmarks();
  showSelection();
  if (frame) scene_.frameAll();
  const QString title = title_ + (edited_ ? " (path edited)" : "") + (adjusted_ ? " (adjusted)" : "");
  mapInfo_->setText(QLocale(QLocale::English).toString(qulonglong(map_.cloud->size())) + " points\n" +
                    QString::number(map_.trajectory.size()) + " path positions\n" + title);
}

void MainWindow::showLandmarks() {
  std::vector<std::pair<std::string, Eigen::Vector3d>> marks;
  for (const auto& l : map_.landmarks)
    for (const auto& s : l.seen) marks.emplace_back(l.name, positionOf(map_, s));
  scene_.setLandmarks(marks);
  landmarks_->show(map_, errors_);
  auto advice = coverageAdvice(map_);
  if (doubt_)
    advice.insert(advice.begin(),
                  {QString("Check %1: the other points put it %2 m from its surveyed position, where about %3 m is normal.")
                       .arg(QString::fromStdString(doubt_->name))
                       .arg(doubt_->distance, 0, 'f', 2)
                       .arg(doubt_->expected, 0, 'f', 2)
                       .toStdString(),
                   {}});
  if (doubt_)
    for (const auto& l : map_.landmarks)
      if (l.name == doubt_->name && !l.seen.empty()) advice.front().keyframe = l.seen[0].keyframe;
  landmarks_->showAdvice(advice);
}

void MainWindow::clicked(int x, int y) {
  if (busy_) return;
  if (path_->selecting()) {
    const auto at = scene_.pickPath(x, y);
    if (!at) {
      statusBar()->showMessage("The path is not there: click on its line, or zoom in");
    } else if (!firstEnd_) {
      firstEnd_ = at;
      scene_.setSelection({map_.trajectory[*at]});
      statusBar()->showMessage("Now click the other end");
    } else {
      const auto from = *firstEnd_;
      path_->stopSelecting();
      selectStretch(from, *at);
      statusBar()->showMessage("Drag the handles, or type amounts and press Move");
    }
    return;
  }
  if (!landmarks_->placing()) {
    if (const auto at = scene_.pickPath(x, y)) {
      showTime(map_.trajectory[*at]);
      statusBar()->showMessage(QString("Path position %1").arg(*at));
    }
    return;
  }
  // Mouse positions are in device pixels, as is the picture.
  const auto point = scene_.pick(x, y);
  if (!point) {
    statusBar()->showMessage("No map point there: click directly on a point, or zoom in");
    return;
  }
  const auto entry = askLandmark(this, map_.landmarks, nullptr);
  if (!entry) return;
  addLandmark(*point, entry->name, entry->surveyed, entry->hasHeight);
}

void MainWindow::editLandmark(int landmark) {
  if (const auto entry = askLandmark(this, map_.landmarks, &map_.landmarks.at(landmark)))
    setSurveyed(landmark, entry->surveyed, entry->hasHeight);
}

bool MainWindow::mayDiscard() {
  if (!unsaved_ && !run_state_) return true;
  return QMessageBox::question(this, run_state_ ? "Mapping is running" : "Unsaved changes",
                               run_state_ ? "Stop mapping and discard the result?"
                                          : "The map or its landmarks have not been saved to a map folder. Discard them?",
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
  progress_->setRange(0, 0);  // moving bar, until there is progress to show
  progress_->setVisible(busy_);
  if (busy_) statusBar()->showMessage(what);
  updateControls();
}

void MainWindow::updateControls() {
  for (auto* a : {import_, openFolder_, openFile_}) a->setEnabled(!busy_);
  export_->setEnabled(!busy_ && map_.cloud);
  run_->setEnabled(run_state_ || (!busy_ && bag_));
  run_->setText(run_state_ ? "Stop" : "Run");
  settings_->setEnabled(!busy_ && bag_);
  undoAction_->setEnabled(!busy_ && !undo_.empty());
  for (auto* w : std::initializer_list<QWidget*>{slice_, sliceFrom_, sliceTo_}) w->setEnabled(scene_.isFlat());
  const bool recorded = !map_.sizes.empty();
  QString stretch = "Select a stretch of the path to move, turn or delete it.";
  if (map_.cloud && !recorded) stretch = "This map does not record its scans. Process the bag again to edit its path.";
  if (selection_) {
    double length = 0;
    for (std::size_t k = selection_->first(); k < selection_->last(); ++k)
      length += (map_.trajectory[k + 1].position - map_.trajectory[k].position).norm();
    stretch =
        QString("Positions %1 to %2, %3 m of path. ").arg(selection_->first()).arg(selection_->last()).arg(length, 0, 'f', 1) +
        (scene_.isFlat() ? "2D: height and tilt stay as they are." : "3D: everything can change.") +
        QString("\nFrom %1 ns\nto %2 ns")
            .arg(nanoseconds(map_.trajectory[selection_->first()]))
            .arg(nanoseconds(map_.trajectory[selection_->last()]));
  }
  path_->setState(!busy_ && recorded, selection_.has_value(), scene_.isFlat(), stretch);
  if (busy_) scene_.setHandles({});
  if (!busy_ && selection_) scene_.setHandles(middleOf(map_, *selection_));
  save_->setEnabled(!busy_ && map_.cloud);
  exportTrajectory_->setEnabled(!busy_ && !map_.trajectory.empty());
  exportLandmarks_->setEnabled(!busy_ && !map_.landmarks.empty());
  landmarks_->setState(!busy_ && recorded, !map_.landmarks.empty(), adjusted_ || edited_,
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
  QStringList models;
  for (const auto& p : sensorPresets()) models << QString::fromStdString(p.label);
  models << "Other: use a settings file…";
  bool ok = false;
  const auto label = QInputDialog::getItem(this, "Import bag", "Which lidar recorded it?", models, 0, false, &ok);
  if (!ok) return;
  for (const auto& p : sensorPresets())
    if (label == QString::fromStdString(p.label)) return importBagFrom(bag, QString::fromStdString(p.name));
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
  const auto path =
      QFileDialog::getOpenFileName(this, "Import surveyed coordinates (name,x,y,z or name,x,y)", {}, "CSV (*.csv *.txt)");
  if (!path.isEmpty()) importLandmarksFrom(path);
}

void MainWindow::chooseSave() {
  const auto path = QFileDialog::getExistingDirectory(this, "Save map: choose or create an empty folder");
  if (!path.isEmpty()) saveMapTo(path);
}

}  // namespace lio_sam_offline
