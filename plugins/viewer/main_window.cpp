#include "color_themes.hpp"
#include "las_read.hpp"
#include "localize_las_dialog.hpp"
#include "main_window.hpp"
#include "map_unit.hpp"
#include "clean.hpp"
#include "ros_topics.hpp"
#include "report_config.hpp"
#include "submittal.hpp"
#include "measure_overlay.hpp"
#include "measure_panel.hpp"
#include "shift_overlay.hpp"
#include "shift_panel.hpp"
#include "snap_marker.hpp"
#include "export_dialog.hpp"
#include "georeference_dialog.hpp"

#include <QVTKOpenGLNativeWidget.h>

#include <QAction>
#include <QActionGroup>
#include <QTableWidget>
#include <QHeaderView>
#include <QTextBrowser>
#include <QTabWidget>
#include <QButtonGroup>
#include <QCheckBox>
#include <QCloseEvent>
#include <QDir>
#include <QEventLoop>
#include <QComboBox>
#include <QDesktopServices>
#include <QDialogButtonBox>
#include <QDockWidget>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QFrame>
#include <QFutureWatcher>
#include <QGuiApplication>
#include <QInputDialog>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QLocale>
#include <QMenuBar>
#include <QMessageBox>
#include <QProgressBar>
#include <QScreen>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSlider>
#include <QSpinBox>
#include <QStandardPaths>
#include <QStandardItemModel>
#include <QStatusBar>
#include <QTimer>
#include <QToolButton>
#include <QUrl>
#include <QVBoxLayout>
#include <QtConcurrent>
#include <atomic>
#include <chrono>
#include <future>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <set>

#include "area_tool.hpp"
#include "edges.hpp"
#include "audit_window.hpp"
#include "landmark_panel.hpp"
#include "lio_sam_offline/bag_reader.hpp"
#include "coordinates.hpp"
#include "lio_sam_offline/gnss.hpp"
#include "lio_sam_offline/las.hpp"
#include "lio_sam_offline/mapper.hpp"
#include "path_panel.hpp"
#include "control_lines.hpp"
#include "record_dialog.hpp"
#include "point_errors.hpp"
#include "node_panel.hpp"
#include "scroll_panel.hpp"
#include "seal_dialog.hpp"
#include "mounting.hpp"
#include "my_sensors.hpp"
#include "sensors.hpp"
#include "rebuild_dialog.hpp"
#include "settings_dialog.hpp"
#include "profile.hpp"
#include "track_file.hpp"
#include "trajectory_panel.hpp"

namespace lio_sam_offline {

// The mapping thread writes here and the window reads it on a timer. Neither needs the other to exist.
struct MainWindow::Run {
  using Clock = std::chrono::steady_clock;
  explicit Run(QString name = "Mapping") : what(std::move(name)) {}
  const Clock::time_point begin = Clock::now();
  const QString what;  // for the messages
  std::atomic<bool> stop{false};
  std::atomic<std::size_t> read{0}, total{0}, loops{0};
  std::atomic<std::int64_t> stampNs{0};
  ForcedClosure forced;  // read once the run has ended
  std::string topics;    // ROSTOPICS.md of the recording and settings, read once the map is made
  std::mutex mutex;      // for the preview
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
  setWindowTitle("LIO-SAM Offline Viewer " LIO_SAM_VERSION);
  // As large as is useful, but never larger than the screen has room for, with some left for the title bar.
  const QSize room = QGuiApplication::primaryScreen() ? QGuiApplication::primaryScreen()->availableSize() : QSize(1200, 800);
  resize(QSize(1600, 1000).boundedTo(room - QSize(40, 80)));

  connect(this, &MainWindow::failed, this, &MainWindow::logFailure);  // before anyone else hears of it
  view_ = new QVTKOpenGLNativeWidget(this);
  view_->setRenderWindow(scene_.window());
  scene_.attach(view_->interactor());
  setCentralWidget(view_);

  viewBar_ = new QFrame(view_);
  viewBar_->setObjectName("viewBar");
  viewBar_->setStyleSheet(
      "#viewBar{background:rgba(30,33,38,215);border:1px solid #555;border-radius:6px}"
      "QToolButton{color:#ddd;background:transparent;border:0;border-radius:4px;padding:5px 14px}"
      "QToolButton:hover{background:#444a54}QToolButton:checked{color:white;background:#2f6fb5}");
  auto* row = new QHBoxLayout(viewBar_);
  row->setContentsMargins(3, 3, 3, 3);
  row->setSpacing(2);
  auto* one = new QButtonGroup(this);
  const auto button = [&](View view, const char* name, const QString& text, const QString& tip) {
    auto* b = viewButtons_[int(view)] = new QToolButton;
    b->setObjectName(name);
    b->setText(text);
    b->setToolTip(tip);
    b->setCheckable(true);
    b->setFocusPolicy(Qt::NoFocus);
    one->addButton(b);
    row->addWidget(b);
    connect(b, &QToolButton::clicked, this, [this, view] {
      choseView_ = true;
      setView(view);
    });
  };
  button(View::Top, "viewTop", "Top", "Straight down, with north or the map's y axis up. The same as 2D.");
  button(View::Side, "viewSide", "Side", "Level, to see heights. Click again for the next side.");
  button(View::Perspective, "viewPerspective", "Perspective", "Free view that can be turned. The same as 3D.");
  button(View::Fpv, "viewFpv", "FPV",
         "First person: travel along the path and see what the scanner saw. Drag to look around; the wheel or the arrow keys "
         "move; Space plays.");
  viewButtons_[int(View::Perspective)]->setChecked(true);

  rideBar_ = new QFrame(view_);
  rideBar_->setObjectName("rideBar");
  rideBar_->setStyleSheet(
      "#rideBar{background:rgba(30,33,38,215);border:1px solid #555;border-radius:6px}QLabel{color:#ddd}"
      "QToolButton{color:#ddd;background:transparent;border:0;border-radius:4px;padding:5px 14px}"
      "QToolButton:hover{background:#444a54}QToolButton:checked{color:white;background:#2f6fb5}");
  auto* ride = new QHBoxLayout(rideBar_);
  ride->setContentsMargins(3, 3, 10, 3);
  play_ = new QToolButton;
  play_->setObjectName("play");
  play_->setText("Play");
  play_->setCheckable(true);
  play_->setFocusPolicy(Qt::NoFocus);
  rideSlider_ = new QSlider(Qt::Horizontal);
  rideSlider_->setObjectName("rideSlider");
  rideSlider_->setFocusPolicy(Qt::NoFocus);
  rideSlider_->setMinimumWidth(320);
  rideAt_ = new QLabel;
  rideAt_->setObjectName("rideAt");
  ride->addWidget(play_);
  ride->addWidget(rideSlider_);
  ride->addWidget(rideAt_);
  rideBar_->hide();
  rideTimer_ = new QTimer(this);
  rideTimer_->setInterval(33);
  connect(play_, &QToolButton::toggled, this, &MainWindow::play);
  connect(rideTimer_, &QTimer::timeout, this, [this] {
    constexpr double kSpeed = 5, kLongestStep = 0.25;  // m/s, s: a slow computer shows fewer pictures, not leaps
    scene_.ride(kSpeed * std::min(kLongestStep, double(rideClock_.restart()) * 1e-3));
    if (scene_.along() >= double(scene_.pathSize()) - 1) play_->setChecked(false);
    showRide();
    redraw();
  });
  connect(rideSlider_, &QSlider::valueChanged, this, [this](int position) {
    scene_.setAlong(position);
    showRide();
    redraw();
  });
  scene_.onRide([this] { showRide(); });
  view_->installEventFilter(this);

  const auto action = [this](const char* name, const QString& text, void (MainWindow::*slot)()) {
    auto* a = new QAction(text, this);
    a->setObjectName(name);
    if (slot) connect(a, &QAction::triggered, this, slot);
    return a;
  };
  import_ = action("import", "Import bag…", &MainWindow::chooseBag);
  record_ = action("record", "Record from Ouster…", &MainWindow::chooseRecording);
  record_->setToolTip("Record from an Ouster lidar that is connected to this computer's network");
  run_ = action("run", "Run", &MainWindow::runOrStop);
  run_->setToolTip("Build the map from the imported bag");
  rebuild_ = action("rebuild", "Rebuild from recording…", &MainWindow::chooseRebuild);
  rebuild_->setToolTip("Put all points of the recording on the path as it is now, thinned as you choose, in a new project");
  poll_ = new QTimer(this);
  poll_->setInterval(100);
  connect(poll_, &QTimer::timeout, this, &MainWindow::showProgress);
  openFolder_ = action("openFolder", "Map folder…", &MainWindow::chooseMapFolder);
  openFile_ = action("openFile", "PCD or PLY file…", &MainWindow::chooseMapFile);
  openLas_ = action("openLas", "LAS or LAZ file…", &MainWindow::chooseLas);
  openLas_->setToolTip("To look at and measure a finished model; nothing is changed or written");
  save_ = action("saveMap", "Save map", &MainWindow::save);
  saveAs_ = action("saveMapAs", "Save map as…", &MainWindow::chooseSave);
  saveAs_->setToolTip("Save to a new folder. From then on, Save map goes there.");
  closeMap_ = action("closeMap", "Close map", nullptr);
  connect(closeMap_, &QAction::triggered, this, [this] {
    if (!busy_ && mayDiscard()) closeMap();
  });
  export_ = action("export", "Map…", &MainWindow::chooseExport);
  exportTrajectory_ = action("exportTrajectory", "Trajectory…", &MainWindow::chooseTrajectoryExport);
  exportLandmarks_ = action("exportLandmarks", "Landmarks…", &MainWindow::chooseLandmarkExport);
  exportErrors_ = action("exportErrors", "Errors at surveyed points…", &MainWindow::choosePointErrorExport);
  exportLines_ = action("exportLines", "Control and lead lines…", &MainWindow::chooseControlLineExport);
  exportLines_->setToolTip(
      "A DXF drawing for CAD: control points, the lines from the path to them, and how far off each is, before and after Adjust. "
      "Also the links that loop closure made. Needs one of those, or a landmark placed in the map.");
  exportErrors_->setToolTip(
      "How far the scans are from each surveyed point, and where along the path. Needs a map in survey coordinates.");

  report_ = action("report", "Survey report…", &MainWindow::chooseReport);
  sealAction_ = action("sealFiles", "Seal files…", &MainWindow::chooseSeal);
  sealAction_->setToolTip("Make a signature file for the files to deliver, and the page to print, sign and seal");
  checkSealAction_ = action("checkSeal", "Check sealed files…", &MainWindow::chooseSealCheck);
  checkSealAction_->setToolTip("Whether files are still those that a signature file lists");
  georeference_ = action("georeference", "Georeference…", &MainWindow::chooseGeoreference);
  georeference_->setToolTip("Put the map in its place on Earth with the imported bag's GPS");

  localize_ = action("localize", "Localize: the very last step…", &MainWindow::chooseLocalize);
  localize_->setToolTip("Turn, shift and if asked scale the finished map onto its surveyed points");

  localizeLas_ = action("localizeLas", "Localize LAS or LAZ file…", &MainWindow::chooseLocalizeLas);
  localizeLas_->setToolTip("Click points of the open file, give their coordinates, and save a new file");

  // One line for each group: all but Units open the settings window there. Always: without a recording, or during a run, they
  // are kept for the next one.
  for (const auto& [name, page] :
       {std::pair{"mapping", "Mapping"}, std::pair{"units", "Units"}, std::pair{"loop", "Loop closure"},
        std::pair{"lidar", "Lidar"}, std::pair{"imu", "IMU"}, std::pair{"gps", "GPS"}, std::pair{"limits", "Limits"}}) {
    auto* a = new QAction(QString(page) + "…", this);
    a->setObjectName(QString("settings_") + name);
    const bool units = QString(name) == "units";
    connect(a, &QAction::triggered, this, [this, units, title = QString(page)] { units ? showUnits() : chooseSettings(title); });
    a->setToolTip(units ? "The unit of the map and where it comes from" : "Change how the next Run builds the map");
    settings_.push_back(a);
  }
  undoAction_ = action("undo", "Undo", &MainWindow::undo);
  cleanAction_ = action("cleanMap", "Clean map", &MainWindow::cleanTheMap);
  guideAction_ = action("guide", "Survey steps…", &MainWindow::showGuide);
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

  auto* panel = new QWidget;
  auto* column = new QVBoxLayout(panel);
  const auto heading = [&](const QString& text) { column->addWidget(new QLabel("<b>" + text + "</b>")); };
  heading("Layers");
  const char* names[] = {"layerMap", "layerPath", "layerGps", "layerLandmarks", "layerReference"};
  const char* labels[] = {"Map", "Path", "GPS", "Landmarks", "Reference"};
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
  auto* color = colorBox_ = new QComboBox;
  color->setObjectName("colorBy");
  color->addItems({"Height", "Intensity", "Class", "File color"});
  for (int i = 0; i < kThemes; ++i) {  // plugins/color-themes
    color->addItem(themeName(Theme(i)));
    color->setItemData(color->count() - 1, themeAbout(Theme(i)), Qt::ToolTipRole);
  }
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
  heading("Units");
  unitSource_ = new QLabel;
  unitSource_->setObjectName("unitSource");
  unitSource_->setWordWrap(true);
  unitSource_->setToolTip("From where the data came: see Settings, Units");
  column->addWidget(unitSource_);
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
  dock->setFeatures(QDockWidget::DockWidgetClosable);  // View, Panels brings it back
  panel->setMinimumWidth(210);
  dock->setWidget(new ScrollPanel(panel));
  addDockWidget(Qt::LeftDockWidgetArea, dock);

  landmarks_ = new LandmarkPanel;
  auto* right = new QDockWidget("Landmarks, topics, config and logs");
  right->setObjectName("rightDock");
  right->setFeatures(QDockWidget::DockWidgetClosable);
  rightTabs_ = new QTabWidget;
  rightTabs_->setObjectName("rightTabs");
  rightTabs_->addTab(new ScrollPanel(landmarks_), "Landmarks");
  topicsView_ = new QTextBrowser;
  topicsView_->setObjectName("topicsView");
  topicsView_->setOpenLinks(false);
  rightTabs_->addTab(topicsView_, "Topics");
  configView_ = new QTextBrowser;
  configView_->setObjectName("configView");
  configView_->setOpenLinks(false);
  rightTabs_->addTab(configView_, "Config");
  auto* logs = new QWidget;
  auto* logsLayout = new QVBoxLayout(logs);
  logsLayout->setContentsMargins(4, 4, 4, 4);
  logsLayout->addWidget(new QLabel("Errors, newest first"));
  logsTable_ = new QTableWidget(0, 4);
  logsTable_->setObjectName("logsTable");
  logsTable_->setHorizontalHeaderLabels({"Time (UTC)", "Where", "About", "What went wrong"});
  logsTable_->setEditTriggers(QAbstractItemView::NoEditTriggers);
  logsTable_->setSelectionBehavior(QAbstractItemView::SelectRows);
  logsTable_->setWordWrap(false);
  logsTable_->horizontalHeader()->setStretchLastSection(true);
  logsTable_->verticalHeader()->hide();
  logsLayout->addWidget(logsTable_, 2);
  auto* exportLog = new QPushButton("Export log…");
  exportLog->setObjectName("logsExport");
  connect(exportLog, &QPushButton::clicked, this, [this] {
    const auto path =
        QFileDialog::getSaveFileName(this, "Export error log", "error-log.csv", "Comma-separated (*.csv);;Web page (*.html)");
    if (!path.isEmpty()) exportErrorLogTo(path);
  });
  logsLayout->addWidget(exportLog, 0, Qt::AlignRight);
  logsLayout->addWidget(new QLabel("SLAM warnings of this map"));
  slamView_ = new QTextBrowser;
  slamView_->setObjectName("slamView");
  logsLayout->addWidget(slamView_, 1);
  rightTabs_->addTab(logs, "Logs");
  right->setWidget(rightTabs_);
  addDockWidget(Qt::RightDockWidgetArea, right);
  resizeDocks({right}, {320}, Qt::Horizontal);
  connect(landmarks_, &LandmarkPanel::importRequested, this, &MainWindow::chooseLandmarkImport);
  connect(landmarks_, &LandmarkPanel::editRequested, this, &MainWindow::editLandmark);
  connect(landmarks_, &LandmarkPanel::checkToggled, this, &MainWindow::setCheck);
  // Queued, because it replaces the very box that was clicked.
  connect(landmarks_, &LandmarkPanel::correctionsChanged, this, &MainWindow::setCorrections, Qt::QueuedConnection);
  connect(landmarks_, &LandmarkPanel::removeRequested, this, &MainWindow::removeLandmark);
  connect(landmarks_, &LandmarkPanel::landmarkChosen, this, &MainWindow::zoomToLandmark);
  connect(landmarks_, &LandmarkPanel::adjustRequested, this, &MainWindow::adjustMap);
  connect(landmarks_, &LandmarkPanel::moveWholeRequested, this, &MainWindow::moveWholeMap);
  connect(landmarks_, &LandmarkPanel::resetRequested, this, &MainWindow::resetMap);
  connect(landmarks_, &LandmarkPanel::placingToggled, this, [this](bool on) {
    snapMarker_->show({});
    if (on) {
      setMeasuring(false), setEditor(false), path_->stopSelecting(), useFlatOnce();
      setSnapping(true);
      statusBar()->showMessage(
          scene_.isFlat() ? "Click a building corner, a pole or any other point. F3 turns snap off"
                          : "Click a corner or a pole anywhere up its height: the landmark goes to its foot. F3 turns snap off");
    }
    redraw();
  });
  connect(landmarks_, &LandmarkPanel::placeRequested, this, [this](int keyframe) {
    if (std::size_t(keyframe) >= map_.trajectory.size()) return;
    scene_.lookAt(map_.trajectory[keyframe].position);
    redraw();
  });

  path_ = new PathPanel;
  auto* below = pathDock_ = new QDockWidget("Edit path");
  below->setFeatures(QDockWidget::DockWidgetClosable);
  below->setWidget(new ScrollPanel(path_));
  addDockWidget(Qt::RightDockWidgetArea, below);
  connect(path_, &PathPanel::selectingToggled, this, [this](bool on) {
    firstEnd_.reset();
    if (!on) return updateControls();
    landmarks_->stopPlacing();
    setMeasuring(false);
    setEditor(false);
    useFlatOnce();
    clearSelection();
    statusBar()->showMessage("Click the path at one end of the stretch");
  });
  connect(path_, &PathPanel::clearRequested, this, &MainWindow::clearSelection);
  connect(path_, &PathPanel::moveRequested, this, [this] { editPath(path_->change(), path_->fade()); });
  connect(path_, &PathPanel::deleteRequested, this, &MainWindow::deleteSelected);
  connect(path_, &PathPanel::smoothRequested, this, [this] { smoothSelected(path_->smoothOver()); });

  trajectory_ = new TrajectoryPanel;
  trajectoryDock_ = new QDockWidget("Trajectory");
  trajectoryDock_->setObjectName("trajectoryDock");
  trajectoryDock_->setFeatures(QDockWidget::DockWidgetClosable);
  trajectoryDock_->setWidget(trajectory_);
  setCorner(Qt::BottomRightCorner, Qt::RightDockWidgetArea);
  addDockWidget(Qt::BottomDockWidgetArea, trajectoryDock_);
  resizeDocks({trajectoryDock_}, {290}, Qt::Vertical);
  trajectoryDock_->toggleViewAction()->setObjectName("showTrajectory");
  trajectoryDock_->toggleViewAction()->setToolTip(
      "Graphs, coordinates and checks of the path, and a reference to compare it with");
  connect(trajectory_, &TrajectoryPanel::importRequested, this, &MainWindow::chooseReference);
  connect(trajectory_, &TrajectoryPanel::gpsRequested, this, &MainWindow::useGpsAsReference);
  connect(trajectory_, &TrajectoryPanel::clearRequested, this, &MainWindow::clearReference);
  connect(trajectory_, &TrajectoryPanel::correctRequested, this, &MainWindow::chooseCorrection);
  connect(trajectory_, &TrajectoryPanel::exportRequested, this, &MainWindow::chooseTrajectoryExport);
  connect(trajectory_, &TrajectoryPanel::hovered, this, &MainWindow::pointAt);
  connect(trajectory_, &TrajectoryPanel::picked, this, [this](int position) {
    if (busy_ || std::size_t(position) >= map_.trajectory.size()) return;
    showTime(map_.trajectory[std::size_t(position)]);
    trajectory_->setMarker(std::size_t(position));
    if (scene_.isEditor()) selectNode(std::size_t(position));
    scene_.setMarker(map_.trajectory[std::size_t(position)].position);
    if (scene_.view() == View::Fpv)
      scene_.setAlong(position), showRide();
    else
      scene_.lookAt(map_.trajectory[std::size_t(position)].position);
    redraw();
  });
  connect(trajectory_, &TrajectoryPanel::stretchChosen, this,
          [this](int from, int to) { selectStretch(std::size_t(from), std::size_t(to)); });
  connect(trajectory_, &TrajectoryPanel::profileDragged, this, &MainWindow::dragProfile);
  connect(trajectory_, &TrajectoryPanel::placeTyped, this,
          [this](int position, const Eigen::Vector3d& at) { placePosition(std::size_t(position), at, path_->fade()); });

  nodes_ = new NodePanel;
  nodeDock_ = new QDockWidget("Trajectory editor");
  nodeDock_->setFeatures(QDockWidget::NoDockWidgetFeatures);
  nodeDock_->setWidget(new ScrollPanel(nodes_));
  addDockWidget(Qt::RightDockWidgetArea, nodeDock_);
  nodeDock_->hide();
  editorAction_ = action("trajectoryEditor", "Trajectory editor", nullptr);
  editorAction_->setCheckable(true);
  editorAction_->setToolTip("Only the path from above, with every node to move, the control points and a grid");
  connect(editorAction_, &QAction::triggered, this, &MainWindow::setEditor);
  connect(nodes_, &NodePanel::nodeChosen, this, [this](int node) {
    selectNode(std::size_t(node));
    if (std::size_t(node) < map_.trajectory.size()) scene_.lookAt(map_.trajectory[std::size_t(node)].position), redraw();
  });
  connect(nodes_, &NodePanel::moveRequested, this, [this](const Eigen::Vector3d& to) {
    if (node_ < map_.trajectory.size())
      moveNode(node_, to - map_.origin.value_or(Eigen::Vector3d::Zero()) - map_.trajectory[node_].position);
  });
  connect(nodes_, &NodePanel::deleteRequested, this, &MainWindow::deleteNode);
  connect(nodes_, &NodePanel::insertRequested, this, &MainWindow::insertNodeThere);
  scene_.onScan([this](std::size_t tick) {
    if (tick < ticks_.size()) selectScan(ticks_[tick]);
  });
  connect(nodes_, &NodePanel::gridToggled, this, [this](bool on) { scene_.setGrid(on), redraw(); });
  connect(nodes_, &NodePanel::closeRequested, this, [this] { setEditor(false); });
  scene_.onNode([this](std::size_t node, const Eigen::Vector2d& shift, bool done) { dragNode(node, shift, done); });

  measure_ = new MeasurePanel;
  measureDock_ = new QDockWidget("Measure in 2D");
  measureDock_->setFeatures(QDockWidget::NoDockWidgetFeatures);
  measureDock_->setWidget(new ScrollPanel(measure_));
  addDockWidget(Qt::RightDockWidgetArea, measureDock_);
  measureDock_->hide();
  makeSlamLogTool();
  makeEdgesTool();
  makeAreaTool();
  overlay_ = std::make_unique<MeasureOverlay>(scene_.renderer());
  snapMarker_ = std::make_unique<SnapMarker>(scene_.renderer());
  snapAction_ = action("snap", "Snap to corners and centers", nullptr);
  snapAction_->setCheckable(true);
  snapAction_->setChecked(true);
  snapAction_->setToolTip(
      "While measuring or placing landmarks: go to building corners and the center of poles and other round things");
  connect(snapAction_, &QAction::triggered, this, &MainWindow::setSnapping);
  connect(measure_, &MeasurePanel::snapsToggled, this, &MainWindow::setSnapping);
  measureAction_ = action("measure", "Measure in 2D", nullptr);
  measureAction_->setCheckable(true);
  measureAction_->setToolTip("Distances and areas seen from above, in the map's unit");
  connect(measureAction_, &QAction::triggered, this, [this](bool on) { setMeasuring(on); });
  measure3Action_ = action("measure3d", "Measure in 3D", nullptr);
  measure3Action_->setCheckable(true);
  measure3Action_->setToolTip("Distances in any view, with slope, horizontal distance and height difference");
  connect(measure3Action_, &QAction::triggered, this, [this](bool on) { setMeasuring(on, true); });
  connect(measure_, &MeasurePanel::changed, this, [this] {
    drawMeasurements({});
    redraw();
  });
  connect(measure_, &MeasurePanel::closeRequested, this, [this] { setMeasuring(false); });
  shiftPanel_ = new ShiftPanel;
  shiftDock_ = new QDockWidget("Path shift");
  shiftDock_->setFeatures(QDockWidget::NoDockWidgetFeatures);
  shiftDock_->setWidget(new ScrollPanel(shiftPanel_));
  addDockWidget(Qt::BottomDockWidgetArea, shiftDock_);
  shiftDock_->hide();
  shiftOverlay_ = std::make_unique<ShiftOverlay>(scene_.renderer());
  shiftAction_ = action("pathShift", "Path shift", nullptr);
  shiftAction_->setCheckable(true);
  shiftAction_->setToolTip("How far each keyframe moved when the path was adjusted or placed, as colored lines");
  connect(shiftAction_, &QAction::triggered, this, &MainWindow::setShift);
  connect(shiftPanel_, &ShiftPanel::sinceChanged, this, &MainWindow::showShift);
  connect(shiftPanel_, &ShiftPanel::changed, this, &MainWindow::drawShift);
  connect(shiftPanel_, &ShiftPanel::hovered, this, &MainWindow::pointAt);
  connect(shiftPanel_, &ShiftPanel::picked, this, [this](int keyframe) {
    if (busy_ || std::size_t(keyframe) >= map_.trajectory.size()) return;
    showTime(map_.trajectory[std::size_t(keyframe)]);
    scene_.setMarker(map_.trajectory[std::size_t(keyframe)].position);
    scene_.zoomTo(map_.trajectory[std::size_t(keyframe)].position);
    redraw();
  });
  connect(shiftPanel_, &ShiftPanel::pictureRequested, this, &MainWindow::chooseShiftPicture);
  connect(shiftPanel_, &ShiftPanel::closeRequested, this, [this] { setShift(false); });
  scene_.onHover([this](int x, int y) { measureHover(x, y), placeHover(x, y), nodeHover(x, y); });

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
  saveButton_ = new QToolButton;  // always in sight, at the end of the menu bar
  saveButton_->setObjectName("saveButton");
  saveButton_->setText("Save map");
  saveButton_->setAutoRaise(true);
  saveButton_->setStyleSheet(
      "QToolButton { padding: 3px 12px; margin: 1px 6px; border-radius: 4px; }"
      "QToolButton:enabled { background: #1f6fb5; color: white; font-weight: bold; }"
      "QToolButton:enabled:hover { background: #2a85d6; }");
  connect(saveButton_, &QToolButton::clicked, save_, &QAction::trigger);
  menuBar()->setCornerWidget(saveButton_, Qt::TopRightCorner);
  setBusy({});
  reasons_ = new ReasonBar(this);
  addToolBar(Qt::BottomToolBarArea, reasons_);
  connect(reasons_, &ReasonBar::given, this, &MainWindow::giveReason);
  makeMenu();  // which takes over what can be used now
  updateLogs();
  statusBar()->showMessage("Open a map or import a bag in the File menu to begin. Help → Step-by-step guide (F1) shows how.");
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
  connect(watcher, &QFutureWatcher<Result>::finished, this, [this, watcher, done, what] {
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
      doing_ = what;
      emit failed(r->error);
      doing_.clear();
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

// For plugins/certifying-map, whose part of this window is in another file.
template void MainWindow::inBackground<Summary>(const QString&, std::function<Summary()>, std::function<void(Summary)>);
// For plugins/clean-map, likewise.
template void MainWindow::inBackground<Cleaned>(const QString&, std::function<Cleaned()>, std::function<void(Cleaned)>);
// For plugins/localize, likewise.
using Localized = std::pair<LocalizePlan, Map>;
template void MainWindow::inBackground<Localized>(const QString&, std::function<Localized()>, std::function<void(Localized)>);
// For plugins/localize-las, likewise.
template void MainWindow::inBackground<LasLocalized>(const QString&, std::function<LasLocalized()>,
                                                     std::function<void(LasLocalized)>);

void MainWindow::openMapAt(const QString& path) {
  const QString ext = QFileInfo(path).suffix().toLower();
  const bool las = !QFileInfo(path).isDir() && (ext == "las" || ext == "laz");
  const bool lines = !QFileInfo(path).isDir() && ext == "ply" && holdsEdges(path.toStdString());
  if (lines && map_.cloud) return openLinesAt(path);  // onto what is open; else their ends are opened, and then the lines
  inBackground<Map>(
      "Opening " + path + " …", [p = path.toStdString(), las] { return las ? openLas(p) : openMap(p); },
      [this, path, lines](Map map) {
        setMap(std::move(map), QFileInfo(path).fileName(), false);
        openedPath_ = path;
        if (QFileInfo(path).isDir()) folder_ = path;
        if (map_.las) lasPath_ = path;
        const auto steps = trail_.steps();
        statusBar()->showMessage(!steps.empty() && steps.back().step == "outside"
                                     ? "Careful: " + QString::fromStdString(steps.back().details) + " See Tools → Audit trail."
                                     : "Opened " + path);
        trailChanged();
        if (lines) openLinesAt(path);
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
    std::size_t files;
  };
  inBackground<Imported>(
      "Reading " + bag + " …",
      [b = bag.toStdString(), settings] {
        const Config c = settings();
        return Imported{c, summarizeBag(b, c), c.unknownKeys, recordingFiles(b).size()};
      },
      [this, bag, message](Imported in) {
        if (bag != bagPath_ || !bag_) imported_ = in.config;
        bag_ = std::move(in.summary);
        bagPath_ = bag;
        openedPath_.clear();  // the recording is what to describe now
        config_ = std::move(in.config);
        const bool asked = unitOf(config_.units, 0).meters != 1;
        config_.units = Units::System;  // a rosbag map is in meters
        QString text = QString("%1\n%2 lidar scans, %3 s\n%4 IMU samples\n%5 GPS fixes")
                           .arg(QFileInfo(bag).fileName())
                           .arg(bag_->scans)
                           .arg(bag_->lidarSpan, 0, 'f', 0)
                           .arg(bag_->imuSamples)
                           .arg(bag_->fixes.size());
        if (in.files > 1) text += QString("\nIn %1 files, read as one recording").arg(in.files);
        for (const auto& key : in.unknownKeys) text += "\nUnknown setting: " + QString::fromStdString(key);
        if (asked) text += "\nThe settings file's units are not used: a rosbag map is in meters.";
        bagInfo_->setText(text);
        showGps();
        if (!map_.cloud) scene_.frameAll();
        statusBar()->showMessage(message);
      });
}

void MainWindow::setConfig(const Config& config) {
  try {
    checkConfig(config);
  } catch (const std::exception& e) {
    statusBar()->showMessage(e.what());
    emit failed(e.what());
    return;
  }
  Config used = config;
  used.units = Units::System;  // a rosbag map is in meters: the unit is not a setting
  const QString message = unitOf(config.units, 0).meters != 1
                              ? "Settings changed. The units are not used: a rosbag map is in meters."
                              : "Settings changed: Run uses them, and the next import offers them first.";
  const bool reread =
      config.pointCloudTopic != config_.pointCloudTopic || config.imuTopic != config_.imuTopic || config.sensor != config_.sensor;
  if (bag_ && reread && busy_) {  // the recording is read again with them, which must wait
    const QString why = "Settings not changed: the topics and the sensor can be changed once the work going on is done.";
    statusBar()->showMessage(why);
    emit failed(why);
    return;
  }
  rememberSettings(used);  // offered first at the next import
  if (bag_ && reread) return importWith(bagPath_, [used] { return used; }, message);
  config_ = used;
  // Importing takes them from what is chosen there, where these come first.
  statusBar()->showMessage(bag_ ? message
                                : "Settings kept. Importing a recording offers them first, as the settings last used; to "
                                  "keep them under a name, use Save as sensor model in Settings.");
  emit finished();
}

namespace {

// Of the map as the run made it: the misclosure is not measured again when the path is edited.
std::string gapOf(const Map& map, const LengthUnit& unit) {
  if (map.trajectory.empty()) return "";
  return describeGap(map.misclosure, (map.trajectory.back().position - map.trajectory.front().position).norm(), unit);
}

}  // namespace

void MainWindow::showUnits() {
  auto* box = new QMessageBox(QMessageBox::NoIcon, "Units",
                              "This map is in " + QString::fromStdString(describeUnit(map_)) +
                                  ".\n\nThe unit comes from the data: a LAS file keeps its own, survey control or a "
                                  "coordinate system sets it, and a rosbag alone is in meters.",
                              QMessageBox::Ok, this);
  box->setObjectName("unitsBox");
  box->setAttribute(Qt::WA_DeleteOnClose);
  box->open();
}

void MainWindow::chooseSettings(const QString& page) {
  SettingsDialog dialog(config_, imported_, this, map_.misclosure, unit(), QString::fromStdString(gapOf(original_, unit())));
  dialog.openPage(page);
  dialog.setRecording(bagPath_);
  if (dialog.exec() == QDialog::Accepted) setConfig(dialog.config());
}

void MainWindow::setMap(Map map, const QString& title, bool unsaved) {
  if (map.trajectory.empty()) setEditor(false);
  if (!map.cloud) setMeasuring(false);
  if (shifting_) setShift(false);
  original_ = base_ = map_ = std::move(map);
  node_ = 0;
  errors_.clear();
  doubt_.reset();
  undo_.clear();
  selection_.reset();
  adjusted_ = edited_ = choseView_ = false;
  before_.reset();
  path_->stopSelecting();
  unsaved_ = unsaved;
  folder_.clear();
  madeFrom_.clear();
  openedPath_.clear();
  exports_.clear();
  trail_ = map_.audit;
  if (map_.cloud && !map_.las && trail_.empty())
    record(trail_, {"start", "This map had no audit trail. What was done to it before is not known", "", "", {}, {}});
  for (auto* m : {&map_, &base_, &original_}) m->audit = {};  // trail_ is the one that counts
  reasons_->ask({});
  trailChanged();
  landmarks_->stopPlacing();
  title_ = title;
  play_->setChecked(false);
  scene_.setAlong(0);
  map_.trajectory.empty() ? time_->clear() : showTime(map_.trajectory.front());
  showLas();
  showMap(true);
  followUnit();
  updateLogs();  // the SLAM warnings of this map
}

void MainWindow::runOrStop() {
  if (run_state_)
    stopMapping();
  else if (mayDiscard(true))
    runMapping();
}

void MainWindow::runMapping() {
  if (busy_ || !bag_) return;
  if (shifting_) setShift(false);
  setEditor(false);
  setMeasuring(false);
  auto state = run_state_ = std::make_shared<Run>();
  poll_->start();
  const QString name = QFileInfo(bagPath_).completeBaseName();
  const std::string before = map_.landmarks.empty()
                                 ? ""
                                 : ". The landmarks come from the map that was open before, whose audit trail had " +
                                       std::to_string(trail_.lines.size()) + " steps and the fingerprint " + trail_.fingerprint();
  inBackground<Map>(
      "Mapping " + bagPath_ + " …",
      [state, bag = bagPath_.toStdString(), config = config_, before, by = operatorName().toStdString()] {
        auto files = std::async(std::launch::async, [&] { return fingerprint(bag); });  // meanwhile
        Mapper mapper(config);
        mapBag(bag, config, mapper, [&](const RunProgress& p) { return state->update(p); });
        state->loops = mapper.loops().size();
        state->forced = mapper.forcedClosure();
        try {  // here, once: at each save it could take long for a large or compressed recording
          state->topics = describeDataFile(bag, &config);
        } catch (const std::exception&) {
        }
        Map map = toMap(mapper);
        const std::string details = "Mapped the recording: " + std::to_string(mapper.mapped()) + " scans, " +
                                    std::to_string(map.trajectory.size()) + " positions, " +
                                    std::to_string(mapper.loops().size()) + " loops closed" +
                                    (state->stop ? ", stopped early" : "") + before + ". Settings: " + settingsLine(config);
        record(map.audit, {"run", details, "", by, files.get(), {}});
        return map;
      },
      [this, state, name, bag = bagPath_](Map map) {
        const bool stopped = state->stop;
        const Map bare = map;
        map.landmarks = carryLandmarks(map_, map);  // from the last run, to try other settings with the same points
        const bool carried = !map.landmarks.empty();
        if (std::any_of(map.landmarks.begin(), map.landmarks.end(), [](const Landmark& l) { return l.surveyed.has_value(); }))
          map.epsg = map_.epsg, map.units = map_.units;  // of the surveyed coordinates
        if (carried)
          record(map.audit, {"landmarks", describeLandmarkChange(bare, map), "", operatorName().toStdString(), {}, {}});
        const Misclosure closure = map.misclosure;
        if (closure.measured() && !config_.misclosureDistribute)  // ready to be spread by the next run
          config_.misclosure = (closure.error * 1e4).array().round() / 1e4 + 0.0;
        const QString warned = map.slam && !map.slam->events.empty()
                                   ? QString(" %1 (Tools → SLAM warnings).").arg(QString::fromStdString(describe(*map.slam)))
                                   : QString();
        const QString gap = QString::fromStdString(gapOf(map, unit()));
        setMap(std::move(map), name + (stopped ? " (stopped early)" : ""), true);
        madeFrom_ = bag, madeTopics_ = state->topics;
        const double seconds = std::chrono::duration<double>(Run::Clock::now() - state->begin).count();
        QString text = QString::fromStdString(describe(closure, unit()));
        if (!gap.isEmpty()) text += " " + gap;
        if (closure.worthSpreading()) text += " Settings can spread it along the path.";
        text += warned;
        statusBar()->showMessage(QString("%1 after %2 s, %3 loops closed.%6%5%4 Use Save map to keep it.")
                                     .arg(stopped ? "Stopped" : "Finished")
                                     .arg(seconds, 0, 'f', 0)
                                     .arg(state->loops.load())
                                     .arg(carried ? " Landmarks kept: Adjust map uses them again." : "")
                                     .arg(state->forced.how ? " " + QString::fromStdString(describe(state->forced, unit())) : "")
                                     .arg(text.isEmpty() ? "" : " " + text));
      });
}

void MainWindow::rebuildTo(const QString& folder, const RebuildOptions& options) {
  if (busy_ || !bag_ || map_.trajectory.empty()) return;
  if (shifting_) setShift(false);
  setEditor(false);
  setMeasuring(false);
  auto state = run_state_ = std::make_shared<Run>("Rebuilding");
  poll_->start();
  inBackground<Rebuilt>(
      "Rebuilding from " + bagPath_ + " …",
      [state, map = withTrail(), bag = bagPath_.toStdString(), config = config_, options, to = folder.toStdString(),
       by = operatorName().toStdString()] {
        checkOutputFolder(to);                                                          // before the long part
        auto files = std::async(std::launch::async, [&] { return fingerprint(bag); });  // meanwhile
        Rebuilt r = rebuildMap(map, bag, config, options, [&](const RebuildProgress& p) {
          state->read = p.scansRead, state->total = p.scansTotal, state->stampNs = p.stampNs;
          return !state->stop;
        });
        record(r.map.audit, {"rebuild", describe(r) + ". Settings: " + settingsLine(config), "", by, files.get(), {}});
        r.map.audit = saveMap(r.map, to);
        return r;
      },
      [this, state, folder](Rebuilt r) {
        const std::size_t before = map_.cloud ? map_.cloud->size() : 0, now = r.map.cloud->size();
        const int seconds = int(std::chrono::duration<double>(Run::Clock::now() - state->begin).count());
        setMap(std::move(r.map), QFileInfo(folder).fileName(), false);
        folder_ = folder;
        const QLocale l(QLocale::English);
        statusBar()->showMessage(
            QString("Rebuilt from %1 scans in %2 s: %3 points, before %4. Saved %5%6")
                .arg(l.toString(qulonglong(r.scans)))
                .arg(seconds)
                .arg(l.toString(qulonglong(now)), l.toString(qulonglong(before)), folder,
                     r.missing ? QString(". %1 scans of the path were not in the recording, or without IMU data").arg(r.missing)
                               : ""));
      });
}

void MainWindow::chooseRebuild() {
  if (busy_ || map_.trajectory.empty()) return;
  if (!bag_) {
    QMessageBox box(
        QMessageBox::Information, "Rebuild from recording",
        "First import the recording that this map was made from, with the settings of its scanner. The map stays open.",
        QMessageBox::Cancel, this);
    box.setObjectName("rebuildNeedsBag");
    const auto* import = box.addButton("Import bag…", QMessageBox::AcceptRole);
    box.exec();
    if (box.clickedButton() == import) chooseBag();
    return;
  }
  RebuildDialog dialog(map_, QFileInfo(bagPath_).fileName(), *bag_, this);
  dialog.setObjectName("rebuildDialog");
  if (dialog.exec() != QDialog::Accepted) return;
  const QString folder = askNewFolder("Rebuild: name a new folder for the new project", "-rebuilt");
  if (!folder.isEmpty() && mayDiscard()) rebuildTo(folder, dialog.options());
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
    QString text = QString("%2: %1 scans").arg(read).arg(run_state_->what);
    if (total > 0) text = QString("%3: %1 of %2 scans").arg(read).arg(total).arg(run_state_->what);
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
    scene_.setLine(Layer::Reference, {});
    scene_.setMarker({});
    scene_.setLandmarks({});
    scene_.setSelection({});
    if (!scene_.viewTouched()) {
      scene_.frameAll();
      scene_.setAlong(double(path.size()));  // first person: with the scanner
    }
    updateControls();
    redraw();
  }
  emit progressed(read, total);
}

void MainWindow::exportMapTo(const QString& path, const ElevationFilter& filter) {
  if (map_.las) return;
  if (!map_.cloud) return;
  struct Written {
    std::size_t points;
    std::string details;
    AuditFile file;
  };
  inBackground<Written>(
      "Exporting " + path + " …",
      [map = map_, filter, p = path.toStdString()] {
        const Map clipped = clip(map, filter);
        exportMap(clipped, p);
        return Written{clipped.cloud->size(), "Points of the map: " + describePoints(map, clipped, filter), fingerprintFile(p)};
      },
      [this, path](const Written& w) {
        const QString left = exported(QString::fromStdString(w.details), {path.toStdString()}, {w.file});
        const QLocale l;
        QString shift;
        if (const auto by = shiftOf(map_); by && !path.endsWith(".las", Qt::CaseInsensitive))
          shift = QString(". For full coordinates, add %1, %2, %3")
                      .arg(by->x(), 0, 'f', 3)
                      .arg(by->y(), 0, 'f', 3)
                      .arg(by->z(), 0, 'f', 3);
        statusBar()->showMessage("Exported " + path + ": " + l.toString(qulonglong(w.points)) + " of " +
                                 l.toString(qulonglong(map_.cloud->size())) + " points, in " + unit().name + shift + left);
      });
}

void MainWindow::exportReportTo(const QString& path, const ReportDetails& details) {
  details_ = details;
  ReportDetails d = details;
  d.map = title_.toStdString();
  d.doubt = doubt_;
  d.written = std::time(nullptr);
  std::vector<GnssFix> fixes;
  if (bag_) {
    d.recording = QFileInfo(bagPath_).fileName().toStdString();
    for (const auto* s : allSensors())
      if (s->type == config_.sensor) d.sensor = s->name;
    if (!d.sensor.empty()) d.sensor[0] = char(std::toupper(d.sensor[0]));
    d.sensor += ", " + std::to_string(config_.N_SCAN) + (config_.sensor == SensorType::Livox ? " lines" : " rings");
    fixes = bag_->fixes;
  }
  if (comparison_) {
    d.comparison = comparison_;
    d.reference = referenceName_.toStdString();
    if (reference_) d.referenceSystem = convertedFrom(*reference_, map_);
    if (bag_ && referenceName_ == gpsName()) fixes.clear();  // compared already
  }
  inBackground<AuditFile>(
      "Writing " + path + " …",
      [map = withTrail(), d, fixes, antenna = antenna_, p = path.toStdString()]() mutable {
        try {
          if (!fixes.empty()) d.gps = compareWithGps(map, fixes, antenna);
        } catch (const std::exception&) {
          // The imported bag is not this map's, or has no usable GPS.
          d.recording.clear(), d.sensor.clear();
        }
        writeReport(map, d, p);
        return fingerprintFile(p);
      },
      [this, path](const AuditFile& file) {
        statusBar()->showMessage("Wrote " + path + exported("Survey report", {path.toStdString()}, {file}));
      });
}

void MainWindow::nameSystem(int epsg) {
  if (busy_ || !map_.cloud || map_.epsg == epsg) return;
  try {
    crsName(epsg);
  } catch (const std::exception& e) {
    statusBar()->showMessage(e.what());
    emit failed(e.what());
    return;
  }
  if (!map_.las) map_.units = base_.units = unitsAfterSystem(map_, epsg);
  map_.epsg = epsg;
  unsaved_ = true;
  followUnit();
  note("system", "The coordinates of the control points are in EPSG:" + QString::number(epsg) + ". Nothing moved", {}, false);
  showMap(false);
  updateControls();
  redraw();
  emit finished();
}

void MainWindow::useUnits(Units units) {
  if (map_.las) return;  // a file is shown in its own unit
  const bool changed = map_.cloud && unit().meters != unitOf(units, map_.epsg).meters;
  map_.units = base_.units = units;
  if (changed) {  // a map folder records them
    unsaved_ = true;
    note("units", QString("Units: ") + QString::fromStdString(describeUnit(map_)) + ". Nothing moved", {}, false);
  }
  followUnit();
  if (!map_.cloud) return;
  showMap(false);
  updateControls();
  redraw();
}

std::optional<Place> MainWindow::place() const {
  if (!bag_) return std::nullopt;
  std::vector<const GnssFix*> good;
  for (const auto& f : bag_->fixes)
    if (f.status >= 0 && std::isfinite(f.latitude) && std::isfinite(f.longitude) && (f.latitude != 0 || f.longitude != 0))
      good.push_back(&f);
  if (good.empty()) return std::nullopt;
  return Place{good[good.size() / 2]->latitude, good[good.size() / 2]->longitude};
}

void MainWindow::georeferenceMap(int epsg, const Eigen::Vector3d& antenna) {
  if (busy_ || !bag_ || !map_.cloud) return;
  using Result = std::pair<Georeferenced, std::vector<AuditFile>>;
  inBackground<Result>(
      "Georeferencing …",
      [map = map_, fixes = bag_->fixes, epsg, antenna, bag = bagPath_.toStdString()] {
        auto files = std::async(std::launch::async, [&] { return fingerprint(bag); });
        Georeferenced g = georeference(map, fixes, epsg, antenna);
        return Result{std::move(g), files.get()};
      },
      [this, antenna](Result result) {
        Georeferenced& r = result.first;
        remember();
        antenna_ = antenna;
        if (reference_ && referenceName_ == gpsName()) referenceSettings_.lever = antenna;  // it is the same antenna
        base_ = map_ = std::move(r.map);
        errors_.clear();
        doubt_.reset();
        unsaved_ = true;
        note("gps",
             QString("Turned and shifted onto the GPS of the recording, in EPSG:%1, antenna at %2, %3, %4 %5")
                 .arg(map_.epsg)
                 .arg(antenna.x() / unit().meters, 0, 'f', 3)
                 .arg(antenna.y() / unit().meters, 0, 'f', 3)
                 .arg(antenna.z() / unit().meters, 0, 'f', 3)
                 .arg(unit().label),
             std::move(result.second));
        showMap(true);
        afterCorrection(ShiftSince::LastChange);
        statusBar()->showMessage(
            QString("In %1: typically %2 %7 from GPS (95% within %3 %7), heights %4 %7. %5 of %6 positions used.")
                .arg(QString::fromStdString(crsName(map_.epsg)))
                .arg(r.fit.horizontalMedian / unit().meters, 0, 'f', 2)
                .arg(r.fit.horizontal95 / unit().meters, 0, 'f', 2)
                .arg(r.fit.verticalMedian / unit().meters, 0, 'f', 2)
                .arg(r.fit.used)
                .arg(r.fit.compared)
                .arg(unit().label));
      });
}

void MainWindow::exportTrajectoryTo(const QString& path, const Sampling& sampling, bool closed) {
  struct Written {
    std::size_t positions;
    std::vector<std::string> files, notes;
    std::vector<AuditFile> hashes;
  };
  inBackground<Written>(
      "Exporting " + path + " …",
      [map = map_, sampling, closed, p = path.toStdString()] {
        const Track t = trackOf(map, sampling);
        Written w{t.points.size(), writeTrack(t, p, map.units, closed), t.notes, {}};
        for (const auto& f : w.files) w.hashes.push_back(fingerprintFile(f));
        return w;
      },
      [this](Written w) {
        QStringList names;
        for (const auto& f : w.files) names << QString::fromStdString(f);
        QString text = "Exported " + names.join(" and ") + ": " + QLocale().toString(qulonglong(w.positions)) + " positions";
        for (const auto& n : w.notes) text += ". " + QString::fromStdString(n);
        statusBar()->showMessage(
            text + exported(QString("Path: %1 positions, ").arg(w.positions) + QString::fromStdString(describeFrame(map_)),
                            w.files, w.hashes));
      });
}

void MainWindow::setReference(Track track, const QString& name, const ReferenceSettings& settings, const QString& path) {
  reference_ = std::move(track);
  referencePath_ = path;
  referenceName_ = name;
  referenceSettings_ = settings;
  placed_.reset();
  trajectoryDock_->show();
  showReference();
  if (comparison_) trajectory_->setGraph(TrajectoryPanel::Graph::Difference);
}

void MainWindow::importReferenceFrom(const QString& path, const ReferenceSettings& settings) {
  if (map_.trajectory.empty()) return;
  using Result = std::pair<Track, ReferenceSettings>;
  inBackground<Result>(
      "Reading " + path + " …",
      [p = path.toStdString(), s = settings, map = map_]() mutable {
        Track t = readTrack(p, s.file);
        const double begin = map.trajectory.front().time, end = map.trajectory.back().time;
        if (s.findOffset) {
          const TimeOffset o = findTimeOffset(map, t, s.lever);
          if (!o.certain)
            throw std::runtime_error(
                "The time offset cannot be told from the shapes of the two paths. Type it instead, or leave it at 0.");
          s.timeOffset = o.seconds;
        }
        referenceFor(map, t, {s.timeOffset, 5});  // throws if it cannot belong to this map
        useUnixTime(t, (begin + end) / 2 - s.timeOffset);
        for (auto& q : t.points) q.time += s.timeOffset;
        return Result{std::move(t), s};
      },
      [this, path, found = settings.findOffset](Result r) {
        setReference(std::move(r.first), QFileInfo(path).fileName(), r.second, path);
        statusBar()->showMessage("Imported " + path +
                                 (found ? QString(". Time offset found: %1 s").arg(r.second.timeOffset, 0, 'f', 3) : ""));
      });
}

QString MainWindow::gpsName() const { return "GPS of " + QFileInfo(bagPath_).fileName(); }

void MainWindow::useGpsAsReference() {
  if (busy_ || !bag_ || map_.trajectory.empty()) return;
  try {
    Track t = trackOf(bag_->fixes);
    referenceFor(map_, t);
    ReferenceSettings s;
    s.lever = antenna_;
    setReference(std::move(t), gpsName(), s, {});
  } catch (const std::exception& e) {
    statusBar()->showMessage(e.what());
    emit failed(e.what());
    return;
  }
  updateControls();
  redraw();
  emit finished();
}

void MainWindow::clearReference() {
  if (busy_) return;
  reference_.reset(), placed_.reset(), comparison_.reset();
  referenceName_.clear();
  showReference();
  updateControls();
  redraw();
}

void MainWindow::showReference() {
  comparison_.reset();
  QString why;
  std::vector<TrajectoryPoint> line;
  if (reference_ && !map_.trajectory.empty()) {
    try {
      const std::pair<double, double> times{map_.trajectory.front().time, map_.trajectory.back().time};
      if (!placed_ || placedOrigin_ != map_.origin || placedSystem_ != map_.epsg || placedTimes_ != times) {
        placed_.reset();
        placed_ = referenceFor(map_, *reference_);
        placedOrigin_ = map_.origin, placedSystem_ = map_.epsg, placedTimes_ = times;
      }
      comparison_ = compare(map_, *placed_, {referenceSettings_.lever, false});
      const std::size_t every = placed_->points.size() / 50000 + 1;
      for (std::size_t i = 0; i < placed_->points.size(); i += every)
        line.push_back({placed_->points[i].time, placed_->points[i].position});
      if (!placed_->placed) line = fitTrack(line, map_.trajectory);
    } catch (const std::exception& e) {
      why = e.what();
    }
  }
  scene_.setLine(Layer::Reference, line);
  scene_.setMarker({});
  trajectory_->show(map_, comparison_ ? &*comparison_ : nullptr, placed_ ? &*placed_ : nullptr, referenceName_, why);
  trajectory_->setSelection(selection_);
}

void MainWindow::showProfile() {
  const auto& now = map_.trajectory;
  if (!now.empty() && map_.unadjusted.size() == now.size()) before_ = PathBefore{map_.unadjusted, map_.origin};
  TrajectoryPanel::Profile p;
  p.control = controlHeights(map_);
  p.name = before_ ? (map_.unadjusted.empty() ? "Final, edited" : "Final adjusted") : edited_ ? "Edited path" : "Path";
  std::optional<PathShift> shift;
  if (before_)
    p.nameBefore = "Before Adjust", shift = pathShift(before_->path, before_->origin, now, map_.origin);
  else if (edited_)
    p.nameBefore = "As opened", shift = pathShift(original_.trajectory, original_.origin, now, map_.origin);
  if (shift) {
    if (shift->startsJoined) p.nameBefore += ", moved to the same start";
    p.before.assign(now.size(), std::numeric_limits<double>::quiet_NaN());
    for (std::size_t i = 0; i < shift->keyframe.size(); ++i) p.before[shift->keyframe[i]] = shift->before[i].z();
  }
  trajectory_->setProfile(std::move(p));
}

void MainWindow::dragProfile(const std::vector<double>& rise, const QString& setTo, bool done) {
  if (busy_ || rise.size() != map_.trajectory.size()) return;
  if (done) return raiseProfile(rise, setTo);
  // The map points follow once the grip is let go.
  auto path = map_.trajectory;
  for (std::size_t k = 0; k < path.size(); ++k) path[k].position.z() += rise[k];
  scene_.setLine(Layer::Path, path);
  redraw();
}

void MainWindow::raiseProfile(const std::vector<double>& rise, const QString& setTo) {
  if (busy_ || rise.size() != map_.trajectory.size() || map_.sizes.empty()) return;
  double most = 0;
  for (const double r : rise)
    if (std::abs(r) > std::abs(most)) most = r;
  if (most == 0) {
    scene_.setLine(Layer::Path, map_.trajectory);
    updateControls();
    return redraw();
  }
  const LengthUnit u = unit();
  QString done = QString("%1 the path by up to %2 %3")
                     .arg(most > 0 ? "Raised" : "Lowered")
                     .arg(std::abs(most) / u.meters, 0, 'f', 3)
                     .arg(u.label);
  if (!setTo.isEmpty()) done += ", to the surveyed height of " + setTo;
  done += ". Undo goes back.";
  if (const auto apart = loopApart(map_, rise))
    done += QString(" Careful: positions %1 and %2 are at the same place, and are now %3 %4 further apart in height.")
                .arg(apart->loop.before)
                .arg(apart->loop.now)
                .arg(apart->meters / u.meters, 0, 'f', 3)
                .arg(u.label);
  changePath(
      "Changing the heights …", [map = map_, rise, name = setTo.toStdString()] { return raiseHeights(map, rise, name); }, done,
      selection_, "heights",
      setTo.isEmpty() ? "With a grip in the height graph"
                      : "With a grip in the height graph, set to the surveyed height of " + setTo);
}

void MainWindow::pointAt(int position) {
  if (run_state_) return;  // the scene shows the growing map, and the graph the one before
  if (position < 0 || std::size_t(position) >= map_.trajectory.size())
    scene_.isEditor() ? showNode() : scene_.setMarker({});
  else
    scene_.setMarker(map_.trajectory[std::size_t(position)].position);
  redraw();
}

void MainWindow::correctPath(double sigma) {
  if (busy_ || !reference_ || map_.sizes.empty()) return;
  using Result = std::pair<Corrected, std::vector<AuditFile>>;
  inBackground<Result>(
      "Correcting the path …",
      [map = map_, t = *reference_, o = CorrectOptions{referenceSettings_.lever, 0, sigma, 0},
       file = (referencePath_.isEmpty() ? bagPath_ : referencePath_).toStdString()] {
        auto files = std::async(std::launch::async, [&] { return fingerprint(file); });
        Corrected c = correct(map, t, o);
        return Result{std::move(c), files.get()};
      },
      [this](Result result) {
        Corrected& c = result.first;
        const std::string details = describe(c);
        remember();
        base_ = map_ = std::move(c.map);
        errors_.clear();
        doubt_.reset();
        adjusted_ = false;
        edited_ = unsaved_ = true;
        note("reference", QString::fromStdString(details), std::move(result.second));
        showMap(true);
        afterCorrection(ShiftSince::LastChange);
        statusBar()->showMessage(
            QString("Corrected: the path moved by up to %1 %2, with %3 positions of the reference%4. Undo goes back.")
                .arg(c.largestMove / unit().meters, 0, 'f', 3)
                .arg(unit().label)
                .arg(c.used)
                .arg(c.rejected ? QString("; %1 contradicted the rest and were left out").arg(c.rejected) : ""));
      });
}

void MainWindow::exportLandmarksTo(const QString& path) {
  inBackground<AuditFile>(
      "Exporting " + path + " …",
      [map = map_, p = path.toStdString()] {
        writeLandmarks(map, p, unitOf(map.units, map.epsg).meters);
        return fingerprintFile(p);
      },
      [this, path](const AuditFile& file) {
        statusBar()->showMessage(
            "Exported " + path +
            exported("Landmarks, " + QString::fromStdString(describeFrame(map_)), {path.toStdString()}, {file}));
      });
}

void MainWindow::exportControlLinesTo(const QString& path) {
  using Written = std::pair<ControlLines, AuditFile>;
  inBackground<Written>(
      "Exporting " + path + " …",
      [map = map_, p = path.toStdString()] {
        const ControlLines n = writeControlLines(map, p);
        return Written{n, fingerprintFile(p)};
      },
      [this, path](const Written& w) {
        const ControlLines& n = w.first;
        const QString left =
            exported("Control and lead lines, " + QString::fromStdString(describeFrame(map_)), {path.toStdString()}, {w.second});
        statusBar()->showMessage(QString("Exported %1: %2 lead lines, %3 differences, %4 loop closures.%5")
                                     .arg(path)
                                     .arg(n.leads)
                                     .arg(n.differences)
                                     .arg(n.loops)
                                     .arg(n.preview ? " The differences are what Adjust map is going to correct."
                                          : n.leads > 0 && n.differences == 0
                                              ? " For differences, place at least two control points with surveyed coordinates."
                                              : "") +
                                 left);
      });
}

void MainWindow::exportPointErrorsTo(const QString& path) {
  inBackground<AuditFile>(
      "Exporting " + path + " …",
      [map = map_, p = path.toStdString()] {
        writePointErrors(map, p);
        return fingerprintFile(p);
      },
      [this, path](const AuditFile& file) {
        statusBar()->showMessage("Exported " + path + exported("Errors at surveyed points", {path.toStdString()}, {file}));
      });
}

namespace {
// What the recording holds beside the settings, in the map folder. The map is saved without it if it cannot be written.
void keepRosTopics(const std::string& text, const std::string& folder) {
  if (text.empty()) return;
  try {
    writeRosTopicsText(text, folder);
  } catch (const std::exception&) {
  }
}
// The settings the map was made with, if it knows them, in the map folder; plugins/report-config. Nor does this stop a save.
void keepRunConfig(const Map& map, const std::string& folder) {
  try {
    writeRunConfig(map, folder);
  } catch (const std::exception&) {
  }
}
}  // namespace

void MainWindow::saveMapTo(const QString& folder) {
  if (map_.las) return;  // only looked at; and only part of it may be loaded
  inBackground<AuditTrail>(
      "Saving " + folder + " …",
      [map = withTrail(), p = folder.toStdString(), topics = madeFrom_.isEmpty() ? std::string() : madeTopics_] {
        AuditTrail trail = saveMap(map, p);
        keepRosTopics(topics, p);
        keepRunConfig(map, p);
        return trail;
      },
      [this, folder](AuditTrail trail) {
        trail_ = std::move(trail);
        saved(folder, "Saved " + folder);
      });
}

void MainWindow::save() {
  if (busy_ || !map_.cloud) return;
  if (folder_.isEmpty()) return chooseSave();
  inBackground<AuditTrail>(
      "Saving " + folder_ + " …",
      [map = withTrail(), p = folder_.toStdString(), topics = madeFrom_.isEmpty() ? std::string() : madeTopics_] {
        AuditTrail trail = replaceMap(map, p);
        keepRosTopics(topics, p);
        keepRunConfig(map, p);
        return trail;
      },
      [this, folder = folder_](AuditTrail trail) {
        trail_ = std::move(trail);
        saved(folder, "Saved " + folder + ". The version before is in its subfolder previous-version.");
      });
}

void MainWindow::saved(const QString& folder, const QString& message) {
  unsaved_ = false;
  folder_ = folder;
  title_ = QFileInfo(folder).fileName();
  showInfo();
  const std::size_t open = withoutReason(trail_).size();
  statusBar()->showMessage(message + (open == 0 ? ""
                                                : QString(". Without a reason yet: %1 edited by hand, see Tools → Audit trail.")
                                                      .arg(open == 1 ? "1 step" : QString("%1 steps").arg(open))));
  trailChanged();
}

void MainWindow::closeMap() {
  if (busy_ || !map_.cloud) return;
  if (scene_.view() == View::Fpv) setView(View::Perspective);
  setMap({}, {}, false);
  updateControls();
  redraw();
  statusBar()->showMessage("Closed the map. Open a map or import a bag in the File menu.");
}

void MainWindow::changeLandmarks(const std::function<void(std::vector<Landmark>&)>& change, const QString& file) {
  if (busy_) return;
  try {
    if (map_.sizes.empty())
      throw std::runtime_error("process the bag again to use landmarks: this map does not record its scans");
    const auto surveyed = [](const std::vector<Landmark>& all) {
      return std::any_of(all.begin(), all.end(), [](const Landmark& l) { return l.surveyed.has_value(); });
    };
    auto landmarks = map_.landmarks;
    const bool had = surveyed(landmarks);
    change(landmarks);
    const bool gone = had && !surveyed(landmarks);
    auto files = file.isEmpty() ? std::vector<AuditFile>{} : fingerprint(file.toStdString());
    remember();
    map_.landmarks = std::move(landmarks);
    note("landmarks", QString::fromStdString(describeLandmarkChange(undo_.back().map, map_)), std::move(files), false);
    if (gone) useUnits(unitsOfSystem(map_.epsg));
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

namespace {
// Without a height any more, a point that corrected only that becomes a check point.
void setPosition(Landmark& l, const std::optional<Eigen::Vector3d>& surveyed, bool hasHeight) {
  l.surveyed = surveyed, l.hasHeight = hasHeight;
  setCorrections(l, !l.check && l.horizontal, !l.check && l.vertical);
}
}  // namespace

void MainWindow::addLandmark(std::size_t point, const QString& name, const std::optional<Eigen::Vector3d>& surveyed,
                             bool hasHeight, Units stated) {
  placeLandmark([&] { return sightingOf(map_, point); }, name, surveyed, hasHeight, stated);
}

void MainWindow::placeLandmark(const std::function<Sighting()>& where, const QString& name,
                               const std::optional<Eigen::Vector3d>& surveyed, bool hasHeight, Units stated) {
  bool done = false;
  changeLandmarks([&](std::vector<Landmark>& all) {
    const std::string n = name.trimmed().toStdString();
    checkLandmarkName(n);
    const Sighting seen = where();
    auto l = std::find_if(all.begin(), all.end(), [&](const Landmark& o) { return o.name == n; });
    if (l == all.end()) l = all.insert(l, {n, {}, {}});
    l->seen.push_back(seen);
    if (surveyed) setPosition(*l, surveyed, hasHeight);
    l->used = false;
    done = true;
  });
  if (done && surveyed && stated != Units::System) useUnits(stated);
}

void MainWindow::setSurveyed(int landmark, const std::optional<Eigen::Vector3d>& surveyed, bool hasHeight, Units stated) {
  bool done = false;
  changeLandmarks([&](std::vector<Landmark>& all) {
    setPosition(all.at(landmark), surveyed, hasHeight);
    all.at(landmark).used = false;
    done = true;
  });
  if (done && surveyed && stated != Units::System) useUnits(stated);
}
bool MainWindow::mayStateUnit(int landmark) const {
  if (map_.las || map_.epsg != 0) return false;
  for (std::size_t i = 0; i < map_.landmarks.size(); ++i)
    if (int(i) != landmark && map_.landmarks[i].surveyed) return false;
  return true;
}

void MainWindow::setCorrections(int landmark, bool horizontal, bool height) {
  changeLandmarks([&](std::vector<Landmark>& all) { lio_sam_offline::setCorrections(all.at(landmark), horizontal, height); });
}

void MainWindow::setCheck(int landmark, bool check) {
  changeLandmarks([&](std::vector<Landmark>& all) { lio_sam_offline::setCorrections(all.at(landmark), !check, !check); });
}

void MainWindow::removeLandmark(int landmark) {
  changeLandmarks([&](std::vector<Landmark>& all) {
    all.at(landmark);
    all.erase(all.begin() + landmark);
  });
}

void MainWindow::importLandmarksFrom(const QString& path, int epsg, Units units) {
  int system = map_.epsg;
  std::optional<Units> stated;  // set if the file was read
  changeLandmarks(
      [&](std::vector<Landmark>& all) {
        Map with;  // without the points
        with.landmarks = all, with.origin = map_.origin, with.epsg = map_.epsg;
        importControl(with, path.toStdString(), epsg, units);
        all = std::move(with.landmarks);
        system = with.epsg, stated = with.units;
      },
      path);
  if (!stated) return;
  const bool named = system != map_.epsg;
  map_.epsg = system;
  useUnits(*stated);
  if (!named) return;
  note("system", "The coordinates of the control file are in EPSG:" + QString::number(system), {}, false);
  showMap(false);
  updateControls();
  redraw();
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
        QString details = QString::fromStdString(describe(a));
        if (r.second)
          details += QString(" Doubtful: %1, %2 from where the others put it")
                         .arg(QString::fromStdString(r.second->name))
                         .arg(QString::fromStdString(lengthText(r.second->distance, unit(), 4)));
        doubt_ = std::move(r.second);
        const int named = map_.epsg;  // if only the user could say it
        map_ = std::move(a.map);
        if (map_.epsg == 0 && map_.origin) map_.epsg = named;
        errors_ = std::move(a.errors);
        adjusted_ = unsaved_ = true;
        note("adjust", details);
        showMap(true);
        afterCorrection(ShiftSince::Adjust);
        statusBar()->showMessage(
            QString("Adjusted: the path moved by up to %1 %2").arg(a.largestMove / unit().meters, 0, 'f', 2).arg(unit().label));
      });
}

void MainWindow::moveWholeMap() {
  inBackground<WholeMove>(
      "Moving the whole map …", [map = map_] { return moveToControl(map); },
      [this](WholeMove m) {
        const QString details = QString::fromStdString(describe(m));
        remember();
        const LengthUnit u = unit();
        const auto meters = [&](double v, int digits = 3) { return QString::number(v / u.meters, 'f', digits); };
        const bool placed = map_.origin.has_value();
        base_ = map_ = std::move(m.map);
        errors_.clear();
        double worst = 0;
        std::size_t points = 0;
        for (const auto& p : m.points) {
          const auto length = [&](const Eigen::Vector3d& off) {
            const bool all = !p.horizontal && !p.height;  // a check point
            return std::hypot(all || p.horizontal ? off.head<2>().norm() : 0, all || p.height ? off.z() : 0);
          };
          if (p.horizontal || p.height) worst = std::max(worst, length(p.after)), ++points;
          if (p.before) errors_.push_back({p.name, length(*p.before), length(p.after)});
        }
        unsaved_ = true;
        note("move-whole", details);
        showMap(true);
        afterCorrection(ShiftSince::LastChange);
        QString text = placed ? QString("The whole map was shifted by %1 %2, height %3 %2")
                                        .arg(meters(m.shift.head<2>().norm()), u.label, meters(m.shift.z())) +
                                    (m.turned ? QString(", and turned by %1°").arg(m.turn * 180 / M_PI, 0, 'f', 3) : QString())
                              : QString("The whole map now has the coordinates of its control points");
        text += QString(". Left at %1 control point%2: up to %3 %4.")
                    .arg(points)
                    .arg(points == 1 ? "" : "s")
                    .arg(meters(worst), u.label);
        if (m.farEnd > kFarEndNoticeable)
          text += QString(" The points are close together for this path: %1 %3 at one of them means %2 %3 at the far end.")
                      .arg(meters(0.05, 2), meters(m.farEnd, 2), u.label);
        statusBar()->showMessage(text);
      });
}

void MainWindow::resetMap() {
  if (busy_ || !canReset()) return;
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
  // Without a system of its own, the map keeps that of the surveyed coordinates.
  const int system = map_.epsg;
  const bool surveyed = std::any_of(landmarks.begin(), landmarks.end(), [](const Landmark& l) { return l.surveyed.has_value(); });
  if (original_.unadjusted.empty())
    for (auto& l : landmarks) l.used = false;
  const Units units = map_.units;
  map_ = original_;
  map_.landmarks = std::move(landmarks);
  if (surveyed) map_.units = units;
  if (!map_.origin && surveyed) map_.epsg = system;
  base_ = map_;
  errors_.clear();
  doubt_.reset();
  before_.reset();
  adjusted_ = edited_ = false;
  selection_.reset();
  note("reset", "Back to the map as it was opened, with the landmarks as they are now");
  showMap(true);
  updateControls();
  redraw();
  statusBar()->showMessage("Showing the map as opened");
  emit finished();
}

void MainWindow::remember() {
  constexpr std::size_t kMostSteps = 10, kMostBytes = std::size_t{2} << 30;
  undo_.push_back({map_, base_, errors_, doubt_, adjusted_, edited_, before_, trail_.lines.size()});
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
  // An inserted node changes the path and no point of the cloud.
  const bool resized = s.map.trajectory.size() != map_.trajectory.size();
  const bool elsewhere = s.map.origin != map_.origin, moved = s.map.cloud != map_.cloud || s.map.epsg != map_.epsg || resized;
  if (resized) selection_.reset();
  Map gone = std::move(map_);
  map_ = std::move(s.map);
  base_ = std::move(s.base);
  errors_ = std::move(s.errors);
  doubt_ = std::move(s.doubt);
  adjusted_ = s.adjusted;
  edited_ = s.edited;
  before_ = std::move(s.before);
  unsaved_ = true;
  record(trail_, {"undo", "", "", operatorName().toStdString(), {}, {s.steps + 1}}, &gone, &map_);
  trailChanged();
  reasons_->ask(reasons_->isHidden() ? std::vector<std::size_t>{} : withoutReason(trail_));
  if (moved)
    showMap(elsewhere);
  else
    showLandmarks(), showInfo();  // the unit may be another again
  updateControls();
  redraw();
  statusBar()->showMessage("Undone");
  emit finished();
}

bool MainWindow::eventFilter(QObject* object, QEvent* event) {
  if (object == view_ && (event->type() == QEvent::Resize || event->type() == QEvent::Show)) {
    viewBar_->adjustSize();
    viewBar_->move((view_->width() - viewBar_->width()) / 2, 8);
    showRide();
  }
  if (object == view_ && event->type() == QEvent::KeyPress && rideKey(static_cast<QKeyEvent*>(event)->key())) return true;
  return QMainWindow::eventFilter(object, event);
}

void MainWindow::setView(View view) {
  if (scene_.isEditor() && view != View::Top) setEditor(false);
  if (measuring_ && !solid_ && view != View::Top) setMeasuring(false);
  if (view != View::Top) setDrawingArea(false);
  if (view != View::Top) snapMarker_->show({});
  (view == View::Top ? view2d_ : view3d_)->setChecked(true);
  scene_.setView(view);
  viewButtons_[int(scene_.view())]->setChecked(true);  // FPV needs a path
  if (scene_.view() != View::Fpv) play_->setChecked(false);
  showRide();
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

void MainWindow::followUnit() {
  const LengthUnit u = unit();
  measure_->setUnit(u);
  path_->setUnit(u);
  nodes_->setUnit(u);
  play_->setToolTip("Travel along the path at " + QString::fromStdString(lengthText(5, u, u.meters == 1 ? 0 : 1)) + "/s");
  for (auto* box : {sliceFrom_, sliceTo_}) {
    const QSignalBlocker quiet(box);
    const double meters = box->value() * sliceUnit_;
    box->setSuffix(QString(" ") + u.label);
    box->setValue(meters / u.meters);
  }
  sliceUnit_ = u.meters;
}

void MainWindow::showSlice() {
  const bool on = scene_.isFlat() && slice_->isChecked();
  if (on)
    scene_.setSlice(std::pair{float(sliceFrom_->value() * sliceUnit_), float(sliceTo_->value() * sliceUnit_)});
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
  trajectory_->setSelection(selection_);
  if (selection_ && !busy_)
    scene_.setHandles(middleOf(map_, *selection_));
  else
    scene_.setHandles({});
  showNode();  // which marks its place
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

void MainWindow::changePath(const QString& what, std::function<Map()> work, const QString& done, std::optional<Stretch> selected,
                            const QString& step, const QString& details, bool shapes) {
  inBackground<Map>(what, std::move(work), [this, done, selected, step, details, shapes](Map map) {
    remember();
    base_ = map_ = std::move(map);
    if (shapes) errors_.clear(), doubt_.reset(), adjusted_ = false, edited_ = true;
    unsaved_ = true;
    selection_ = selected;
    note(step, details);
    reasons_->ask(withoutReason(trail_));
    path_->showChange({});
    showMap(false);
    statusBar()->showMessage(done);
  });
}

void MainWindow::note(const QString& step, const QString& details, std::vector<AuditFile> files, bool path) {
  record(trail_, {step.toStdString(), details.toStdString(), "", operatorName().toStdString(), std::move(files), {}},
         path ? &undo_.back().map : nullptr, path ? &map_ : nullptr);
  unsaved_ = true;
  trailChanged();
}

QString MainWindow::exported(const QString& details, const std::vector<std::string>& paths, std::vector<AuditFile> files,
                             const QString& step) {
  if (step == "export")
    for (const auto& p : paths) {
      const QString path = QFileInfo(QString::fromStdString(p)).absoluteFilePath();
      if (!exports_.contains(path)) exports_ << path;
    }
  if (!map_.cloud) return {};
  record(trail_, {step.toStdString(), details.toStdString(), "", operatorName().toStdString(), std::move(files), {}});
  // Nothing in the map changed. If that is saved, only its trail has to be, and that can be done at once.
  std::string problem;
  if (!unsaved_ && !folder_.isEmpty()) problem = addToFolder(trail_, folder_.toStdString());
  if (!problem.empty()) unsaved_ = true;
  trailChanged();
  if (!unsaved_) return {};
  return ". Save the map to keep this in its audit trail" + (problem.empty() ? "" : ": " + QString::fromStdString(problem));
}

void MainWindow::sealTo(const QString& path, const Signer& signer, const QStringList& files) {
  struct Made {
    Sealed sealed;
    std::vector<std::string> notes;
  };
  std::vector<std::string> list;
  for (const auto& f : files) list.push_back(f.toStdString());
  inBackground<Made>(
      "Writing " + path + " …",
      [signer, list, p = path.toStdString(), map = map_.cloud ? title_.toStdString() : "",
       trail = map_.cloud ? trail_ : AuditTrail{}] {
        Made m{sealFiles(signer, list, p, map, trail), {}};
        m.notes = notAsExported(trail, m.sealed.files);
        return m;
      },
      [this, path](const Made& m) {
        std::vector<AuditFile> named = {m.sealed.signature};
        named.insert(named.end(), m.sealed.files.begin(), m.sealed.files.end());
        const QString left =
            exported("Signature file " + QString::fromStdString(m.sealed.signature.name) +
                         ", first below, and the files that it lists. Sealed only once its page is signed by hand",
                     {}, named, "seal");
        QString text =
            "Wrote " + path + ". Now print, sign, date and seal " + QFileInfo(QString::fromStdString(m.sealed.page)).fileName();
        for (const auto& n : m.notes) text += ". Careful: " + QString::fromStdString(n).chopped(1);
        statusBar()->showMessage(text + left);
      });
}

void MainWindow::chooseSeal() {
  if (busy_) return;
  SealDialog dialog(exports_, QString::fromStdString(details_.surveyor), this);
  if (dialog.exec() != QDialog::Accepted) return;
  QFileDialog file(this, "Save signature file: beside the files, if you can", "signature-file.txt", "Signature file (*.txt)");
  file.setAcceptMode(QFileDialog::AcceptSave);
  file.setDefaultSuffix("txt");
  file.setDirectory(QFileInfo(dialog.files().first()).absolutePath());
  file.selectFile("signature-file.txt");
  if (file.exec() != QDialog::Accepted) return;
  const QString path = file.selectedFiles().first();
  // Shows the page to print once it is written.
  auto* once = new QObject(this);
  connect(this, &MainWindow::finished, once, [once, path] {
    once->deleteLater();
    const QFileInfo f(path);
    QDesktopServices::openUrl(QUrl::fromLocalFile(f.absolutePath() + "/" + f.completeBaseName() + "-to-sign.html"));
  });
  connect(this, &MainWindow::failed, once, &QObject::deleteLater);
  sealTo(path, dialog.signer(), dialog.files());
}

void MainWindow::checkSealAt(const QString& path) {
  inBackground<SealCheck>(
      "Checking " + path + " …", [p = path.toStdString()] { return checkSeal(p); },
      [this, path](const SealCheck& c) {
        const bool good = c.problems.empty();
        const QString text = good ? QString("Every listed file is as it was: %1").arg(c.files.size())
                                  : "Careful: " + QString::fromStdString(c.problems[0]);
        statusBar()->showMessage(text);
        const auto shown = [](const std::string& s) { return QString::fromStdString(s).toHtmlEscaped(); };
        QString more = "<p>" + shown(c.name) + ", PSM number " + shown(c.psm) + "<br>" + shown(c.description) + "</p>";
        for (const auto& p : c.problems) more += "<p><b>" + shown(p) + "</b></p>";
        more +=
            "<p>The files are sealed only if this SHA-256 of the signature file is also the one on the signed page:</p><p><code>";
        for (std::size_t i = 0; i < c.sha256.size(); i += 8) more += shown(c.sha256.substr(i, 8)) + " ";
        auto* box = new QMessageBox(good ? QMessageBox::Information : QMessageBox::Warning, "Check sealed files",
                                    good ? text : "Not every listed file is as it was", QMessageBox::Ok, this);
        box->setObjectName("sealResult");
        box->setAttribute(Qt::WA_DeleteOnClose);
        box->setTextFormat(Qt::RichText);
        box->setInformativeText(more + "</code></p>");
        box->setTextInteractionFlags(Qt::TextSelectableByMouse);
        box->open();
      });
}

void MainWindow::chooseSealCheck() {
  if (busy_) return;
  const auto path = QFileDialog::getOpenFileName(this, "Choose the signature file, with the files that it lists beside it", {},
                                                 "Signature files (*.txt)");
  if (!path.isEmpty()) checkSealAt(path);
}

void MainWindow::trailChanged() {
  updateGuide();
  if (audit_ && audit_->isVisible()) audit_->show(trail_, !unsaved_ && !folder_.isEmpty(), unit());
}

Map MainWindow::withTrail() const {
  Map out = map_;
  out.audit = trail_;
  return out;
}

void MainWindow::giveReason(const QString& reason, const std::vector<std::size_t>& steps) {
  if (busy_ || !map_.cloud || steps.empty()) return;
  record(trail_, {"reason", "", reason.toStdString(), operatorName().toStdString(), {}, steps});
  unsaved_ = true;
  reasons_->ask({});
  trailChanged();
  updateControls();
  statusBar()->showMessage("The reason is in the audit trail. Save the map to keep it.");
}

void MainWindow::showTrail() {
  if (!audit_) {
    audit_ = new AuditWindow(this);
    connect(audit_, &AuditWindow::reasonGiven, this, &MainWindow::giveReason);
    connect(audit_, &AuditWindow::checkAsked, this, &MainWindow::checkSavedFiles);
    connect(audit_, &AuditWindow::exportAsked, this, &MainWindow::chooseTrailExport);
  }
  audit_->QDialog::show();
  audit_->raise();
  trailChanged();
}

void MainWindow::checkSavedFiles() {
  if (busy_ || folder_.isEmpty()) return;
  inBackground<std::vector<std::string>>(
      "Checking " + folder_ + " …", [trail = trail_, p = folder_.toStdString()] { return checkFiles(trail, p); },
      [this](std::vector<std::string> problems) {
        if (audit_) audit_->setFileCheck(problems);
        statusBar()->showMessage(problems.empty() ? "The files of the map are those that were saved"
                                                  : "Careful: " + QString::fromStdString(problems[0]));
      });
}

void MainWindow::exportTrailTo(const QString& path) {
  inBackground<bool>(
      "Writing " + path + " …",
      [trail = trail_, u = unit(), name = title_.toStdString(), p = path.toStdString(),
       folder = unsaved_ ? "" : folder_.toStdString()] {
        auto problems = checkTrail(trail);
        if (!folder.empty())
          for (auto& x : checkFiles(trail, folder)) problems.push_back(std::move(x));
        return exportTrail(trail, name, problems, !folder.empty(), p, u), true;
      },
      [this, path](bool) { statusBar()->showMessage("Wrote " + path); });
}

void MainWindow::chooseTrailExport() {
  QFileDialog dialog(audit_, "Export audit trail", "audit-trail.html",
                     "Web page, to read and print (*.html);;The trail itself (*.csv)");
  dialog.setAcceptMode(QFileDialog::AcceptSave);
  dialog.setDefaultSuffix("html");
  connect(&dialog, &QFileDialog::filterSelected, &dialog,
          [&](const QString& f) { dialog.setDefaultSuffix(f.contains("csv") ? "csv" : "html"); });
  if (dialog.exec() == QDialog::Accepted) exportTrailTo(dialog.selectedFiles().first());
}

namespace {
QString threeOf(const Eigen::Vector3d& v, int digits) {
  return QString("%1, %2, %3").arg(v.x(), 0, 'f', digits).arg(v.y(), 0, 'f', digits).arg(v.z(), 0, 'f', digits);
}
}  // namespace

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
      "Moved. Undo goes back.", selection_, "edit",
      QString(
          "Positions %1 to %2 shifted by %3 %6 and turned by %4 degrees, along the axes of the map, fading out over %5 of path "
          "on each side")
          .arg(selection_->first())
          .arg(selection_->last())
          .arg(threeOf(c.shift / unit().meters, 4), threeOf(c.turn * 180 / M_PI, 5))
          .arg(QString::fromStdString(lengthText(fade, unit(), 2)))
          .arg(unit().label));
}

void MainWindow::smoothSelected(double meters) {
  if (busy_ || !selection_ || scene_.isFlat()) return;
  changePath(
      "Smoothing the stretch …", [map = map_, s = *selection_, meters] { return smoothStretch(map, s, meters); },
      "Smoothed. Undo goes back.", selection_, "smooth",
      QString("Positions %1 to %2, over %3 of path")
          .arg(selection_->first())
          .arg(selection_->last())
          .arg(QString::fromStdString(lengthText(meters, unit(), 2))));
}

void MainWindow::placePosition(std::size_t position, const Eigen::Vector3d& place, double fade) {
  if (busy_ || position >= map_.trajectory.size() || map_.sizes.empty()) return;
  const Eigen::Vector3d shift = place - map_.origin.value_or(Eigen::Vector3d::Zero()) - map_.trajectory[position].position;
  changePath(
      "Moving the position …",
      [map = map_, position, shift, fade] { return moveStretch(map, {position, position}, {shift, {0, 0, 0}}, fade); },
      QString("Moved position %1. Undo goes back.").arg(position), selection_, "edit",
      QString("Position %1 put at %2 by typing its coordinates, a shift of %3 %5, fading out over %4 of path on each side")
          .arg(position)
          .arg(threeOf(place / unit().meters, 4), threeOf(shift / unit().meters, 4))
          .arg(QString::fromStdString(lengthText(fade, unit(), 2)))
          .arg(unit().label));
}

void MainWindow::deleteSelected() {
  if (busy_ || !selection_) return;
  changePath(
      "Deleting the stretch …", [map = map_, s = *selection_] { return deleteStretch(map, s); }, "Deleted. Undo brings it back.",
      {}, "delete", QString("Positions %1 to %2, with their points").arg(selection_->first()).arg(selection_->last()));
}

void MainWindow::keyPressEvent(QKeyEvent* event) {
  if (rideKey(event->key())) return;
  if (measureKey(event->key())) return;
  if (areaKey(event->key())) return;
  if (event->key() != Qt::Key_Escape) return QMainWindow::keyPressEvent(event);
  landmarks_->stopPlacing();
  path_->stopSelecting();
}

void MainWindow::showMap(bool frame) {
  map_.cloud ? scene_.setMap(map_.cloud, heightsAbovePath(map_)) : scene_.setMap(MapCloud::Ptr(new MapCloud));
  if (measuredIn_ != map_.cloud) measure_->clear(), area_->clear();      // the map has moved from under them
  if (measuredIn_ != map_.cloud && lasLocalize_) lasLocalize_->close();  // its points were picked in another file
  measuredIn_ = map_.cloud;
  measure_->setOrigin(map_.origin);
  placeAreaTool();
  placeSlamLog();
  placeEdges();
  scene_.setLine(Layer::Path, map_.trajectory);
  showGps();
  showLandmarks();
  showReference();
  showProfile();
  showSelection();
  if (frame) scene_.frameAll();
  showInfo();
  showShift();
}

void MainWindow::showInfo() {
  if (!map_.cloud) return mapInfo_->setText("None open");
  if (map_.las) return showLasInfo();
  const QString title = title_ + (edited_ ? " (path edited)" : "") + (adjusted_ ? " (adjusted)" : "");
  const std::string gap = edited_ || adjusted_ ? "" : gapOf(map_, unit());
  mapInfo_->setText(QLocale(QLocale::English).toString(qulonglong(map_.cloud->size())) + " points\n" +
                    QString::number(map_.trajectory.size()) + " path positions\n" + title +
                    (map_.epsg ? QString("\n%1%2 (EPSG:%3)")
                                     .arg(map_.origin ? "" : "Control points in ", QString::fromStdString(crsName(map_.epsg)))
                                     .arg(map_.epsg)
                               : "") +
                    "\nIn " + unit().name + (map_.history.localized ? "\nLocalized: the last step is done" : "") +
                    (map_.misclosure.measured() ? "\n" + QString::fromStdString(describe(map_.misclosure, unit())) : "") +
                    (gap.empty() ? "" : "\n" + QString::fromStdString(gap)));
}

void MainWindow::showLandmarks() {
  std::vector<std::pair<std::string, Eigen::Vector3d>> marks;
  for (const auto& l : map_.landmarks)
    for (const auto& s : l.seen) marks.emplace_back(l.name, positionOf(map_, s));
  scene_.setLandmarks(marks);
  showTies(map_.trajectory);
  showNode();
  showScans();
  landmarks_->show(map_, errors_);
  if (trajectory_) showProfile();
  auto advice = coverageAdvice(map_);
  if (doubt_)
    advice.insert(advice.begin(),
                  {QString("Check %1: the other points put it %2 %4 from its surveyed position, where about %3 %4 is normal.")
                       .arg(QString::fromStdString(doubt_->name))
                       .arg(doubt_->distance / unit().meters, 0, 'f', 2)
                       .arg(doubt_->expected / unit().meters, 0, 'f', 2)
                       .arg(unit().label)
                       .toStdString(),
                   {}});
  if (doubt_)
    for (const auto& l : map_.landmarks)
      if (l.name == doubt_->name && !l.seen.empty()) advice.front().keyframe = l.seen[0].keyframe;
  landmarks_->showAdvice(advice);
}

void MainWindow::zoomToLandmark(int landmark, bool next) {
  if (landmark < 0 || std::size_t(landmark) >= map_.landmarks.size()) return;
  const Landmark& l = map_.landmarks[std::size_t(landmark)];
  const QString name = QString::fromStdString(l.name);
  if (!l.seen.empty()) {
    visit_ = next ? (visit_ + 1) % l.seen.size() : 0;
    scene_.zoomTo(positionOf(map_, l.seen[visit_]));
    statusBar()->showMessage(
        l.seen.size() == 1
            ? name
            : QString("%1, place %2 of %3. Click it again for the next.").arg(name).arg(visit_ + 1).arg(l.seen.size()));
  } else if (const auto placed = l.surveyed ? surveyPlacement(map_) : std::nullopt) {
    Eigen::Vector3d at = placed->inverse() * *l.surveyed;
    if (!l.hasHeight && !map_.trajectory.empty()) at.z() = map_.trajectory.front().position.z();
    scene_.zoomTo(at);
    statusBar()->showMessage(name + " is not placed yet. By its coordinates it should be about here.");
  } else {
    statusBar()->showMessage(name + " is not placed yet, so where it is in the map is not known: use Place landmark");
    return;
  }
  showRide();
  redraw();
}

void MainWindow::clicked(int x, int y) {
  if (busy_) return;
  if (pickingLasPoint()) return pickLasPoint(x, y);
  if (measuring_) return measureAt(x, y);
  if (drawingArea_) return area_->add(scene_.fromAbove(x, y));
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
      if (scene_.isEditor()) return selectNode(*at);
      showTime(map_.trajectory[*at]);
      statusBar()->showMessage(QString("Path position %1").arg(*at));
      trajectory_->setMarker(at);
      scene_.setMarker(map_.trajectory[*at].position);
      redraw();
    }
    return;
  }
  // Mouse positions are in device pixels, as is the picture.
  const auto object = objectAt(x, y);
  const auto point = object ? std::nullopt : scene_.pick(x, y);
  if (!object && !point) {
    statusBar()->showMessage("No map point there: click directly on a point, or zoom in");
    return;
  }
  const auto entry = askLandmark(this, map_.landmarks, nullptr, unit(), mayStateUnit(-1));
  if (!entry) return;
  const Units stated = entry->units.value_or(Units::System);
  if (!object) return addLandmark(*point, entry->name, entry->surveyed, entry->hasHeight, stated);
  placeLandmark([&] { return object->seen; }, entry->name, entry->surveyed, entry->hasHeight, stated);
}

void MainWindow::editLandmark(int landmark) {
  if (const auto entry = askLandmark(this, map_.landmarks, &map_.landmarks.at(landmark), unit(), mayStateUnit(landmark)))
    setSurveyed(landmark, entry->surveyed, entry->hasHeight, entry->units.value_or(Units::System));
}

bool MainWindow::mayDiscard(bool landmarksStay) {
  if (!unsaved_ && !run_state_) return true;
  QMessageBox box(QMessageBox::Question, run_state_ ? run_state_->what + " is running" : "Unsaved changes",
                  run_state_ ? QString("Stop it and discard the result?")
                  : landmarksStay
                      ? "The map has not been saved. Save it first? If this bag was recorded at the same time, its landmarks "
                        "are kept for the new map."
                      : "The map or its landmarks have changes that are not saved. Save them?",
                  QMessageBox::Discard | QMessageBox::Cancel, this);
  box.setObjectName("unsavedBox");
  if (!busy_) box.addButton(QMessageBox::Save);
  box.setDefaultButton(busy_ ? QMessageBox::Cancel : QMessageBox::Save);
  const int answer = box.exec();
  if (answer != QMessageBox::Save) return answer == QMessageBox::Discard;
  save();
  if (busy_) {
    QEventLoop wait;  // the window stays responsive, but busy
    connect(this, &MainWindow::finished, &wait, &QEventLoop::quit);
    connect(this, &MainWindow::failed, &wait, &QEventLoop::quit);
    wait.exec();
  }
  return !unsaved_;
}

void MainWindow::closeEvent(QCloseEvent* event) { event->setAccepted(mayDiscard()); }

void MainWindow::showRide() {
  const bool on = scene_.view() == View::Fpv;
  rideBar_->setVisible(on);
  if (!on) return;
  const QSignalBlocker quiet(rideSlider_);
  rideSlider_->setRange(0, int(scene_.pathSize()) - 1);
  rideSlider_->setValue(int(std::lround(scene_.along())));
  rideAt_->setText(QString("%1 of %2").arg(rideSlider_->value() + 1).arg(scene_.pathSize()));
  rideBar_->adjustSize();
  rideBar_->move((view_->width() - rideBar_->width()) / 2, view_->height() - rideBar_->height() - 8);
  if (!busy_ && std::size_t(rideSlider_->value()) < map_.trajectory.size())
    showTime(map_.trajectory[std::size_t(rideSlider_->value())]);
}

void MainWindow::play(bool on) {
  play_->setText(on ? "Pause" : "Play");
  if (!on) return rideTimer_->stop();
  if (scene_.along() >= double(scene_.pathSize()) - 1) scene_.setAlong(0);
  rideClock_.start();
  rideTimer_->start();
}

bool MainWindow::rideKey(int key) {
  if (scene_.view() != View::Fpv) return false;
  constexpr double kTurn = 0.1;  // radians
  switch (key) {
    case Qt::Key_Up:
    case Qt::Key_W: scene_.ride(1); break;
    case Qt::Key_Down:
    case Qt::Key_S: scene_.ride(-1); break;
    case Qt::Key_Left:
    case Qt::Key_A: scene_.look(kTurn, 0); break;
    case Qt::Key_Right:
    case Qt::Key_D: scene_.look(-kTurn, 0); break;
    case Qt::Key_Space: play_->toggle(); break;
    default: return false;
  }
  showRide();
  redraw();
  return true;
}

void MainWindow::redraw() {
  // QWidget::update() would only repaint the previous image.
  if (!view_->isVisible()) return;
  const bool twice = int(overlay_->addedText()) + int(snapMarker_->addedText()) + int(shiftOverlay_->addedText()) > 0;
  scene_.window()->Render();
  if (twice) scene_.window()->Render();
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
  updateTopics();
  updateConfig();
  for (auto* a : {import_, record_, openFolder_, openFile_, openLas_}) a->setEnabled(!busy_);
  // A LAS or LAZ file is only looked at and measured.
  const bool viewOnly = map_.las != nullptr;
  export_->setEnabled(!busy_ && map_.cloud && !viewOnly);
  landmarks_->setEnabled(!viewOnly);
  trajectory_->setEnabled(!viewOnly);
  path_->setEnabled(!viewOnly);
  sealAction_->setEnabled(!busy_), checkSealAction_->setEnabled(!busy_);
  run_->setEnabled(run_state_ || (!busy_ && bag_));
  run_->setText(run_state_ ? "Stop" : "Run");
  rebuild_->setEnabled(!busy_ && !map_.trajectory.empty());
  unitSource_->setText(QString::fromStdString(describeUnit(map_)));
  followUnit();
  undoAction_->setEnabled(!busy_ && !undo_.empty());
  cleanAction_->setEnabled(!busy_ && map_.cloud && !map_.sizes.empty() && !viewOnly);
  updateGuide();
  localizeLas_->setEnabled(!busy_ && map_.las);
  localize_->setEnabled(
      !busy_ && map_.cloud && !viewOnly &&
      std::count_if(map_.landmarks.begin(), map_.landmarks.end(), [](const Landmark& l) { return l.surveyed.has_value(); }) >= 2);
  for (auto* w : std::initializer_list<QWidget*>{slice_, sliceFrom_, sliceTo_}) w->setEnabled(scene_.isFlat());
  const bool recorded = !map_.sizes.empty();
  QString stretch = "Select a stretch of the path to move, turn or delete it.";
  if (map_.cloud && !recorded) stretch = "This map does not record its scans. Process the bag again to edit its path.";
  if (viewOnly) stretch = "A LAS or LAZ file is only looked at: there is no path to edit.";
  if (selection_) {
    double length = 0;
    for (std::size_t k = selection_->first(); k < selection_->last(); ++k)
      length += (map_.trajectory[k + 1].position - map_.trajectory[k].position).norm();
    stretch = QString("Positions %1 to %2, %3 of path. ")
                  .arg(selection_->first())
                  .arg(selection_->last())
                  .arg(QString::fromStdString(lengthText(length, unit(), 1))) +
              (scene_.isFlat() ? "2D: height and tilt stay as they are." : "3D: everything can change.") +
              QString("\nFrom %1 ns\nto %2 ns")
                  .arg(nanoseconds(map_.trajectory[selection_->first()]))
                  .arg(nanoseconds(map_.trajectory[selection_->last()]));
  }
  path_->setState(!busy_ && recorded, selection_.has_value(), scene_.isFlat(), stretch);
  if (busy_) scene_.setHandles({});
  if (!busy_ && selection_) scene_.setHandles(middleOf(map_, *selection_));
  viewButtons_[int(View::Fpv)]->setEnabled(scene_.pathSize() > 1);
  viewButtons_[int(scene_.view())]->setChecked(true);
  showRide();
  save_->setEnabled(!busy_ && map_.cloud && !map_.las && unsaved_);
  saveAs_->setEnabled(!busy_ && map_.cloud && !viewOnly);
  closeMap_->setEnabled(!busy_ && map_.cloud);
  save_->setToolTip(!map_.cloud ? "Ready once a map is open or Run has made one"
                    : !unsaved_ ? "Everything is saved"
                    : folder_.isEmpty()
                        ? "Save the map to a new folder"
                        : "Save to " + folder_ + ". The version before is kept in its subfolder previous-version.");
  saveButton_->setEnabled(save_->isEnabled());
  saveButton_->setToolTip(save_->toolTip());
  setWindowTitle((map_.cloud ? title_ + "[*] – " : QString()) + "LIO-SAM Offline Viewer " LIO_SAM_VERSION);
  setWindowModified(map_.cloud && unsaved_);
  report_->setEnabled(!busy_ && map_.trajectory.size() >= 2);
  georeference_->setEnabled(!busy_ && !map_.trajectory.empty() && bag_ && !bag_->fixes.empty());
  exportTrajectory_->setEnabled(!busy_ && !map_.trajectory.empty());
  exportLandmarks_->setEnabled(!busy_ && !map_.landmarks.empty());
  exportLines_->setEnabled(!busy_ && (!map_.loops.empty() || std::any_of(map_.landmarks.begin(), map_.landmarks.end(),
                                                                         [](const Landmark& l) { return !l.seen.empty(); })));
  exportErrors_->setEnabled(
      !busy_ && map_.origin &&
      std::any_of(map_.landmarks.begin(), map_.landmarks.end(), [](const Landmark& l) { return l.surveyed && !l.seen.empty(); }));
  QString noLandmarks;
  if (map_.cloud && !recorded)
    noLandmarks = "This map does not record which scan each point came from. Process the bag again to use landmarks.";
  if (viewOnly) noLandmarks = "A LAS or LAZ file is only looked at: landmarks cannot be placed in it.";
  landmarks_->setState(!busy_ && recorded, !map_.landmarks.empty(), canReset(), noLandmarks);
  trajectory_->setState(!busy_, recorded, bag_ && !bag_->fixes.empty(), reference_.has_value(),
                        comparison_ && reference_ && (reference_->frame != Track::Local || (map_.origin && map_.epsg == 0)));
  for (int i = 0; i < kLayers; ++i) {
    const auto layer = static_cast<Layer>(i);
    const bool shown = !scene_.isEditor() || layer == Layer::Path || layer == Layer::Landmarks;
    layers_[i]->setEnabled(shown && scene_.pointCount(layer) > 0);
  }
  editorAction_->setEnabled(!busy_ && !map_.trajectory.empty());
  editorAction_->setChecked(scene_.isEditor());
  areaAction_->setEnabled(!busy_ && map_.cloud);
  areaAction_->setChecked(drawingArea_);
  slamAction_->setEnabled(!busy_ && map_.slam);
  slamAction_->setChecked(slamDialog_ && slamDialog_->isVisible());
  edgesAction_->setEnabled(!busy_ && map_.cloud);
  edgesAction_->setChecked(!edges_.empty());
  measureAction_->setEnabled(!busy_ && map_.cloud);
  measureAction_->setChecked(measuring_ && !solid_);
  measure3Action_->setEnabled(!busy_ && map_.cloud);
  measure3Action_->setChecked(isMeasuring3d());
  shiftAction_->setEnabled(!busy_ && (shifting_ || shiftSince(ShiftSince::Adjust) || shiftSince(ShiftSince::LastChange) ||
                                      shiftSince(ShiftSince::Opened)));
  shiftAction_->setChecked(shifting_);
  nodes_->setUsable(!busy_ && recorded);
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

void MainWindow::chooseRecording() {
  RecordDialog dialog(QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation), this);
  if (dialog.exec() == QDialog::Accepted) importRecording(dialog.file(), dialog.model(), dialog.columns());
}

void MainWindow::importRecording(const QString& file, const QString& model, int columns) {
  const auto settings = [m = model.toStdString(), columns] {
    if (m.empty())
      throw std::runtime_error("There are no settings for this scanner yet. Import the recording with a settings file.");
    Config c = presetConfig(m);
    c.Horizon_SCAN = columns;
    return c;
  };
  importWith(file, settings, "Imported " + file + ". Run builds the map.");
}

void MainWindow::chooseBag() {
  const auto bag = QFileDialog::getOpenFileName(this, "Import bag: choose the recording, or any part of it", {},
                                                "Recordings (*.mcap *.db3 *.bag *.mcap.zstd *.db3.zstd *.bag.active)");
  if (bag.isEmpty()) return;
  const QStringList choices = importChoices();
  bool ok = false;
  const auto label = QInputDialog::getItem(this, "Import bag", "Which lidar recorded it?", choices, 0, false, &ok);
  if (!ok) return;
  if (label != choices.back()) return importBagChoosing(bag, label);
  const auto config = QFileDialog::getOpenFileName(this, "Import bag: choose its settings file", {}, "Settings (*.yaml *.yml)");
  if (!config.isEmpty()) importBagAt(bag, config);
}

namespace {

const char* const kLastUsed = "Settings I last used";

QString labelOf(const Preset& p) { return QString::fromStdString(p.label) + (p.name.rfind("mine/", 0) == 0 ? " (yours)" : ""); }

QString makeOf(SensorType type) {
  return type == SensorType::Livox ? "Livox" : type == SensorType::Ouster ? "Ouster" : "Velodyne";
}

}  // namespace

QStringList MainWindow::importChoices() const {
  QStringList out;
  if (const auto last = lastSettings())
    out << QString("%1 (%2, IMU %3)")
               .arg(kLastUsed, makeOf(last->sensor), QString::fromStdString(axesInWords(last->extrinsicRot)));
  for (const auto& p : presetsWithMine()) out << labelOf(p);
  out << "Other: use a settings file…";
  return out;
}

void MainWindow::importBagChoosing(const QString& bag, const QString& choice) {
  if (choice.startsWith(kLastUsed)) {
    const auto last = lastSettings();
    if (!last) {
      emit failed("The settings last used cannot be read any more: choose a lidar model.");
      return;
    }
    const auto settings = [b = bag.toStdString(), c = *last] {
      Config used = c;
      findTopics(b, used);
      return used;
    };
    return importWith(bag, settings, "Imported " + bag + " with the settings last used. Check them in Settings before Run.");
  }
  for (const auto& p : presetsWithMine())
    if (choice == labelOf(p)) return importBagFrom(bag, QString::fromStdString(p.name));
  emit failed("There is no sensor model called " + choice + ".");
}

void MainWindow::chooseExport() {
  QFileDialog dialog(this, "Export map", "map.las", "LAS, in full coordinates (*.las);;PLY (*.ply);;PCD (*.pcd)");
  dialog.setAcceptMode(QFileDialog::AcceptSave);
  dialog.setDefaultSuffix("las");
  connect(&dialog, &QFileDialog::filterSelected, &dialog,
          [&](const QString& filter) { dialog.setDefaultSuffix(filter.left(3).toLower()); });
  if (dialog.exec() != QDialog::Accepted) return;
  const auto path = dialog.selectedFiles().first();
  if (path.endsWith(".las", Qt::CaseInsensitive) && !askSystem()) return;
  ExportDialog elevations(map_, this);
  if (elevations.exec() == QDialog::Accepted) exportMapTo(path, elevations.filter());
}

bool MainWindow::askSystem() {
  if (!map_.origin || map_.epsg != 0) return true;
  SystemDialog dialog("Coordinate system",
                      "Which system are your control points' coordinates in? It is written into the file. Nothing moves.", 0,
                      map_.units, place(), "Not stated", this);
  dialog.hideUnits();
  if (dialog.exec() != QDialog::Accepted) return false;
  if (dialog.epsg() != 0) nameSystem(dialog.epsg());
  return true;
}

void MainWindow::chooseGeoreference() {
  GeoreferenceDialog dialog(map_.epsg, map_.units, place(), antenna_, this);
  if (dialog.exec() != QDialog::Accepted) return;
  georeferenceMap(dialog.epsg(), dialog.antenna());
}

void MainWindow::chooseReport() {
  if (!askSystem()) return;
  QDialog dialog(this);
  dialog.setWindowTitle("Survey report");
  auto* form = new QFormLayout(&dialog);
  auto* about = new QLabel(
      "One web page with the plan, the path, and the errors at control and check points. To make a PDF, print it from the "
      "browser. All of these are optional.");
  about->setWordWrap(true);
  form->addRow(about);
  std::pair<const char*, std::string ReportDetails::*> fields[] = {{"Project", &ReportDetails::project},
                                                                   {"Client", &ReportDetails::client},
                                                                   {"Surveyor", &ReportDetails::surveyor},
                                                                   {"Notes", &ReportDetails::notes}};
  std::vector<QLineEdit*> edits;
  for (const auto& [label, field] : fields) {
    edits.push_back(new QLineEdit(QString::fromStdString(details_.*field)));
    form->addRow(label, edits.back());
  }
  std::pair<const char*, double ReportDetails::*> surveys[] = {
      {"Check points surveyed to, horizontal", &ReportDetails::surveyHorizontal},
      {"Check points surveyed to, height", &ReportDetails::surveyHeight}};
  std::vector<QDoubleSpinBox*> accuracies;
  for (const auto& [label, field] : surveys) {
    auto* box = new QDoubleSpinBox;
    box->setDecimals(3), box->setRange(0, 10), box->setSingleStep(0.005);
    box->setSuffix(QString(" ") + unit().label);
    box->setSpecialValueText("Not known");
    box->setToolTip("The accuracy (RMSE) of their own survey. The ASPRS standard counts it as part of the map's accuracy.");
    box->setValue(details_.*field / unit().meters);
    accuracies.push_back(box);
    form->addRow(label, box);
  }
  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
  form->addRow(buttons);
  connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
  connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
  if (dialog.exec() != QDialog::Accepted) return;
  ReportDetails details;
  for (std::size_t i = 0; i < edits.size(); ++i) details.*(fields[i].second) = edits[i]->text().trimmed().toStdString();
  for (std::size_t i = 0; i < accuracies.size(); ++i)
    details.*(surveys[i].second) =
        fromBox(accuracies[i]->value(), details_.*(surveys[i].second), unit().meters, accuracies[i]->decimals());
  QFileDialog file(this, "Save survey report", "survey-report.html", "Web page (*.html)");
  file.setAcceptMode(QFileDialog::AcceptSave);
  file.setDefaultSuffix("html");
  if (file.exec() != QDialog::Accepted) return;
  const auto path = file.selectedFiles().first();
  // Shows it once written.
  auto* once = new QObject(this);
  connect(this, &MainWindow::finished, once,
          [once, path] { once->deleteLater(), QDesktopServices::openUrl(QUrl::fromLocalFile(path)); });
  connect(this, &MainWindow::failed, once, &QObject::deleteLater);
  exportReportTo(path, details);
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
  const bool placed = map_.origin && map_.epsg != 0;
  QStringList filters;
  for (const auto& f : trackFormats())
    if (placed || !f.needsPlace) filters << QString("%1 (*%2)").arg(f.name, f.extension);
  QFileDialog dialog(this, "Export trajectory", "trajectory.csv", filters.join(";;"));
  dialog.setAcceptMode(QFileDialog::AcceptSave);
  const auto suffix = [](const QString& filter) { return filter.section("*.", -1).chopped(1); };
  dialog.setDefaultSuffix("csv");
  connect(&dialog, &QFileDialog::filterSelected, &dialog,
          [&](const QString& filter) { dialog.setDefaultSuffix(suffix(filter)); });
  if (dialog.exec() != QDialog::Accepted) return;
  const QString path = dialog.selectedFiles().first();
  PathExportDialog positions(map_, path, this);
  if (positions.exec() == QDialog::Accepted) exportTrajectoryTo(path, positions.sampling(), positions.closed());
}

void MainWindow::chooseReference() {
  const auto path = QFileDialog::getOpenFileName(
      this, "Import reference trajectory", {}, "Trajectories (*.sbet *.out *.pos *.nmea *.gga *.csv *.txt *.tum);;All files (*)");
  if (path.isEmpty()) return;
  Track found;
  try {
    QGuiApplication::setOverrideCursor(Qt::WaitCursor);
    found = readTrack(path.toStdString());
    QGuiApplication::restoreOverrideCursor();
  } catch (const std::exception& e) {
    QGuiApplication::restoreOverrideCursor();
    statusBar()->showMessage(e.what());
    emit failed(e.what());
    return;
  }
  ReferenceDialog dialog(QFileInfo(path).fileName(), found, map_, referenceSettings_, this);
  if (dialog.exec() == QDialog::Accepted) importReferenceFrom(path, dialog.settings());
}

void MainWindow::chooseCorrection() {
  if (!reference_) return;
  CorrectDialog dialog(*reference_, comparison_ ? &*comparison_ : nullptr, map_.origin.has_value(), unit(), this);
  if (dialog.exec() == QDialog::Accepted) correctPath(dialog.sigma());
}

void MainWindow::chooseLandmarkExport() {
  const auto path = askCsv(this, "Export landmarks", "landmarks.csv");
  if (!path.isEmpty()) exportLandmarksTo(path);
}

void MainWindow::chooseControlLineExport() {
  QFileDialog dialog(this, "Export control and lead lines", "control-lines.dxf", "DXF drawing, for CAD (*.dxf)");
  dialog.setAcceptMode(QFileDialog::AcceptSave);
  dialog.setDefaultSuffix("dxf");
  if (dialog.exec() == QDialog::Accepted) exportControlLinesTo(dialog.selectedFiles().first());
}

void MainWindow::choosePointErrorExport() {
  const auto path = askCsv(this, "Export errors at surveyed points", "point-errors.csv");
  if (!path.isEmpty()) exportPointErrorsTo(path);
}

void MainWindow::chooseLandmarkImport() {
  const auto path =
      QFileDialog::getOpenFileName(this, "Import surveyed coordinates (name,x,y,z or name,x,y)", {}, "CSV (*.csv *.txt)");
  if (path.isEmpty()) return;
  SystemDialog dialog("Surveyed coordinates",
                      "Which coordinate system and units are the numbers in this file in? If you choose the wrong units, the map "
                      "cannot be adjusted to them.",
                      map_.epsg, map_.units, place(), "Not stated", this);
  // Control keeps the unit it had; for anything else, and for another system, the system says the unit.
  dialog.unitsFollowSystem(map_.epsg, unitSourceOf(map_) == UnitSource::Control ? map_.units : Units::System);
  if (dialog.exec() != QDialog::Accepted) return;
  importLandmarksFrom(path, dialog.epsg(), dialog.units());
}

void MainWindow::chooseSave() {
  const QString folder = askNewFolder("Save map: name a new folder for it", "");
  if (!folder.isEmpty()) saveMapTo(folder);
}

QString MainWindow::askNewFolder(const QString& title, const QString& ending) {
  // Beside the folder it is in, or the recording it was made from.
  const QString beside = !folder_.isEmpty() ? folder_ : bagPath_;
  const QDir parent = beside.isEmpty() ? QDir::home() : QFileInfo(beside).absoluteDir();
  QString name = title_.section(" (", 0, 0);
  if (folder_.isEmpty()) name = QFileInfo(name).completeBaseName() + "-map";
  name += ending;
  QString free = name;
  for (int n = 2; parent.exists(free); ++n) free = name + "-" + QString::number(n);
  QFileDialog dialog(this, title, parent.path());
  dialog.setObjectName("saveMapDialog");
  dialog.setAcceptMode(QFileDialog::AcceptSave);
  dialog.setOption(QFileDialog::DontConfirmOverwrite);  // nothing is: saveMap() refuses a folder with files
  dialog.setLabelText(QFileDialog::FileName, "Folder name:");
  dialog.setNameFilter("Map folder (*)");
  dialog.selectFile(free);
  return dialog.exec() == QDialog::Accepted ? dialog.selectedFiles().first() : QString();
}

}  // namespace lio_sam_offline
