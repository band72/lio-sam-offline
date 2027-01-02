#include <vtkCamera.h>
#include <vtkImageData.h>
#include <vtkRenderer.h>
#include <vtkRendererCollection.h>
#include <vtkWindowToImageFilter.h>
#include <QDockWidget>
#include <QMenu>
#include <QOpenGLWidget>
#include <QTextBlock>
#include <QTextBrowser>
#include <QRegularExpression>
#include <QMenuBar>
#include <QDirIterator>
#include <QAction>
#include <QCheckBox>
#include <QClipboard>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QLabel>
#include <QInputDialog>
#include <QLineEdit>
#include <QListWidget>
#include <QSlider>
#include <QSignalSpy>
#include <QStatusBar>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QSettings>
#include <QTabWidget>
#include <QTableWidget>
#include <QTemporaryDir>
#include <QThreadPool>
#include <QToolBar>
#include <QToolButton>
#include <QMenu>
#include <QMenuBar>
#include <QFileDialog>
#include <QTimer>
#include <QDir>
#include <QMessageBox>
#include <QRegularExpression>
#include <QTextBlock>
#include <QTextBrowser>
#include <QTreeWidget>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QTcpServer>
#include <QTcpSocket>
#include <QTimer>
#include <QUdpSocket>
#include <QtTest>
#include <fstream>

#include <vtkActor.h>
#include <vtkActorCollection.h>
#include <vtkMapper.h>
#include <vtkPointData.h>
#include <vtkPolyData.h>
#include <vtkUnsignedCharArray.h>

#include "lines.hpp"
#include "../../tests/bag_writer.hpp"
#include "../../tests/made_up_ouster.hpp"
#include "../../tests/map_maker.hpp"
#include "../../tests/synthetic.hpp"
#include "area_tool.hpp"
#include "audit_window.hpp"
#include "seal_dialog.hpp"
#include "coordinates.hpp"
#include "lio_sam_offline/bag_reader.hpp"
#include "lio_sam_offline/imu.hpp"
#include "help_window.hpp"
#include "shift_overlay.hpp"
#include "las_file.hpp"
#include "localize_las_dialog.hpp"
#include "main_window.hpp"
#include "measure_overlay.hpp"
#include "measure_panel.hpp"
#include "snap_marker.hpp"
#include "angles.hpp"
#include "angles_window.hpp"
#include "imu_view.hpp"
#include "imu_visual_dialog.hpp"
#include "rebuild_dialog.hpp"
#include "record_dialog.hpp"
#include "sensors.hpp"
#include "settings_dialog.hpp"
#include "export_dialog.hpp"
#include "georeference_dialog.hpp"
#include "error_log.hpp"
#include "landmark_panel.hpp"
#include "path_panel.hpp"
#include "node_panel.hpp"
#include "../../tests/drive.hpp"
#include "track_file.hpp"
#include "track_graph.hpp"
#include "trajectory_dialogs.hpp"
#include "help_window.hpp"
#include "point_errors.hpp"
#include "trajectory_panel.hpp"
#include <QRadioButton>
#include <QScrollArea>
#include <QScrollBar>
#include <QTableView>
using namespace lio_sam_offline;

// A made-up Ouster at 127.0.0.1: answers over HTTP, and sends packets to this computer once it is set to.
class FakeOuster : public QObject {
 public:
  QString sendsTo = "127.0.0.1", profile = "LEGACY";
  QStringList commands;
  bool silent = false;

  explicit FakeOuster(int rings = 4) : sensor_(rings) {
    server_.listen(QHostAddress::LocalHost);
    for (auto* port : {&lidarPort_, &imuPort_}) {
      QUdpSocket free;
      free.bind(QHostAddress(QHostAddress::LocalHost));
      *port = free.localPort();
    }
    connect(&server_, &QTcpServer::newConnection, this, [this] {
      auto* line = server_.nextPendingConnection();
      connect(line, &QTcpSocket::disconnected, line, &QObject::deleteLater);
      connect(line, &QTcpSocket::readyRead, this, [this, line] {
        const QByteArray body = answer(QString::fromUtf8(line->readAll()).section(' ', 1, 1).section("/sensor/", 1));
        line->write("HTTP/1.1 200 OK\r\nConnection: close\r\nContent-Length: " + QByteArray::number(body.size()) + "\r\n\r\n" +
                    body);
        line->disconnectFromHost();
      });
    });
    connect(&timer_, &QTimer::timeout, this, [this] {
      if (silent || sendsTo != "127.0.0.1") return;
      const auto send = [this](const std::vector<std::byte>& p, quint16 port) {
        out_.writeDatagram(reinterpret_cast<const char*>(p.data()), qint64(p.size()), QHostAddress::LocalHost, port);
      };
      send(sensor_.lidar(packet_), lidarPort_), send(sensor_.imu(packet_), imuPort_);
      ++packet_;
    });
    timer_.start(5);
  }
  QString address() const { return "127.0.0.1:" + QString::number(server_.serverPort()); }

 private:
  static QJsonArray list(const std::vector<double>& v) {
    QJsonArray out;
    for (const double x : v) out.append(x);
    return out;
  }
  QByteArray answer(const QString& path) {
    if (path == "metadata/sensor_info")
      return R"({"prod_line":"OS-1-4","prod_sn":"991900000000","build_rev":"v2.4.0","status":"RUNNING"})";
    if (path == "metadata/beam_intrinsics")
      return QJsonDocument(QJsonObject{{"beam_altitude_angles", list(sensor_.format.up)},
                                       {"beam_azimuth_angles", list(sensor_.format.side)},
                                       {"lidar_origin_to_beam_origin_mm", 12}})
          .toJson();
    if (path == "metadata/lidar_data_format")
      return R"({"columns_per_frame":64,"columns_per_packet":16,"column_window":[0,63],"pixels_per_column":)" +
             QByteArray::number(sensor_.format.rings()) + ",\"udp_profile_lidar\":\"" + profile.toUtf8() + "\"}";
    if (path == "config")
      return QString(R"({"udp_dest":"%1","udp_port_lidar":%2,"udp_port_imu":%3,"lidar_mode":"64x10","operating_mode":"NORMAL"})")
          .arg(sendsTo)
          .arg(lidarPort_)
          .arg(imuPort_)
          .toUtf8();
    commands << path;
    if (path.contains("udp_dest")) sendsTo = path.section("%20", 1);
    return "{}";
  }

  MadeUpOuster sensor_;
  QTcpServer server_;
  QUdpSocket out_;
  QTimer timer_;
  quint16 lidarPort_ = 0, imuPort_ = 0;
  int packet_ = 0;
};

class ViewerTest : public QObject {
  Q_OBJECT
  QTemporaryDir dir_;
  QString at(const char* name) { return dir_.filePath(name); }

  // Runs `start` and waits; returns the error text, or "" on success.
  template <class F>
  QString result(MainWindow& w, F start) {
    QSignalSpy ok(&w, &MainWindow::finished), bad(&w, &MainWindow::failed);
    start();
    for (int i = 0; i < 500 && ok.isEmpty() && bad.isEmpty(); ++i) QTest::qWait(20);
    if (!bad.isEmpty()) return bad[0][0].toString();
    return ok.isEmpty() ? "timed out" : "";
  }
  static bool enabled(MainWindow& w, const char* name) {
    auto* a = w.findChild<QAction*>(name);
    return a && a->isEnabled();
  }
  static bool pressable(MainWindow& w, const char* name) {
    auto* b = w.findChild<QPushButton*>(name);
    return b && b->isEnabled();
  }
  // A straight 100 m path that drifted 2 m sideways, saved as a map folder.
  QString driftedFolder() {
    static int n = 0;
    std::vector<TrajectoryPoint> path;
    for (int i = 0; i <= 100; ++i) path.push_back({double(i), {double(i), 0.0002 * i * i, 0}, {0, 0, 0}});
    const QString folder = at(("drift" + std::to_string(n++)).c_str());
    saveMap(makeMap(path, {{0, 1, 0}}, {{0, -1, 0}}), folder.toStdString());
    return folder;
  }
  // Surveyed landmarks at the start, middle and end of the true, straight path.
  // Around scan 17: a building's corner at (10, 5) and a pole at (25, 5.2), on ground at height 0.
  QString cornerFolder() {
    std::vector<TrajectoryPoint> path;
    for (int i = 0; i <= 30; ++i) path.push_back({double(i), {double(i), 0, 1}, {0, 0, 0}});
    Map map = makeMap(path, {}, {});
    const auto add = [&](double x, double y, double z) {
      pcl::PointXYZI p;
      p.x = float(x), p.y = float(y), p.z = float(z);
      map.cloud->push_back(p);
    };
    for (double x = 5; x < 30; x += 0.2)
      for (double y = -3; y < 10; y += 0.2) add(x, y, 0);
    for (double z = 0; z < 4; z += 0.2) {
      for (double s = 0; s < 6; s += 0.04) add(10 - s, 5, z), add(10, 5 + s, z);
      for (int i = 0; i < 24; ++i) add(25 + 0.1 * std::cos(i * M_PI / 12), 5.2 + 0.1 * std::sin(i * M_PI / 12), z);
    }
    map.sizes[17].surfaces = std::uint32_t(map.cloud->size());
    static int n = 0;
    const std::string folder = at("corner").toStdString() + std::to_string(++n);
    saveMap(map, folder);
    return QString::fromStdString(folder);
  }
  // A surveyed point from a file in US survey feet, which makes the map a feet map.
  void giveFeetControl(MainWindow& w) {
    std::ofstream(at("feet-control.csv").toStdString()) << "F1,100,200,30\n";
    QCOMPARE(result(w, [&] { w.importLandmarksFrom(at("feet-control.csv"), 0, Units::UsSurveyFeet); }), QString());
  }
  void addThree(MainWindow& w) {
    for (int k : {0, 50, 100})
      QCOMPARE(result(w, [&] { w.addLandmark(k, "P" + QString::number(k), Eigen::Vector3d(k, 1, 0)); }), QString());
  }
  static constexpr int kScans = 120;
  // Imports 12 s of driving along a box at 0.25 m/s.
  void importBox(MainWindow& w) {
    if (!QFile::exists(at("box.mcap"))) {
      std::vector<LidarScan> scans;
      std::vector<ImuSample> imu;
      for (int i = 0; i < kScans; ++i) scans.push_back(boxScan(100 + 0.1 * i, 0, 0.025 * i - 1.5));
      for (int i = -50; i <= kScans * 50 + 100; ++i) {
        imu.push_back(imuAt(100 + i * 0.002));
        imu.back().linearAcceleration.z() = 9.80511;
      }
      writeBag(at("box.mcap").toStdString(), scans, imu);
      std::ofstream(at("box.yaml").toStdString())
          << "/**:\n  ros__parameters:\n    pointCloudTopic: /points\n    imuTopic: /imu\n    sensor: velodyne\n"
             "    N_SCAN: 16\n    Horizon_SCAN: 1800\n    lidarMinRange: 1.0\n    mappingProcessInterval: 0.0\n"
             "    odometrySurfLeafSize: 0.2\n    mappingSurfLeafSize: 0.2\n    mappingCornerLeafSize: 0.1\n"
             "    edgeFeatureMinValidNum: 3\n    surroundingkeyframeAddingDistThreshold: 0.3\n    imuAccNoise: 0.1\n"
             "    imuGyrNoise: 0.01\n    imuAccBiasN: 0.001\n    imuGyrBiasN: 0.0001\n    imuRPYWeight: 0.0\n";
    }
    QCOMPARE(result(w, [&] { w.importBagAt(at("box.mcap"), at("box.yaml")); }), QString());
  }
  static void drag(vtkRenderWindowInteractor* mouse, const Eigen::Vector2d& from, const Eigen::Vector2d& to) {
    const auto send = [&](const Eigen::Vector2d& at, unsigned long event) {
      mouse->SetEventInformation(int(std::lround(at.x())), int(std::lround(at.y())));
      mouse->InvokeEvent(event);
    };
    send(from, vtkCommand::LeftButtonPressEvent);
    for (int i = 1; i <= 10; ++i) send(from + (to - from) * i / 10, vtkCommand::MouseMoveEvent);
    send(to, vtkCommand::LeftButtonReleaseEvent);
  }
  static QCheckBox* box(MainWindow& w, const char* name) { return w.findChild<QCheckBox*>(name); }

 private slots:
  void initTestCase() {
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, at("settings"));  // not those of whoever runs this
    qputenv("LIO_SAM_ERROR_LOG", at("errors.csv").toUtf8());                         // nor their error log
    qputenv("LIO_SAM_SENSORS", at("my-sensors").toUtf8());                           // nor their sensor models
    qputenv("LIO_SAM_LAST_SETTINGS", at("last-settings.yaml").toUtf8());             // nor their last settings
    MapCloud c;
    for (int i = 0; i < 5; ++i) {
      pcl::PointXYZI p;
      p.x = i;
      p.y = 0;
      p.z = i;
      p.intensity = i;
      c.push_back(p);
    }
    exportCloud(c, at("GlobalMap.pcd").toStdString());
    std::ofstream(at("transformations.pcd").toStdString())
        << "VERSION 0.7\nFIELDS x y z time\nSIZE 4 4 4 8\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH 2\nHEIGHT 1\n"
           "VIEWPOINT 0 0 0 1 0 0 0\nPOINTS 2\nDATA ascii\n0 0 0 1\n1 0 0 2\n";
  }

  void startsWithNothingToExportOrRun() {
    MainWindow w;
    QVERIFY(enabled(w, "import"));
    QVERIFY(enabled(w, "openFolder"));
    QVERIFY(w.findChild<QAction*>("run"));
    QVERIFY(!enabled(w, "run"));
    QVERIFY(w.findChild<QAction*>("export"));
    QVERIFY(!enabled(w, "export"));
  }

  void openingFolderShowsMapAndPath() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(dir_.path()); }), QString());
    QCOMPARE(w.scene().pointCount(Layer::Map), 5);
    QCOMPARE(w.scene().pointCount(Layer::Path), 2);
    QVERIFY(enabled(w, "export"));
    QVERIFY(w.findChild<QLabel*>("mapInfo")->text().contains("5 points"));
  }

  void failedOpenKeepsCurrentMap() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(dir_.path()); }), QString());
    QVERIFY(result(w, [&] { w.openMapAt(at("missing.pcd")); }).contains("missing.pcd"));
    QCOMPARE(w.scene().pointCount(Layer::Map), 5);
    QVERIFY(enabled(w, "export"));
  }

  void layerCheckboxesShowAndHide() {
    MainWindow w;
    QVERIFY(box(w, "layerPath") && !box(w, "layerPath")->isEnabled());
    QCOMPARE(result(w, [&] { w.openMapAt(dir_.path()); }), QString());
    QVERIFY(w.scene().isVisible(Layer::Map));
    box(w, "layerMap")->click();
    QVERIFY(!w.scene().isVisible(Layer::Map));
    box(w, "layerMap")->click();
    QVERIFY(w.scene().isVisible(Layer::Map));
    QVERIFY(!box(w, "layerGps")->isEnabled());
  }

  void openingFileWithoutPathClearsOldPath() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(dir_.path()); }), QString());
    QCOMPARE(result(w, [&] { w.openMapAt(at("GlobalMap.pcd")); }), QString());
    QCOMPARE(w.scene().pointCount(Layer::Path), 0);
  }

  void exportsWhatIsShown() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(dir_.path()); }), QString());
    QCOMPARE(result(w, [&] { w.exportMapTo(at("out.ply")); }), QString());
    QCOMPARE(int(openMap(at("out.ply").toStdString()).cloud->size()), 5);
  }

  void exportsChosenElevations() {
    MapCloud steps;
    for (int i = 0; i < 100; ++i) {
      pcl::PointXYZI p;
      p.x = float(i), p.y = 0, p.z = float(i % 10) + 0.5f, p.intensity = 1;
      steps.push_back(p);
    }
    exportCloud(steps, at("steps.pcd").toStdString());
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(at("steps.pcd")); }), QString());
    ExportDialog d(w.map());
    auto* ok = d.findChild<QDialogButtonBox*>()->button(QDialogButtonBox::Ok);
    auto* only = d.findChild<QCheckBox*>("onlyZ");
    auto *low = d.findChild<QDoubleSpinBox*>("onlyZLow"), *high = d.findChild<QDoubleSpinBox*>("onlyZHigh");
    QVERIFY(!d.filter().only && !d.filter().without && ok->isEnabled() && !low->isEnabled());
    only->setChecked(true);
    QVERIFY(low->isEnabled() && ok->isEnabled());
    QCOMPARE(pointsLeft(w.map(), d.filter()), w.map().cloud->size());  // starts with everything
    const auto all = elevationsOf(w.map());
    QVERIFY(all.high > all.low);
    high->setValue((all.low + all.high) / 2);
    const auto left = pointsLeft(w.map(), d.filter());
    QVERIFY(left > 0 && left < w.map().cloud->size() && ok->isEnabled());
    QCOMPARE(result(w, [&] { w.exportMapTo(at("low.ply"), d.filter()); }), QString());
    QCOMPARE(openMap(at("low.ply").toStdString()).cloud->size(), left);
    low->setValue(high->value() + 1);
    QVERIFY(!ok->isEnabled());
    only->setChecked(false);
    d.findChild<QCheckBox*>("withoutZ")->setChecked(true);
    QVERIFY(d.filter().without && !ok->isEnabled());  // would leave nothing
  }
  void badExportReportsError() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(dir_.path()); }), QString());
    QVERIFY(result(w, [&] { w.exportMapTo(at("out.txt")); }).contains("out.txt"));
  }

  void badImportReportsError() {
    MainWindow w;
    QVERIFY(result(w, [&] { w.importBagAt(at("no.mcap"), at("no.yaml")); }).contains("no.yaml"));
    QVERIFY(enabled(w, "import"));
  }

  void landmarksNeedAMapThatRecordsItsScans() {
    MainWindow w;
    QVERIFY(!pressable(w, "placeLandmark"));
    QCOMPARE(result(w, [&] { w.openMapAt(dir_.path()); }), QString());
    QVERIFY(!pressable(w, "placeLandmark"));
    QVERIFY(w.findChild<QLabel*>("landmarkHint")->text().contains("rocess the bag again"));
    QVERIFY(result(w, [&] { w.addLandmark(0, "A", {}); }).contains("process the bag again"));
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    QVERIFY(pressable(w, "placeLandmark"));
    QVERIFY(!pressable(w, "adjust"));
  }

  void adjustStraightensAndResetRestores() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    addThree(w);
    QCOMPARE(w.scene().pointCount(Layer::Landmarks), 3);
    QCOMPARE(w.findChild<QTableWidget*>("landmarkTable")->rowCount(), 3);
    QVERIFY(pressable(w, "adjust") && !pressable(w, "reset"));
    QVERIFY(w.map().trajectory.back().position.y() > 1.9);
    QCOMPARE(result(w, [&] { w.adjustMap(); }), QString());
    QVERIFY(std::abs(w.map().trajectory.back().position.y()) < 0.1);
    QVERIFY(std::abs(w.map().trajectory[25].position.y()) < 0.2);
    QVERIFY(pressable(w, "reset"));
    QCOMPARE(result(w, [&] { w.resetMap(); }), QString());
    QVERIFY(w.map().trajectory.back().position.y() > 1.9);
    QCOMPARE(int(w.map().landmarks.size()), 3);
    QVERIFY(!pressable(w, "reset"));
  }

  void showsHowAdjustMovedThePath() {
    MainWindow w;
    const auto action = [&] { return w.findChild<QAction*>("pathShift"); };
    const auto figures = [&] { return w.findChild<QLabel*>("shiftFigures")->text(); };
    auto* slider = w.findChild<QSlider*>("shiftSlider");
    QVERIFY(action() && !action()->isEnabled());
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    QVERIFY(!action()->isEnabled());  // nothing has moved
    addThree(w);
    QVERIFY(!action()->isEnabled());
    QCOMPARE(result(w, [&] { w.adjustMap(); }), QString());
    QVERIFY(w.isShifting() && action()->isChecked() && w.scene().isBackdrop());  // by itself
    QVERIFY(!w.scene().isVisible(Layer::Path) && w.scene().isVisible(Layer::Map));
    QCOMPARE(int(w.shiftOverlay().guides()), 101);  // one at each keyframe
    QVERIFY(slider->value() < 200);                 // and it plays
    QTRY_COMPARE(slider->value(), slider->maximum());
    const auto& s = w.map();
    for (int k : {0, 50, 100}) QVERIFY((w.shiftOverlay().guideEnd(k) - s.trajectory[k].position).norm() < 1e-4);
    double most = 0;
    int worst = 0;
    for (int k = 0; k <= 100; ++k)
      if (const double d = (s.trajectory[k].position - s.unadjusted[k].position).norm(); d > most) most = d, worst = k;
    QVERIFY2(figures().contains("Largest " + QString::number(most, 'f', 3) + " m") &&
                 figures().contains("keyframe " + QString::number(worst)),
             qPrintable(figures()));
    QVERIFY((w.shiftOverlay().guideColor(worst) - shiftColor(ShiftPart::Total, 1)).norm() < 0.01);
    QVERIFY(QString::fromStdString(w.shiftOverlay().note()).contains("before Adjust"));

    // Half way, enlarged tenfold.
    auto* enlarge = w.findChild<QComboBox*>("shiftEnlarge");
    enlarge->setCurrentIndex(enlarge->findData(10));
    slider->setValue(slider->maximum() / 2);
    const Eigen::Vector3d back = s.trajectory[worst].position - s.unadjusted[worst].position;
    QVERIFY((w.shiftOverlay().guideEnd(worst) - (s.trajectory[worst].position - 5 * back)).norm() < 1e-3);
    QVERIFY(QString::fromStdString(w.shiftOverlay().note()).contains("10 times larger"));
    // Beside the path the lines are as long as the movement so far, and end at the keyframe.
    QVERIFY(std::abs((w.shiftOverlay().guideStart(worst) - w.shiftOverlay().guideEnd(worst)).norm() - 5 * most) < 1e-3);
    w.findChild<QComboBox*>("shiftLines")->setCurrentIndex(int(ShiftLines::Moved));
    QVERIFY((w.shiftOverlay().guideStart(worst) - (s.trajectory[worst].position - 10 * back)).norm() < 1e-3);
    w.findChild<QComboBox*>("shiftPart")->setCurrentIndex(int(ShiftPart::Height));
    QVERIFY(std::abs(w.shiftOverlay().guideEnd(worst).x() - s.trajectory[worst].position.x()) < 1e-3);  // only up and down

    // Closing puts everything back; another view of it comes from the menu.
    w.findChild<QPushButton*>("shiftClose")->click();
    QVERIFY(!w.isShifting() && w.scene().isVisible(Layer::Path) && !w.scene().isBackdrop() && w.shiftOverlay().guides() == 0);
    action()->trigger();
    QVERIFY(w.isShifting());
    QCOMPARE(result(w, [&] { w.undo(); }), QString());
    QVERIFY(!w.isShifting() && !action()->isEnabled() && !action()->isChecked());  // nothing is left to show

    w.findChild<QCheckBox*>("shiftAuto")->setChecked(false);
    QCOMPARE(result(w, [&] { w.adjustMap(); }), QString());
    QVERIFY(!w.isShifting() && action()->isEnabled());
    // Saved maps keep it.
    QCOMPARE(result(w, [&] { w.saveMapTo(at("shifted")); }), QString());
    MainWindow other;
    QCOMPARE(result(other, [&] { other.openMapAt(at("shifted")); }), QString());
    other.findChild<QAction*>("pathShift")->trigger();
    QCOMPARE(int(other.shiftOverlay().guides()), 101);
    other.setEditor(true);
    QVERIFY(!other.isShifting() && other.scene().isEditor());
  }

  void showsHowPlacingTurnedThePath() {
    MainWindow w;
    w.setMinimumSize(1600, 1000);
    w.show();
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    addThree(w);
    QCOMPARE(result(w, [&] { w.moveWholeMap(); }), QString());
    QVERIFY(w.isShifting());
    QVERIFY(QString::fromStdString(w.shiftOverlay().note()).contains("starts are laid on each other"));
    auto* scroll =
        qobject_cast<QScrollArea*>(w.findChild<QComboBox*>("shiftSince")->parentWidget()->parentWidget()->parentWidget());
    QVERIFY(scroll);
    QTRY_COMPARE(scroll->verticalScrollBar()->maximum(), 0);  // the whole panel is in sight if there is room for it
    auto* since = w.findChild<QComboBox*>("shiftSince");
    QCOMPARE(since->currentText(), QString("Before the last change"));
    QCOMPARE(result(w, [&] { w.adjustMap(); }), QString());
    QCOMPARE(since->currentText(), QString("Before Adjust"));
    since->setCurrentIndex(2);
    QVERIFY(QString::fromStdString(w.shiftOverlay().note()).contains("as opened"));
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    QVERIFY(!w.isShifting());
  }

  void movesTheWholeMapAsTheLastStep() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    // How far the middle is from the line between the ends: 0.5 m as recorded, 0 in truth.
    const auto bend = [](const MainWindow& of) {
      const auto& t = of.map().trajectory;
      return (t[50].position - (t[0].position + t[100].position) / 2).norm();
    };
    const auto text = [&] { return w.statusBar()->currentMessage(); };
    QCOMPARE(w.findChild<QPushButton*>("moveWhole")->text(), QString("Best fit map"));
    QVERIFY(!pressable(w, "moveWhole"));
    addThree(w);
    QVERIFY(pressable(w, "moveWhole") && !pressable(w, "reset"));
    QCOMPARE(result(w, [&] { w.findChild<QPushButton*>("moveWhole")->click(); }), QString());
    QVERIFY(std::abs(bend(w) - 0.5) < 1e-6);
    QVERIFY(w.map().history.movedWhole && w.map().origin);
    QVERIFY2(text().contains("now has the coordinates") && text().contains("Left at 3 control points: up to 0.3"),
             qPrintable(text()));
    QVERIFY(pressable(w, "reset"));
    auto* table = w.findChild<QTableWidget*>("landmarkTable");
    QVERIFY(table->item(1, 2)->text().section(' ', -1).toDouble() > 0.3);

    // Moving again finds nothing to do; Adjust bends it, and moving after that keeps the new shape.
    QCOMPARE(result(w, [&] { w.moveWholeMap(); }), QString());
    QVERIFY2(text().contains("shifted by 0.000 m, height 0.000 m, and turned by"), qPrintable(text()));
    QCOMPARE(result(w, [&] { w.adjustMap(); }), QString());
    const double adjusted = bend(w);
    QVERIFY(adjusted < 0.1 && !w.map().history.movedWhole);
    QCOMPARE(result(w, [&] { w.moveWholeMap(); }), QString());
    QVERIFY(std::abs(bend(w) - adjusted) < 1e-6 && w.map().history.movedWhole);
    QCOMPARE(result(w, [&] { w.saveMapTo(at("whole")); }), QString());
    MainWindow other;
    QCOMPARE(result(other, [&] { other.openMapAt(at("whole")); }), QString());
    QVERIFY(other.map().history.movedWhole && std::abs(bend(other) - adjusted) < 1e-3);
    QVERIFY(!pressable(other, "reset"));
    QCOMPARE(result(other, [&] { other.moveWholeMap(); }), QString());
    QVERIFY(pressable(other, "reset"));  // though its origin is the same
    QCOMPARE(result(other, [&] { other.undo(); }), QString());
    QVERIFY(!pressable(other, "reset"));

    QCOMPARE(result(w, [&] { w.undo(); }), QString());
    QVERIFY(!w.map().history.movedWhole && std::abs(bend(w) - adjusted) < 1e-6);
    QCOMPARE(result(w, [&] { w.resetMap(); }), QString());
    QVERIFY(std::abs(bend(w) - 0.5) < 1e-6 && !w.map().origin && !pressable(w, "reset"));
    QCOMPARE(int(w.map().landmarks.size()), 3);
    if (qEnvironmentVariableIsSet("WHOLE_PICTURE")) {
      QCOMPARE(result(w, [&] { w.moveWholeMap(); }), QString());
      w.grab().save(qEnvironmentVariable("WHOLE_PICTURE"));
    }
  }

  void movingTheWholeMapExplainsWhatIsMissing() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    QCOMPARE(result(w, [&] { w.addLandmark(0, "A", Eigen::Vector3d(0, 1, 0)); }), QString());
    QVERIFY(result(w, [&] { w.moveWholeMap(); }).contains("at least two"));
    QVERIFY(!w.map().origin && !pressable(w, "reset"));
  }

  void localizesAsTheVeryLastStep() {
    MainWindow w;
    auto* action = w.findChild<QAction*>("localize");
    QVERIFY(action && !action->isEnabled());
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    const auto truth = [](const Eigen::Vector3d& p) -> Eigen::Vector3d {
      return Eigen::AngleAxisd(M_PI / 6, Eigen::Vector3d::UnitZ()) * p + Eigen::Vector3d(1000, 2000, 5);
    };
    // Map points 0 and 100 are one meter left of the path at its ends.
    QCOMPARE(result(w, [&] { w.addLandmark(0, "A", truth({0, 1, 0})); }), QString());
    QVERIFY(!action->isEnabled());  // one point cannot say which way the map points
    QCOMPARE(result(w, [&] { w.addLandmark(100, "B", truth({100, 3, 0})); }), QString());
    QVERIFY(action->isEnabled() && menuLine(w, {"Tools", "Localize: the very last step…"}) == action);

    // The solution is shown before anything changes.
    action->trigger();
    auto* dialog = w.findChild<QDialog*>("localizeDialog");
    QVERIFY(dialog);
    auto* report = dialog->findChild<QPlainTextEdit*>("localizeReport");
    auto* apply = dialog->findChild<QPushButton*>("localizeApply");
    auto* scale = dialog->findChild<QCheckBox*>("localizeScale");
    QVERIFY(report && apply && scale);
    QVERIFY2(report->toPlainText().contains("turned +30.0"), qPrintable(report->toPlainText()));
    QVERIFY(report->toPlainText().contains("dN") && !w.map().origin);
    scale->setChecked(true);
    QVERIFY(report->toPlainText().contains("at least 3") && !apply->isEnabled());
    scale->setChecked(false);
    QVERIFY(apply->isEnabled());
    QCOMPARE(result(w, [&] { apply->click(); }), QString());
    QVERIFY(w.map().origin && w.map().history.localized);
    for (const auto& l : w.map().landmarks) QVERIFY(surveyError(w.map(), l).value_or(1) < 1e-3);
    QCOMPARE(w.trail().steps().back().step, std::string("localize"));
    QVERIFY(w.findChild<QLabel*>("mapInfo")->text().contains("Localized"));

    QCOMPARE(result(w, [&] { w.undo(); }), QString());
    QVERIFY(!w.map().origin && !w.map().history.localized);
    QVERIFY(!w.findChild<QLabel*>("mapInfo")->text().contains("Localized"));
    QCOMPARE(result(w, [&] { w.localizeMap({}); }), QString());
    QCOMPARE(result(w, [&] { w.saveMapTo(at("localized")); }), QString());

    MainWindow other;
    QCOMPARE(result(other, [&] { other.openMapAt(at("localized")); }), QString());
    QVERIFY(other.map().history.localized);
    QVERIFY(result(other, [&] { other.localizeMap({}); }).contains("already"));  // not twice by accident
    other.findChild<QAction*>("localize")->trigger();
    auto* second = other.findChild<QDialog*>("localizeDialog");
    QVERIFY(second);
    auto* again = second->findChild<QCheckBox*>("localizeAgain");
    QVERIFY(again && !again->isHidden() && !second->findChild<QPushButton*>("localizeApply")->isEnabled());
    again->setChecked(true);
    QCOMPARE(result(other, [&] { second->findChild<QPushButton*>("localizeApply")->click(); }), QString());
    QCOMPARE(other.map().history.localized->times, 2);
  }

  // The menu line at the end of a way through the menus, such as {"File", "Export", "Map…"}.
  static QAction* menuLine(MainWindow& w, const QStringList& way) {
    QList<QAction*> lines = w.menuBar()->actions();
    QAction* found = nullptr;
    for (const auto& step : way) {
      found = nullptr;
      for (auto* a : lines)
        if (a->text().remove('&') == step) found = a;
      if (!found) return nullptr;
      if (found->menu()) emit found->menu()->aboutToShow(), lines = found->menu()->actions();
    }
    return found;
  }

  void menusPressTheSameButtons() {
    MainWindow w;
    for (const char* name : {"menu_adjust", "menu_selectStretch", "menu_importLandmarks", "menu_clearReference"})
      QVERIFY2(!enabled(w, name), name);
    QVERIFY(!menuLine(w, {"Tools", "Adjust map"})->isEnabled());
    QVERIFY(!menuLine(w, {"Edit", "Select stretch"})->isEnabled());
    QVERIFY(menuLine(w, {"File", "Open map", "Map folder…"})->isEnabled());
    QVERIFY(menuLine(w, {"File", "Record from Ouster…"})->isEnabled());
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    addThree(w);
    QVERIFY(menuLine(w, {"Tools", "Adjust map"})->isEnabled());
    QCOMPARE(result(w, [&] { menuLine(w, {"Tools", "Adjust map"})->trigger(); }), QString());
    QVERIFY(!w.map().unadjusted.empty());
    QCOMPARE(result(w, [&] { menuLine(w, {"Edit", "Reset to the map as opened"})->trigger(); }), QString());
    QVERIFY(w.map().unadjusted.empty());
    QCOMPARE(result(w, [&] { menuLine(w, {"Edit", "Undo"})->trigger(); }), QString());
    QVERIFY(!w.map().unadjusted.empty());
    auto* path = menuLine(w, {"View", "Layers", "Path"});
    QVERIFY(path->isChecked() && path->isEnabled());
    path->trigger();
    QVERIFY(!box(w, "layerPath")->isChecked() && !menuLine(w, {"View", "Layers", "Path"})->isChecked());
    menuLine(w, {"View", "Side"})->trigger();
    QCOMPARE(int(w.scene().view()), int(View::Side));
    QVERIFY(menuLine(w, {"View", "Side"})->isChecked() && !menuLine(w, {"View", "Top (2D)"})->isChecked());
    // No two lines share a shortcut, which would make both do nothing.
    QStringList keys;
    for (auto* a : w.findChildren<QAction*>())
      if (!a->shortcut().isEmpty()) keys << a->shortcut().toString();
    QCOMPARE(keys.removeDuplicates(), 0);
    QVERIFY(keys.contains("F1") && keys.contains("Ctrl+Z"));
  }

  void theStepsNameMenusThatExist() {
    MainWindow w;
    w.showHelp("step-by-step");
    QString steps;
    for (const char* page : {"step-by-step", "example-project"}) {
      QFile file(QString(":/guide/%1.md").arg(page));
      QVERIFY(file.open(QIODevice::ReadOnly));
      steps += QString::fromUtf8(file.readAll());
    }
    int ways = 0;
    QRegularExpressionMatchIterator all = QRegularExpression("\\*\\*([^*\n]* → [^*\n]*?)\\.?\\*\\*").globalMatch(steps);
    while (all.hasNext()) {
      const QString way = all.next().captured(1);
      QVERIFY2(menuLine(w, way.split(" → ")), qPrintable(way));
      ++ways;
    }
    QVERIFY2(ways > 40, qPrintable(QString::number(ways)));
  }

  void helpHasEveryPageAndNoDeadLinks() {
    HelpWindow h;
    QStringList built = QDir(":/guide").entryList(), listed;
    for (const auto& g : helpGroups())
      for (const auto& t : g.topics) listed << QString(t.page) + ".md";
    built.sort(), listed.sort();
    QCOMPARE(built, listed);
    auto* text = h.findChild<QTextBrowser*>("helpText");
    QSignalSpy web(&h, &HelpWindow::webRequested);
    int links = 0;
    for (const auto& page : listed) {
      const QString name = page.section('.', 0, 0);
      h.open(name);
      QVERIFY(text->toPlainText().size() > 300);
      QStringList targets;
      for (QTextBlock b = text->document()->begin(); b.isValid(); b = b.next())
        for (auto it = b.begin(); !it.atEnd(); ++it) {
          const auto f = it.fragment().charFormat();
          if (f.isAnchor()) targets << f.anchorHref();
          if (f.isImageFormat())
            QVERIFY2(!text->loadResource(QTextDocument::ImageResource, f.toImageFormat().name()).isNull(),
                     qPrintable(f.toImageFormat().name()));
        }
      for (const auto& target : targets) {
        h.open(name);
        web.clear();
        emit text->anchorClicked(QUrl(target));
        ++links;
        if (!web.isEmpty()) {
          const auto url = web[0][0].toUrl().toString();
          QVERIFY2(url.startsWith("https://"), qPrintable(name + ": " + url));
          QVERIFY2(!url.contains("/docs/guide/") || url.contains("development.md"), qPrintable(name + ": " + url));
        } else
          QVERIFY2(h.atHeading(), qPrintable(name + ": " + target));
      }
    }
    QVERIFY(links > 100);
    auto* contents = h.findChild<QTreeWidget*>("helpContents");
    int places = 0;
    for (QTreeWidgetItemIterator it(contents); *it; ++it) {
      const auto place = (*it)->data(0, Qt::UserRole).toString();
      if (place.isEmpty()) continue;
      contents->setCurrentItem(*it);
      QVERIFY2(h.place() == place && h.atHeading(), qPrintable(place));
      ++places;
    }
    QVERIFY(places > 80);
  }

  void helpExplainsTheMethodWithItsEquations() {
    HelpWindow h;
    h.open("methodology");
    auto* text = h.findChild<QTextBrowser*>("helpText");
    int equations = 0;
    for (QTextBlock b = text->document()->begin(); b.isValid(); b = b.next())
      for (auto it = b.begin(); !it.atEnd(); ++it)
        if (const auto f = it.fragment().charFormat(); f.isImageFormat()) {
          const auto image = text->loadResource(QTextDocument::ImageResource, f.toImageFormat().name());
          QVERIFY2(!image.isNull(), qPrintable(f.toImageFormat().name()));
          ++equations;
        }
    QVERIFY(equations >= 20);
    h.show();
    QTest::qWait(100);
    QCOMPARE(text->horizontalScrollBar()->maximum(), 0);  // the widest equation fits
    const auto shown = text->toPlainText();
    QVERIFY(shown.contains("Bowditch") && !shown.contains("<sub>"));
    h.open("methodology#11-guidelines-for-the-trajectory");
    QVERIFY(h.atHeading());
    for (const char* part : {"rebuilding-the-points-from-the-recording", "correcting-heights-by-hand"}) {
      h.open(QString("methodology#") + part);
      QVERIFY2(h.atHeading(), part);
    }
  }

  void helpGoesBackAndSearches() {
    HelpWindow h;
    if (qEnvironmentVariableIsSet("HELP_PICTURE")) h.grab().save(qEnvironmentVariable("HELP_PICTURE"));
    QCOMPARE(h.place(), QString("step-by-step"));
    auto* back = h.findChild<QAction*>("helpBack");
    auto* forward = h.findChild<QAction*>("helpForward");
    QVERIFY(!back->isEnabled() && !forward->isEnabled());
    h.open("viewer#mouse");
    QVERIFY(h.atHeading());
    h.open("report");
    back->trigger();
    QCOMPARE(h.place(), QString("viewer#mouse"));
    forward->trigger();
    QCOMPARE(h.place(), QString("report"));
    back->trigger(), back->trigger();
    QCOMPARE(h.place(), QString("step-by-step"));
    QVERIFY(!back->isEnabled());
    for (const char* part : {"install#windows-10-and-11", "install#linux-ubuntu-2404"}) {
      h.open(part);
      QVERIFY2(h.atHeading(), part);
    }
    h.open("no-such-page#x");
    QVERIFY(!h.atHeading());

    auto* contents = h.findChild<QTreeWidget*>("helpContents");
    const auto shown = [&] {
      QStringList out;
      for (QTreeWidgetItemIterator it(contents, QTreeWidgetItemIterator::NotHidden); *it; ++it)
        out << (*it)->data(0, Qt::UserRole).toString();
      return out;
    };
    const int all = shown().size();
    h.search("Lever ARM");
    QVERIFY2(shown().contains("trajectory#compare-it-with-a-reference") && shown().size() < all / 4,
             qPrintable(shown().join(' ')));
    auto* search = h.findChild<QLineEdit*>("helpSearch");
    QTest::keyClick(search, Qt::Key_Return);
    QVERIFY(h.place().contains('#'));
    QCOMPARE(h.findChild<QTextBrowser*>("helpText")->textCursor().selectedText().toLower(), QString("lever"));
    h.search("zebra");
    QVERIFY(shown().isEmpty());
    h.search("");
    QCOMPARE(shown().size(), all);
  }

  void helpOpensFromTheMenu() {
    MainWindow w;
    QVERIFY(!w.findChild<HelpWindow*>());
    menuLine(w, {"Help", "Step-by-step guide"})->trigger();
    auto* h = w.findChild<HelpWindow*>();
    QVERIFY(h && h->isVisible());
    menuLine(w, {"Help", "Mouse and keys"})->trigger();
    QCOMPARE(w.findChildren<HelpWindow*>().size(), 1);
    QCOMPARE(h->place(), QString("viewer#mouse"));
    menuLine(w, {"Help", "Results", "Survey report"})->trigger();
    QCOMPARE(h->place(), QString("report"));
    menuLine(w, {"Help", "Audit trail"})->trigger();
    QCOMPARE(h->place(), QString("audit"));
    menuLine(w, {"Help", "Rebuilding from the recording"})->trigger();
    QCOMPARE(h->place(), QString("editing#rebuild-from-the-recording"));
    QVERIFY(h->atHeading());
    menuLine(w, {"Help", "Correcting heights with grips"})->trigger();
    QCOMPARE(h->place(), QString("trajectory#correct-the-heights"));
    QVERIFY(h->atHeading());
    menuLine(w, {"Help", "About"})->trigger();
    auto* about = w.findChild<QMessageBox*>("aboutBox");
    QVERIFY(about && about->text().contains("Version " LIO_SAM_VERSION));
    QVERIFY(about->text().contains("Developed by DS.Banks"));
    QVERIFY(w.windowTitle().endsWith("LIO-SAM Offline Viewer " LIO_SAM_VERSION));
    about->close();
  }

  void auditTrailRecordsEveryStepAndUndo() {
    setOperatorName("Jane Doe");
    MainWindow w;
    w.show();
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    const auto kinds = [&] {
      QStringList out;
      for (const auto& s : w.trail().steps()) out << QString::fromStdString(s.step);
      return out.join(" ");
    };
    auto* bar = w.findChild<QToolBar*>("reasonBar");
    QVERIFY(bar && bar->isHidden());
    QCOMPARE(kinds().section(' ', 0, 0), QString("start"));
    const auto opened = kinds();
    QCOMPARE(result(w, [&] { w.addLandmark(0, "A", Eigen::Vector3d(0, 1, 0)); }), QString());
    QVERIFY(bar->isHidden());
    w.selectStretch(1, 2);
    w.setFlat(false);
    QCOMPARE(result(w, [&] { w.editPath({{0.5, 0, 0.25}, {0, 0, 0}}, 0); }), QString());
    QCOMPARE(kinds(), opened + " landmarks edit");
    const std::size_t edit = w.trail().lines.size();
    const auto last = w.trail().steps().back();
    QCOMPARE(QString::fromStdString(last.from + "-" + last.to), QString("1-2"));
    QCOMPARE(QString::fromStdString(last.horizontal + " " + last.height), QString("0.5000 +0.2500"));
    QVERIFY(QString::fromStdString(last.by).startsWith("Jane Doe ("));
    QVERIFY(!bar->isHidden());  // it asks why
    auto* why = w.findChild<QLineEdit*>("editReason");
    why->setText("Double wall");
    QTest::keyClick(why, Qt::Key_Return);
    QVERIFY(bar->isHidden() && why->text().isEmpty());
    QCOMPARE(kinds(), opened + " landmarks edit reason");
    QCOMPARE(w.trail().steps().back().about, std::vector<std::size_t>{edit});
    w.undo();
    QCOMPARE(kinds(), opened + " landmarks edit reason undo");  // nothing is taken out of the trail
    QCOMPARE(w.trail().steps().back().about, std::vector<std::size_t>{edit});
    QCOMPARE(QString::fromStdString(w.trail().steps().back().height), QString("-0.2500"));
    QCOMPARE(result(w, [&] { w.editPath({{1, 0, 0}, {0, 0, 0}}, 0); }), QString());
    QVERIFY(!bar->isHidden());
    w.findChild<QPushButton*>("laterReason")->click();
    QVERIFY(bar->isHidden());
    w.resetMap();
    const auto before = w.trail().lines;
    const QString folder = at("audited");
    QCOMPARE(result(w, [&] { w.saveMapTo(folder); }), QString());
    QVERIFY(w.statusBar()->currentMessage().contains("Without a reason yet: 1 step"));
    QCOMPARE(w.trail().lines.size(), before.size() + 1);
    QCOMPARE(readTrail(folder.toStdString()).lines, w.trail().lines);
    QVERIFY(checkTrail(w.trail()).empty());
    QVERIFY(!enabled(w, "saveMap"));
    w.selectStretch(1, 2);
    QCOMPARE(result(w, [&] { w.editPath({{1, 0, 0}, {0, 0, 0}}, 0); }), QString());
    QCOMPARE(result(w, [&] { w.save(); }), QString());
    const AuditTrail saved = readTrail(folder.toStdString());
    QVERIFY(std::equal(before.begin(), before.end(), saved.lines.begin()));
    QVERIFY(checkFiles(saved, folder.toStdString()).empty());
    setOperatorName("");
  }

  void auditWindowShowsChecksAndExports() {
    MainWindow w;
    w.show();
    QVERIFY(!menuLine(w, {"Tools", "Audit trail…"})->isEnabled());
    const QString folder = at("audited-window");
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    w.selectStretch(1, 2);
    QCOMPARE(result(w, [&] { w.editPath({{0.5, 0, 0}, {0, 0, 0}}, 0); }), QString());
    QCOMPARE(result(w, [&] { w.saveMapTo(folder); }), QString());
    menuLine(w, {"Tools", "Audit trail…"})->trigger();
    auto* a = w.findChild<AuditWindow*>();
    QVERIFY(a && a->isVisible());
    auto* steps = a->findChild<QTableWidget*>("auditSteps");
    QCOMPARE(steps->rowCount(), int(w.trail().lines.size()));
    QCOMPARE(a->findChild<QLineEdit*>("auditFingerprint")->text(), QString::fromStdString(w.trail().fingerprint()));
    QVERIFY(a->findChild<QLabel*>("auditState")->text().contains("One edit by hand without a reason"));
    const int edit = int(w.trail().lines.size()) - 2;
    QCOMPARE(steps->item(edit, 4)->text(), QString("None yet"));
    auto* give = a->findChild<QPushButton*>("auditGive");
    QVERIFY(!give->isEnabled());
    steps->selectRow(edit);
    QVERIFY(a->findChild<QPlainTextEdit*>("auditDetails")->toPlainText().startsWith("Positions 1 to 2 shifted by 0.5000"));
    a->findChild<QLineEdit*>("auditReason")->setText("Drift in the corridor");
    QVERIFY(give->isEnabled());
    give->click();
    QCOMPARE(steps->item(edit, 4)->text(), QString("Drift in the corridor"));
    QVERIFY(enabled(w, "saveMap"));  // the trail is part of the map
    QVERIFY(a->findChild<QLabel*>("auditState")->text().contains("not saved yet"));
    QCOMPARE(result(w, [&] { w.save(); }), QString());
    auto* files = a->findChild<QLabel*>("auditFiles");
    QCOMPARE(result(w, [&] { a->findChild<QPushButton*>("auditCheck")->click(); }), QString());
    QVERIFY(files->text().contains("are those that the program saved"));
    std::ofstream((folder + "/history.csv").toStdString(), std::ios::app) << "placed,,,,\n";
    QCOMPARE(result(w, [&] { w.checkSavedFiles(); }), QString());
    QVERIFY(files->text().contains("history.csv was changed"));
    QCOMPARE(result(w, [&] { w.exportTrailTo(at("trail.html")); }), QString());
    QFile page(at("trail.html"));
    QVERIFY(page.open(QFile::ReadOnly));
    const QString html = QString::fromUtf8(page.readAll());
    QVERIFY(html.contains("Drift in the corridor") && html.contains("history.csv was changed"));
    MainWindow again;
    QCOMPARE(result(again, [&] { again.openMapAt(folder); }), QString());
    QVERIFY(again.statusBar()->currentMessage().startsWith("Careful: history.csv was changed"));
    QCOMPARE(QString::fromStdString(again.trail().steps().back().step), QString("outside"));
  }

  void exportsAreInTheTrail() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    addThree(w);
    const QString folder = at("exported");
    QCOMPARE(result(w, [&] { w.exportMapTo(at("early.las")); }), QString());
    QVERIFY(w.statusBar()->currentMessage().contains("Save the map to keep this in its audit trail"));
    QCOMPARE(result(w, [&] { w.adjustMap(); }), QString());
    QCOMPARE(result(w, [&] { w.saveMapTo(folder); }), QString());
    const auto onDisk = [&] { return readTrail(folder.toStdString()); };
    // Each kind, kept at once although the map is not saved again.
    const std::vector<std::pair<QString, std::function<void(QString)>>> kinds = {
        {"late.las", [&](QString p) { w.exportMapTo(p); }},
        {"late.csv", [&](QString p) { w.exportTrajectoryTo(p); }},
        {"points.csv", [&](QString p) { w.exportLandmarksTo(p); }},
        {"late.dxf", [&](QString p) { w.exportControlLinesTo(p); }},
        {"errors-late.csv", [&](QString p) { w.exportPointErrorsTo(p); }},
        {"late.html", [&](QString p) { w.exportReportTo(p, {}); }}};
    std::size_t steps = w.trail().lines.size();
    for (const auto& [name, write] : kinds) {
      QCOMPARE(result(w, [&, write = write, name = name] { write(at(name.toUtf8())); }), QString());
      QVERIFY(!w.statusBar()->currentMessage().contains("Save the map"));
      QCOMPARE(w.trail().lines.size(), ++steps);
      QCOMPARE(onDisk().lines, w.trail().lines);
      const auto last = w.trail().steps().back();
      QCOMPARE(QString::fromStdString(last.step + " " + last.files.at(0).name), "export " + name);
      QCOMPARE(last.files[0].sha256, fingerprintFile(at(name.toUtf8()).toStdString()).sha256);
    }
    QVERIFY(!enabled(w, "saveMap"));
    QCOMPARE(w.exports().size(), 1 + int(kinds.size()));
    QVERIFY(checkTrail(w.trail()).empty() && checkFiles(w.trail(), folder.toStdString()).empty());
    // An edit before an export can still be undone, and the trail names the right step.
    w.selectStretch(1, 2);
    QCOMPARE(result(w, [&] { w.editPath({{0.5, 0, 0}, {0, 0, 0}}, 0); }), QString());
    const std::size_t edit = w.trail().lines.size();
    QCOMPARE(result(w, [&] { w.exportMapTo(at("edited.las")); }), QString());
    QCOMPARE(onDisk().lines.size(), steps);  // the folder has not got that edit
    w.undo();
    QCOMPARE(w.trail().steps().back().about, std::vector<std::size_t>{edit});
    // What cannot be kept there makes the map one to save.
    QCOMPARE(result(w, [&] { w.save(); }), QString());
    QVERIFY(QFile::remove(folder + "/audit-trail.csv"));
    QCOMPARE(result(w, [&] { w.exportMapTo(at("again.las")); }), QString());
    QVERIFY(w.statusBar()->currentMessage().contains("has no audit trail yet") && enabled(w, "saveMap"));
  }

  void sealsFilesAndChecksThem() {
    MainWindow w;
    QVERIFY(menuLine(w, {"Tools", "Seal files…"})->isEnabled());  // files from elsewhere can be sealed too
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    const QString folder = at("sealed-map");
    QCOMPARE(result(w, [&] { w.saveMapTo(folder); }), QString());
    QCOMPARE(result(w, [&] { w.exportMapTo(at("sealed.las")); }), QString());
    {
      SealDialog d(w.exports(), "Jane Doe");
      auto* make = d.findChild<QDialogButtonBox*>()->button(QDialogButtonBox::Ok);
      auto* missing = d.findChild<QLabel*>("sealMissing");
      d.findChild<QLineEdit*>("sealName")->setText("Jane Doe");
      d.findChild<QLineEdit*>("sealPsm")->clear();
      QCOMPARE(d.files(), w.exports());
      QVERIFY(!make->isEnabled());
      QCOMPARE(missing->text(), QString("Still needed: the PSM number, a description"));
      d.findChild<QLineEdit*>("sealPsm")->setText(" LS1 ");
      d.findChild<QLineEdit*>("sealDescription")->setText("Survey");
      QVERIFY(make->isEnabled() && missing->text().isEmpty());
      d.addFiles(d.files());  // not twice
      QCOMPARE(d.files().size(), 1);
      d.findChild<QListWidget*>("sealFiles")->selectAll();
      d.findChild<QPushButton*>("sealRemove")->click();
      QVERIFY(d.files().isEmpty() && !make->isEnabled());
      d.addFiles(w.exports());
      make->click();
      QCOMPARE(d.result(), int(QDialog::Accepted));
      QCOMPARE(QString::fromStdString(d.signer().psm), QString("LS1"));
      QCOMPARE(SealDialog({}, "").findChild<QLineEdit*>("sealPsm")->text(), QString("LS1"));  // kept
      const std::string before = w.trail().fingerprint();
      QCOMPARE(result(w, [&] { w.sealTo(at("signature.txt"), d.signer(), d.files()); }), QString());
      QFile file(at("signature.txt"));
      QVERIFY(file.open(QFile::ReadOnly) && file.readAll().contains(before.c_str()));
    }
    QVERIFY(QFile::exists(at("signature-to-sign.html")));
    QVERIFY(w.statusBar()->currentMessage().contains("print, sign, date and seal signature-to-sign.html"));
    QVERIFY(!w.statusBar()->currentMessage().contains("Careful"));
    QCOMPARE(QString::fromStdString(w.trail().steps().back().step), QString("seal"));
    QCOMPARE(readTrail(folder.toStdString()).lines, w.trail().lines);
    w.show();
    w.showTrail();
    const auto* steps = w.findChild<QTableWidget*>("auditSteps");
    QVERIFY(steps->item(steps->rowCount() - 1, 3)->text().startsWith("signature.txt, sealed.las. "));
    QCOMPARE(result(w, [&] { w.checkSealAt(at("signature.txt")); }), QString());
    auto* box = w.findChild<QMessageBox*>("sealResult");
    QVERIFY(box && box->text().startsWith("Every listed file is as it was") && box->informativeText().contains("Jane Doe"));
    delete box;
    std::ofstream(at("sealed.las").toStdString(), std::ios::app) << "x";
    QCOMPARE(result(w, [&] { w.checkSealAt(at("signature.txt")); }), QString());
    box = w.findChild<QMessageBox*>("sealResult");
    QVERIFY(box && box->informativeText().contains("sealed.las is not the file that was sealed"));
    delete box;
    QCOMPARE(result(w, [&] { w.sealTo(at("second.txt"), {"Jane", "1", "Survey", ""}, {at("sealed.las")}); }), QString());
    QVERIFY(w.statusBar()->currentMessage().contains("Careful: sealed.las is not as it was exported last"));
    QVERIFY(!result(w, [&] { w.sealTo(at("third.txt"), {"Jane", "1", "Survey", ""}, {at("nothing.las")}); }).isEmpty());
  }

  void adjustExplainsWhatIsMissing() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    QCOMPARE(result(w, [&] { w.addLandmark(0, "A", Eigen::Vector3d(0, 1, 0)); }), QString());
    QVERIFY(result(w, [&] { w.adjustMap(); }).contains("at least two"));
    QVERIFY(w.map().trajectory.back().position.y() > 1.9);
  }

  void sameNameAddsASighting() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    QCOMPARE(result(w, [&] { w.addLandmark(0, "A", {}); }), QString());
    QCOMPARE(result(w, [&] { w.addLandmark(9, "A", {}); }), QString());
    QCOMPARE(int(w.map().landmarks.size()), 1);
    QCOMPARE(int(w.map().landmarks[0].seen.size()), 2);
    QVERIFY(!result(w, [&] { w.addLandmark(9, "a,b", {}); }).isEmpty());
    QCOMPARE(result(w, [&] { w.removeLandmark(0); }), QString());
    QVERIFY(w.map().landmarks.empty());
  }

  void importsSurveyedCoordinates() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    QCOMPARE(result(w, [&] { w.addLandmark(0, "A", {}); }), QString());
    std::ofstream(at("survey.csv").toStdString()) << "name,x,y,z\nA,1,2,3\nB,4,5,6\n";
    QCOMPARE(result(w, [&] { w.importLandmarksFrom(at("survey.csv")); }), QString());
    QCOMPARE(int(w.map().landmarks.size()), 2);
    QCOMPARE(w.map().landmarks[0].surveyed->y(), 2.0);
    std::ofstream(at("bad.csv").toStdString()) << "A,1\n";
    QVERIFY(result(w, [&] { w.importLandmarksFrom(at("bad.csv")); }).contains("line 1"));
  }

  void savesAndExports() {
    MainWindow w;
    QVERIFY(!enabled(w, "saveMap") && !enabled(w, "exportTrajectory") && !enabled(w, "exportLandmarks"));
    const QString source = driftedFolder();
    QCOMPARE(result(w, [&] { w.openMapAt(source); }), QString());
    QVERIFY(enabled(w, "saveMapAs") && enabled(w, "exportTrajectory") && !enabled(w, "exportLandmarks"));
    addThree(w);
    QCOMPARE(result(w, [&] { w.adjustMap(); }), QString());
    QVERIFY(enabled(w, "exportLandmarks"));
    QCOMPARE(result(w, [&] { w.exportTrajectoryTo(at("path.csv")); }), QString());
    QCOMPARE(result(w, [&] { w.exportLandmarksTo(at("marks.csv")); }), QString());
    QVERIFY(QFile::exists(at("path.csv")) && QFile::exists(at("marks.csv")));
    QVERIFY(result(w, [&] { w.saveMapTo(source); }).contains("already contains files"));
    QCOMPARE(result(w, [&] { w.saveMapTo(at("adjusted")); }), QString());
    MainWindow again;
    QCOMPARE(result(again, [&] { again.openMapAt(at("adjusted")); }), QString());
    QCOMPARE(int(again.map().landmarks.size()), 3);
    QVERIFY(std::abs(again.map().trajectory.back().position.y()) < 0.1);
  }

  void saveIsReadyWhenThereIsSomethingToSave() {
    MainWindow w;
    auto* button = w.findChild<QToolButton*>("saveButton");
    QVERIFY(button);
    const auto ready = [&](bool save, bool as) {
      return enabled(w, "saveMap") == save && button->isEnabled() == save && enabled(w, "saveMapAs") == as &&
             enabled(w, "closeMap") == as;
    };
    QVERIFY(ready(false, false));
    const QString folder = driftedFolder();
    QCOMPARE(result(w, [&] { w.openMapAt(folder); }), QString());
    QVERIFY(ready(false, true) && !w.isWindowModified());  // it is on disk already
    addThree(w);
    QVERIFY(ready(true, true) && w.isWindowModified());
    if (qEnvironmentVariableIsSet("SAVE_PICTURE")) {
      w.resize(1300, 750), w.show();
      QTest::qWait(300);
      w.grab().save(qEnvironmentVariable("SAVE_PICTURE"));
      QMenu* file = w.menuBar()->actions().front()->menu();
      file->popup({0, 0});
      QTest::qWait(100);
      file->grab().save(qEnvironmentVariable("SAVE_PICTURE") + ".menu.png");
      file->hide();
    }
    QCOMPARE(result(w, [&] { button->click(); }), QString());  // to where it came from, without asking
    QVERIFY(ready(false, true) && !w.isWindowModified());
    QCOMPARE(int(openMap(folder.toStdString()).landmarks.size()), 3);
    QVERIFY(openMap((folder + "/previous-version").toStdString()).landmarks.empty());
    // After Save as, Save goes to the new folder.
    QCOMPARE(result(w, [&] { w.saveMapTo(at("elsewhere")); }), QString());
    w.removeLandmark(0);
    QCOMPARE(result(w, [&] { w.findChild<QAction*>("saveMap")->trigger(); }), QString());
    QCOMPARE(int(openMap(at("elsewhere").toStdString()).landmarks.size()), 2);
    QCOMPARE(int(openMap(folder.toStdString()).landmarks.size()), 3);
    giveFeetControl(w);  // whose unit the folder records
    QVERIFY(ready(true, true));
  }

  void closingAMapLeavesTheProgramOpen() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    w.show();
    w.setView(View::Fpv);
    w.findChild<QAction*>("closeMap")->trigger();
    QVERIFY(w.isVisible() && !w.map().cloud && w.map().trajectory.empty() && w.scene().pointCount(Layer::Map) == 0);
    QVERIFY(w.scene().pointCount(Layer::Path) == 0 && w.scene().view() != View::Fpv);
    QCOMPARE(w.findChild<QLabel*>("mapInfo")->text(), QString("None open"));
    for (const char* name : {"saveMap", "saveMapAs", "closeMap", "export", "undo", "report", "trajectoryEditor"})
      QVERIFY2(!enabled(w, name), name);
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());  // and another can be opened
    QVERIFY(w.scene().pointCount(Layer::Map) > 0);
  }

  void closingOffersToSave() {
    MainWindow w;
    const QString folder = driftedFolder();
    QCOMPARE(result(w, [&] { w.openMapAt(folder); }), QString());
    addThree(w);
    const auto answer = [&](QMessageBox::StandardButton b) {
      QTimer::singleShot(0, &w, [&w, b] {
        auto* box = w.findChild<QMessageBox*>("unsavedBox");
        QVERIFY(box && box->button(b));
        box->button(b)->click();
      });
      w.findChild<QAction*>("closeMap")->trigger();
    };
    answer(QMessageBox::Cancel);
    QVERIFY(w.map().cloud);
    answer(QMessageBox::Save);
    QVERIFY(!w.map().cloud);
    QCOMPARE(int(openMap(folder.toStdString()).landmarks.size()), 3);
    // If it cannot be saved, it stays open.
    QCOMPARE(result(w, [&] { w.openMapAt(folder); }), QString());
    w.removeLandmark(0);
    QVERIFY(QDir(folder).removeRecursively());
    std::ofstream(folder.toStdString()) << "a file in its place";
    answer(QMessageBox::Save);
    QVERIFY(w.map().cloud && enabled(w, "saveMap"));
    answer(QMessageBox::Discard);
    QVERIFY(!w.map().cloud);
  }

  void picksThePointUnderTheCursor() {
    Scene scene;
    scene.window()->SetSize(400, 400);
    MapCloud::Ptr c(new MapCloud);
    for (float x : {-1.f, 0.f, 1.f}) {
      pcl::PointXYZI p;
      p.x = x;
      p.y = p.z = p.intensity = 0;
      c->push_back(p);
    }
    scene.setMap(c);
    scene.frameAll();
    QCOMPARE(int(scene.pick(200, 200).value_or(99)), 1);
    QVERIFY(!scene.pick(200, 390));
    QVERIFY(!scene.pick(230, 200));  // between points
    scene.setVisible(Layer::Map, false);
    QVERIFY(!scene.pick(200, 200));
  }

  void draggingIsNotAClick() {
    Scene scene;
    vtkNew<vtkRenderWindowInteractor> mouse;
    mouse->SetRenderWindow(scene.window());
    int clicks = 0;
    scene.onClick([&](int x, int y) { clicks += x == 50 && y == 60; });
    scene.watchClicks(mouse);
    const auto press = [&](int x, int y) {
      mouse->SetEventPosition(x, y);
      mouse->InvokeEvent(vtkCommand::LeftButtonPressEvent);
    };
    const auto release = [&](int x, int y) {
      mouse->SetEventPosition(x, y);
      mouse->InvokeEvent(vtkCommand::LeftButtonReleaseEvent);
    };
    press(50, 60);
    release(50, 60);
    QCOMPARE(clicks, 1);
    press(10, 60);
    release(50, 60);
    QCOMPARE(clicks, 1);
  }

  void flatEditingKeepsHeightAndTilt() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    QVERIFY(!pressable(w, "moveStretch"));
    w.selectStretch(60, 40);
    QVERIFY(pressable(w, "moveStretch") && pressable(w, "deleteStretch"));
    w.setFlat(true);
    QVERIFY(!w.findChild<QDoubleSpinBox*>("shiftZ")->isEnabled());
    QCOMPARE(result(w, [&] { w.editPath({{0, -1, 5}, {0.2, 0.2, 0}}, 10); }), QString());
    QVERIFY(std::abs(w.map().trajectory[50].position.y() - (0.0002 * 2500 - 1)) < 1e-6);
    QCOMPARE(w.map().trajectory[50].position.z(), 0.0);
    QCOMPARE(w.map().trajectory[50].rollPitchYaw.x(), 0.0);
    w.setFlat(false);
    QVERIFY(w.selection() && w.selection()->first() == 40);  // carried over
    QVERIFY(w.findChild<QDoubleSpinBox*>("shiftZ")->isEnabled());
    QCOMPARE(result(w, [&] { w.editPath({{0, 0, 5}, {0, 0, 0}}, 10); }), QString());
    QVERIFY(std::abs(w.map().trajectory[50].position.z() - 5) < 1e-6);
  }

  void undoGoesBackStepByStep() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    QVERIFY(!enabled(w, "undo"));
    addThree(w);
    w.selectStretch(40, 60);
    QCOMPARE(result(w, [&] { w.editPath({{0, 1, 0}, {0, 0, 0}}, 10); }), QString());
    QCOMPARE(result(w, [&] { w.adjustMap(); }), QString());
    QVERIFY(w.map().origin);
    QCOMPARE(result(w, [&] { w.undo(); }), QString());
    QVERIFY(!w.map().origin);
    QVERIFY(std::abs(w.map().trajectory[50].position.y() - 1.5) < 1e-6);
    QCOMPARE(result(w, [&] { w.undo(); }), QString());
    QVERIFY(std::abs(w.map().trajectory[50].position.y() - 0.5) < 1e-6);
    QCOMPARE(int(w.map().landmarks.size()), 3);
    QCOMPARE(result(w, [&] { w.undo(); }), QString());
    QCOMPARE(int(w.map().landmarks.size()), 2);
    for (int i = 0; i < 2; ++i) QCOMPARE(result(w, [&] { w.undo(); }), QString());
    QVERIFY(!enabled(w, "undo"));
  }

  void adjustKeepsPathEdits() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    addThree(w);
    w.selectStretch(20, 30);
    QCOMPARE(result(w, [&] { w.deleteSelected(); }), QString());
    QCOMPARE(int(w.map().trajectory.size()), 90);
    QVERIFY(!w.selection());
    QCOMPARE(result(w, [&] { w.adjustMap(); }), QString());
    QCOMPARE(int(w.map().trajectory.size()), 90);
    QVERIFY(std::abs(w.map().trajectory.back().position.y()) < 0.1);
  }

  void resetAfterDeletingPutsLandmarksBackOnTheirKeyframes() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    addThree(w);
    w.selectStretch(20, 30);
    QCOMPARE(result(w, [&] { w.deleteSelected(); }), QString());
    QCOMPARE(int(w.map().landmarks[1].seen[0].keyframe), 39);
    QCOMPARE(result(w, [&] { w.resetMap(); }), QString());
    QCOMPARE(int(w.map().trajectory.size()), 101);
    QCOMPARE(int(w.map().landmarks[1].seen[0].keyframe), 50);
    QCOMPARE(result(w, [&] { w.undo(); }), QString());
    QCOMPARE(int(w.map().trajectory.size()), 90);
  }

  void openingAMapForgetsSelectionAndUndo() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    addThree(w);
    w.selectStretch(1, 5);
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    QVERIFY(!w.selection() && !enabled(w, "undo"));
  }

  void landmarksWithoutHeightAndAdvice() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    auto* advice = w.findChild<QListWidget*>("advice");
    QCOMPARE(advice->count(), 0);
    for (int k : {0, 25, 50, 75, 100})
      QCOMPARE(result(w, [&] { w.addLandmark(k, "P" + QString::number(k), Eigen::Vector3d(k, k == 50 ? 9 : 1, 0), false); }),
               QString());
    QVERIFY(w.findChild<QTableWidget*>("landmarkTable")->item(0, 4)->text().endsWith("–"));
    QCOMPARE(advice->count(), 1);
    QVERIFY(advice->item(0)->text().contains("height"));
    QCOMPARE(result(w, [&] { w.adjustMap(); }), QString());
    QCOMPARE(advice->count(), 2);
    QVERIFY(advice->item(0)->text().startsWith("Check P50"));
    QVERIFY(advice->item(0)->data(Qt::UserRole).toInt() == 50);
  }

  void flatViewLooksStraightDown() {
    Scene scene;
    scene.window()->SetSize(400, 400);
    MapCloud::Ptr c(new MapCloud);
    for (float z : {0.f, 10.f}) {  // a roof exactly above the ground
      pcl::PointXYZI p;
      p.x = p.y = p.intensity = 0;
      p.z = z;
      c->push_back(p);
      p.x = 5;
      c->push_back(p);
    }
    scene.setMap(c, {-2, -2, 8, 8});
    scene.frameAll();
    scene.setFlat(true);
    scene.frameAll();
    const Eigen::Vector2d low = scene.toPixels({0, 0, 0}), high = scene.toPixels({0, 0, 10});
    QVERIFY((low - high).norm() < 1e-6);
    QVERIFY(scene.toPixels({5, 0, 0}).x() > low.x() + 50);                  // x to the right
    QVERIFY(scene.toPixels({0, 1, 0}).y() > low.y());                       // y up
    QCOMPARE(int(scene.pick(int(low.x()), int(low.y())).value_or(99)), 2);  // the roof is in the way
    scene.setSlice(std::pair{-3.f, 1.f});
    QCOMPARE(int(scene.shownPoints()), 2);
    QCOMPARE(int(scene.pick(int(low.x()), int(low.y())).value_or(99)), 0);
    scene.setSlice({});
    QCOMPARE(int(scene.shownPoints()), 4);
    // Dragging moves the view but cannot turn it.
    vtkNew<vtkRenderWindowInteractor> mouse;
    mouse->SetRenderWindow(scene.window());
    scene.watchClicks(mouse);
    drag(mouse, {200, 200}, {260, 230});
    QVERIFY((scene.toPixels({0, 0, 0}) - scene.toPixels({0, 0, 10})).norm() < 1e-6);
    QVERIFY((scene.toPixels({0, 0, 0}) - low - Eigen::Vector2d(60, 30)).norm() < 2);
  }

  void handlesReportWhatWasDragged() {
    Scene scene;
    scene.window()->SetSize(400, 400);
    std::vector<TrajectoryPoint> path;
    for (int i = 0; i <= 10; ++i) path.push_back({double(i), {double(i), 0, 0}});
    MapCloud::Ptr c(new MapCloud);
    c->resize(2);
    (*c)[1].x = 10;
    scene.setMap(c);
    scene.setLine(Layer::Path, path);
    scene.setFlat(true);
    scene.frameAll();
    vtkNew<vtkRenderWindowInteractor> mouse;
    mouse->SetRenderWindow(scene.window());
    scene.watchClicks(mouse);
    const Eigen::Vector3d center(5, 0, 0);
    const auto at = [&](double x, double y) { return scene.toPixels(center + scene.handleSize() * Eigen::Vector3d(x, y, 0)); };
    QCOMPARE(int(scene.pickPath(int(scene.toPixels({3, 0, 0}).x()), 203).value_or(99)), 3);
    QVERIFY(!scene.pickPath(200, 300));

    PathChange last;
    int done = 0, clicks = 0;
    scene.onDrag([&](const PathChange& change, bool end) { last = change, done += end; });
    scene.onClick([&](int, int) { ++clicks; });
    drag(mouse, at(0.9, 0), at(0.9, 0) + Eigen::Vector2d(50, 0));
    QCOMPARE(done, 0);  // no handles yet, so that turned into moving the view
    scene.setHandles(center);
    const double meter = (scene.toPixels({1, 0, 0}) - scene.toPixels({0, 0, 0})).x();

    drag(mouse, at(0.9, 0), at(0.9, 0) + Eigen::Vector2d(50, 40));  // the x arrow ignores y
    QCOMPARE(done, 1);
    QVERIFY(std::abs(last.shift.x() - 50 / meter) < 2 / meter && last.shift.y() == 0);
    drag(mouse, at(0, 0), at(0, 0) + Eigen::Vector2d(30, -20));  // the square moves freely
    QVERIFY(std::abs(last.shift.x() - 30 / meter) < 2 / meter && std::abs(last.shift.y() + 20 / meter) < 2 / meter);
    const double r = 0.7 * std::sqrt(0.5);
    drag(mouse, at(r, r), at(-r, r));  // a quarter turn to the left on the ring
    QVERIFY(std::abs(last.turn.z() - M_PI / 2) < 0.05 && last.shift.isZero() && last.turn.x() == 0);
    QCOMPARE(clicks, 0);

    scene.setFlat(false);  // now there is a height arrow as well
    const Eigen::Vector2d top = scene.toPixels(center + scene.handleSize() * Eigen::Vector3d(0, 0, 0.9));
    drag(mouse, top, top + Eigen::Vector2d(0, 30));
    QVERIFY(last.shift.z() > 0 && last.shift.x() == 0 && last.turn.isZero());
  }

  void topSideAndPerspective() {
    MainWindow w;
    w.resize(1200, 800);
    w.show();
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    const auto button = [&](const char* name) { return w.findChild<QToolButton*>(name); };
    auto* bar = w.findChild<QWidget*>("viewBar");
    QVERIFY(bar->isVisible() && bar->y() < 20);
    QVERIFY(std::abs(bar->geometry().center().x() - bar->parentWidget()->width() / 2) <= 1);
    QVERIFY(button("viewPerspective")->isChecked());
    Scene& s = w.scene();
    s.window()->SetSize(1200, 800);  // stays 0 where there is no OpenGL, as on the CI machine
    const auto along = [&](const Eigen::Vector3d& axis) -> Eigen::Vector2d {  // on screen
      const Eigen::Vector3d at = w.map().trajectory[50].position;
      return (s.toPixels(at + axis) - s.toPixels(at)).normalized();
    };
    const Eigen::Vector3d x(1, 0, 0), y(0, 1, 0), z(0, 0, 1);
    const Eigen::Vector2d right(1, 0), up(0, 1);

    button("viewTop")->click();
    QVERIFY(s.isFlat() && w.findChild<QAction*>("view2d")->isChecked());
    QVERIFY(along(x).isApprox(right, 1e-6) && along(y).isApprox(up, 1e-6));

    button("viewSide")->click();
    QVERIFY(!s.isFlat() && w.findChild<QAction*>("view3d")->isChecked() && button("viewSide")->isChecked());
    QVERIFY(along(x).isApprox(right, 1e-6) && along(z).isApprox(up, 1e-6));
    button("viewSide")->click();  // the next side
    QVERIFY(along(y).isApprox(right, 1e-6) && along(z).isApprox(up, 1e-6));
    for (int i = 0; i < 3; ++i) button("viewSide")->click();
    QVERIFY(along(x).isApprox(right, 1e-6));  // all the way round

    // Raising a stretch with its handle, seen from the side.
    w.selectStretch(40, 60);
    const double before = w.map().trajectory[50].position.z();
    const Eigen::Vector3d center = middleOf(w.map(), *w.selection());
    const Eigen::Vector2d top = s.toPixels(center + s.handleSize() * 0.6 * z);
    QCOMPARE(result(w, [&] { drag(s.window()->GetInteractor(), top, top + Eigen::Vector2d(0, 40)); }), QString());
    QVERIFY(w.map().trajectory[50].position.z() > before + 0.1);
    QVERIFY(std::abs(w.map().trajectory[50].position.x() - 50) < 1e-9);

    w.findChild<QAction*>("view3d")->trigger();
    QVERIFY(s.view() == View::Perspective && button("viewPerspective")->isChecked());
    w.findChild<QAction*>("view2d")->trigger();
    QVERIFY(button("viewTop")->isChecked());
  }

  void firstPersonRidesThePath() {
    Scene s;
    s.setView(View::Fpv);
    QVERIFY(s.view() == View::Perspective);  // there is no path to be on
    std::vector<TrajectoryPoint> path;
    for (int i = 0; i <= 10; ++i) path.push_back({double(i), {i * 2.0, 0, 1}});  // east, then north
    for (int i = 1; i <= 10; ++i) path.push_back({10.0 + i, {20, i * 2.0, 1}});
    s.window()->SetSize(800, 600);
    s.setLine(Layer::Path, path);
    s.setView(View::Fpv);
    QVERIFY(s.view() == View::Fpv && !s.isFlat());
    const Eigen::Vector2d middle(400, 300);
    const auto seen = [&](double x, double y, double z) { return s.toPixels({x, y, z}); };
    const double eye = 1.4;
    QVERIFY((seen(30, 0, eye) - middle).norm() < 1);                     // straight ahead, along the path
    QVERIFY(seen(10, 3, eye).x() < 400 && seen(10, -3, eye).x() > 400);  // left is left
    QVERIFY(seen(10, 0, 3).y() > 300 && seen(-10, 0, eye).x() < -1e5);   // up is up; nothing from behind
    s.ride(5);
    QCOMPARE(s.along(), 2.5);
    s.ride(-1);
    QCOMPARE(s.along(), 2.0);
    s.ride(25);  // round the corner
    QCOMPARE(s.along(), 14.5);
    QVERIFY((seen(20, 60, eye) - middle).norm() < 1);
    s.look(M_PI / 2, 0);
    QVERIFY((seen(-60, 9, eye) - middle).norm() < 1);  // west
    s.look(0, 10);                                     // no farther than straight up
    s.ride(1000);
    QCOMPARE(s.along(), 20.0);
    s.ride(-1000);
    QCOMPARE(s.along(), 0.0);
    s.setAlong(5);
    s.setView(View::Top);  // from outside again, around the same place
    QVERIFY((seen(10, 0, 1) - middle).norm() < 1);
    s.setView(View::Fpv);
    QCOMPARE(s.along(), 5.0);
    s.lookAt({20, 9, 0});
    QVERIFY(s.along() >= 14 && s.along() <= 15);
    s.setLine(Layer::Path, {});
    QVERIFY(s.view() == View::Perspective);
  }

  void firstPersonControls() {
    MainWindow w;
    auto* fpv = w.findChild<QToolButton*>("viewFpv");
    auto* bar = w.findChild<QWidget*>("rideBar");
    QVERIFY(!fpv->isEnabled() && bar->isHidden());
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    Scene& s = w.scene();
    s.window()->SetSize(800, 600);
    fpv->click();
    QVERIFY(s.view() == View::Fpv && fpv->isChecked() && !bar->isHidden());
    auto* slider = w.findChild<QSlider*>("rideSlider");
    QCOMPARE(slider->maximum(), 100);
    slider->setValue(30);
    QCOMPARE(s.along(), 30.0);
    QCOMPARE(w.findChild<QLabel*>("rideAt")->text(), QString("31 of 101"));
    s.window()->GetInteractor()->InvokeEvent(vtkCommand::MouseWheelForwardEvent);
    QVERIFY(s.along() > 30.5 && slider->value() == 31);
    const double before = s.toPixels(w.map().trajectory[60].position).x();
    drag(s.window()->GetInteractor(), {400, 300}, {500, 300});
    QVERIFY(std::abs(s.toPixels(w.map().trajectory[60].position).x() - before - 100) < 25);  // the picture follows the mouse
    QTest::keyClick(&w, Qt::Key_Down);
    QVERIFY(slider->value() == 30);
    QTest::keyClick(&w, Qt::Key_Space);
    auto* play = w.findChild<QToolButton*>("play");
    QVERIFY(play->isChecked());
    QTRY_VERIFY(slider->value() > 31);
    w.findChild<QToolButton*>("viewTop")->click();
    QVERIFY(!play->isChecked() && bar->isHidden() && s.isFlat());
    fpv->click();
    slider->setValue(99);
    play->click();
    QTRY_VERIFY(!play->isChecked());  // stops at the end
    QCOMPARE(slider->value(), 100);
  }

  void settingsFormChangesOnlyWhatIsEdited() {
    Config c;
    c.imuAccNoise = 0.0001234567f;
    c.extrinsicRot << 0, -1, 0, 1, 0, 0, 0, 0, 1;
    SettingsDialog d(c, c);
    saveConfig(c, at("a.yaml").toStdString());
    saveConfig(d.config(), at("b.yaml").toStdString());
    const auto text = [&](const char* name) {
      QFile f(at(name));
      return f.open(QIODevice::ReadOnly) ? f.readAll() : QByteArray();
    };
    QVERIFY(!text("a.yaml").isEmpty());
    QCOMPARE(text("a.yaml"), text("b.yaml"));

    auto* spacing = d.findChild<QLineEdit*>("mappingSurfLeafSize");
    auto* ok = d.findChild<QDialogButtonBox*>()->button(QDialogButtonBox::Ok);
    spacing->setText("0.25");
    d.findChild<QLineEdit*>("extrinsicTrans")->setText("1, 2, 3.5");
    d.findChild<QCheckBox*>("loopClosureEnableFlag")->setChecked(false);
    d.findChild<QCheckBox*>("loopClosureForce")->setChecked(true);
    QVERIFY(!d.findChild<UnitsBox*>("units"));  // not a setting
    QCOMPARE(d.config().mappingSurfLeafSize, 0.25f);
    QCOMPARE(d.config().extrinsicTrans.z(), 3.5);
    QVERIFY(!d.config().loopClosureEnableFlag && d.config().loopClosureForce && ok->isEnabled());
    for (const char* wrong : {"0", "-1", "abc", ""}) {
      spacing->setText(wrong);
      QVERIFY(!ok->isEnabled());
      QVERIFY(d.findChild<QLabel*>("problem")->text().contains("mappingSurfLeafSize"));
    }
    d.findChild<QPushButton*>("restore")->click();
    QVERIFY(ok->isEnabled());
    QCOMPARE(d.config().mappingSurfLeafSize, c.mappingSurfLeafSize);
  }

  void presetsFillInOnlyTheTuning() {
    Config c = presetConfig("velodyne/vlp16");
    c.imuTopic = "/mine";
    SettingsDialog d(c, c);
    auto* preset = d.findChild<QComboBox*>("preset");
    const auto choose = [&](const char* label) {
      preset->setCurrentText(label);
      emit preset->activated(preset->currentIndex());
    };
    const auto text = [&](const Config& config) {
      saveConfig(config, at("preset.yaml").toStdString());
      QFile f(at("preset.yaml"));
      return f.open(QIODevice::ReadOnly) ? QString(f.readAll()) : QString();
    };
    QCOMPARE(preset->currentText(), QString("Your own values"));

    d.findChild<QLineEdit*>("imuGravity")->setText("9.79");  // other edits stay
    choose("Medium accuracy, fast");
    Config expected = c;
    expected.imuGravity = 9.79f;
    expected.lidarMaxRange = 50, expected.odometrySurfLeafSize = expected.mappingSurfLeafSize = 0.3f;
    expected.mappingCornerLeafSize = 0.15f, expected.mappingProcessInterval = 0.1;
    expected.surroundingkeyframeAddingDistThreshold = 0.5f, expected.surroundingkeyframeAddingAngleThreshold = 0.1f;
    expected.surroundingKeyframeSearchRadius = 30, expected.historyKeyframeSearchRadius = 10;
    expected.historyKeyframeSearchNum = 15;
    QCOMPARE(text(d.config()), text(expected));
    QCOMPARE(preset->currentText(), QString("Medium accuracy, fast"));
    QVERIFY(!d.findChild<QLabel*>("aboutPreset")->text().isEmpty());

    // The name shown follows the values, also when the form is opened again.
    SettingsDialog again(d.config(), c);
    QCOMPARE(again.findChild<QComboBox*>("preset")->currentText(), QString("Medium accuracy, fast"));
    d.findChild<QLineEdit*>("mappingSurfLeafSize")->setText("0.35");
    QCOMPARE(preset->currentText(), QString("Your own values"));
    choose("Survey grade");
    QCOMPARE(d.config().surroundingkeyframeAddingDistThreshold, 0.1f);
    QCOMPARE(d.config().lidarMaxRange, c.lidarMaxRange);
    d.findChild<QPushButton*>("restore")->click();
    QCOMPARE(text(d.config()), text(c));

    // Never beyond the range of the sensor, and always settings that can work.
    for (const auto& sensor : sensorPresets()) {
      const Config s = presetConfig(sensor.name);
      SettingsDialog form(s, s);
      for (int i = 1; i < form.findChild<QComboBox*>("preset")->count(); ++i) {
        emit form.findChild<QComboBox*>("preset")->activated(i);
        QVERIFY(form.config().lidarMaxRange <= s.lidarMaxRange);
        QCOMPARE(form.findChild<QComboBox*>("preset")->currentIndex(), i);
      }
    }
  }

  void imuMountingInWordsAndTurns() {
    Mounting m;
    QCOMPARE(axesInWords(m.rot), std::string("x forward; y left; z up"));
    m = turned(m, 2);  // the example in docs/guide/sensors.md: 90° to the left as seen from above
    Eigen::Matrix3d left, attitude;
    left << 0, -1, 0, 1, 0, 0, 0, 0, 1;
    attitude << 0, 1, 0, -1, 0, 0, 0, 0, 1;
    QVERIFY(m.rot == left && m.rpy == attitude);
    QCOMPARE(axesInWords(m.rot), std::string("x left; y back; z up"));
    // The words and the picture agree with what the program does to a measurement.
    Config c;
    c.extrinsicRot = m.rot, c.extrinsicRPY = m.rpy;
    ImuSample raw;
    raw.linearAcceleration = {1, 0, 0}, raw.angularVelocity.setZero(), raw.orientation = Eigen::Quaterniond(left);
    const ImuSample seen = toLidarFrame(raw, c);
    QCOMPARE(directionOf(seen.linearAcceleration), std::string("left"));
    QVERIFY(seen.orientation.angularDistance(Eigen::Quaterniond::Identity()) < 1e-6);  // the lidar is level and ahead
    QVERIFY(attitudeDisagreement(m) < 1e-6);
    for (int axis = 0; axis < 3; ++axis) {
      Mounting four = m;
      for (int i = 0; i < 4; ++i) four = turned(four, axis);
      QVERIFY(four.rot == m.rot && four.rpy == m.rpy);
      QVERIFY(turned(m, axis).rot.col(axis) == m.rot.col(axis) && rotationProblem(turned(m, axis).rot).empty());
    }
    m.rpy.setIdentity();
    QVERIFY(std::abs(attitudeDisagreement(m) - 90) < 1e-6);
    QVERIFY(rotationProblem(2 * left).find("not a rotation") != std::string::npos);
    left.col(2) *= -1;
    QVERIFY(rotationProblem(left).find("mirrors") != std::string::npos);
    QCOMPARE(directionOf({std::cos(0.5), std::sin(0.5), 0}), std::string("forward, 29° off"));
    QCOMPARE(positionInWords({0.011, 0, -0.044}), std::string("0.011 m forward, 0.044 m down of the lidar"));
  }

  void carClickOpensButDragDoesNot() {
    ImuView view;
    view.resize(500, 450);
    view.show();
    QVERIFY(QTest::qWaitForWindowExposed(&view));
    auto* picture = view.picture();
    QSignalSpy clicks(&view, &ImuView::pictureClicked);
    const QPoint middle = picture->rect().center();
    const QPointF ahead = picture->arrow(0);
    const int wait = QApplication::doubleClickInterval() + 150;
    QTest::mouseClick(picture, Qt::LeftButton, {}, middle);
    QTRY_COMPARE_WITH_TIMEOUT(clicks.count(), 1, wait * 2);
    QTest::mousePress(picture, Qt::LeftButton, {}, middle);  // a drag turns the view and opens nothing
    QMouseEvent move(QEvent::MouseMove, middle + QPoint(40, 0), Qt::NoButton, Qt::LeftButton, Qt::NoModifier);
    QApplication::sendEvent(picture, &move);
    QTest::mouseRelease(picture, Qt::LeftButton, {}, middle + QPoint(40, 0));
    QTest::qWait(wait);
    QCOMPARE(clicks.count(), 1);
    QVERIFY(picture->arrow(0) != ahead);
    const QPointF turned = picture->arrow(0);  // a shaky click: opens, and does not turn the view
    QTest::mousePress(picture, Qt::LeftButton, {}, middle);
    QMouseEvent shake(QEvent::MouseMove, middle + QPoint(2, 1), Qt::NoButton, Qt::LeftButton, Qt::NoModifier);
    QApplication::sendEvent(picture, &shake);
    QTest::mouseRelease(picture, Qt::LeftButton, {}, middle + QPoint(2, 1));
    QTRY_COMPARE_WITH_TIMEOUT(clicks.count(), 2, wait * 2);
    QVERIFY((picture->arrow(0) - turned).manhattanLength() < 1e-9);
    QTest::mouseDClick(picture, Qt::LeftButton, {}, middle);  // a double-click goes back and opens nothing
    QTest::qWait(wait);
    QCOMPARE(clicks.count(), 2);
    QVERIFY((picture->arrow(0) - ahead).manhattanLength() < 1e-9);

    // What the IMU measures, as arrows from it.
    const QImage plain = picture->grab().toImage();
    picture->setMotion(Eigen::Vector3d(1.5, 0, 9.81), Eigen::Vector3d(0, 0, 0.5));
    QVERIFY(picture->grab().toImage() != plain);
    picture->setMotion(std::nullopt, std::nullopt);
    QCOMPARE(picture->grab().toImage(), plain);
  }

  void solvesTheImuFromTheRecording() {
    // An IMU on its side: x left, y up, z forward. Still for 3 s, then pulling away while turning left.
    Eigen::Matrix3d turn;
    turn.col(0) = Eigen::Vector3d(0, 1, 0), turn.col(1) = Eigen::Vector3d(0, 0, 1), turn.col(2) = Eigen::Vector3d(1, 0, 0);
    const auto drive = [&](double pull) {
      std::vector<ImuSample> out;
      for (int i = 0; i < 500; ++i) {
        ImuSample s;
        s.stampNs = 1'000'000'000'000LL + std::int64_t(i) * 10'000'000;
        const bool moving = i >= 300;
        s.linearAcceleration = turn.transpose() * Eigen::Vector3d(moving ? pull : 0.0, 0, 9.81);
        s.angularVelocity = turn.transpose() * Eigen::Vector3d(0, 0, moving && pull > 0 ? 0.3 : 0.0);
        out.push_back(s);
      }
      return out;
    };
    const QString moving = at("imu-visual.mcap"), still = at("imu-still.mcap");
    writeBag(moving.toStdString(), {}, drive(1.5));
    writeBag(still.toStdString(), {}, drive(0));
    const auto open = [](SettingsDialog& d) {
      d.openPage("IMU");
      d.findChild<QLineEdit*>("imuTopic")->setText("/imu");
      emit d.findChild<ImuView*>("imuView")->pictureClicked();
      auto* angles = d.findChild<QDialog*>("imuAngles");
      if (!angles) return static_cast<QDialog*>(nullptr);
      angles->findChild<QPushButton*>("checkImu")->click();
      return d.findChild<QDialog*>("imuVisual");
    };

    SettingsDialog d(Config{}, Config{});
    d.setRecording(moving);
    auto* visual = open(d);
    QVERIFY(visual && visual->isVisible());
    auto* words = visual->findChild<QLabel*>("imuVisualWords");
    QVERIFY(visual->findChild<QLabel*>("imuMatrices")->text().contains("extrinsicRot"));  // as in the settings file
    QVERIFY2(words->text().contains("x left; y up; z forward"), qPrintable(words->text()));
    QVERIFY(visual->findChild<QCheckBox*>("imuRound")->isChecked());
    // The slider shows what was measured then, in the lidar's axes.
    auto* time = visual->findChild<QSlider*>("imuTime");
    auto* now = visual->findChild<QLabel*>("imuNow");
    time->setValue(400);
    QVERIFY2(now->text().contains("turning left"), qPrintable(now->text()));
    QVERIFY2(now->text().contains("forward 1.50"), qPrintable(now->text()));
    // Marking by hand: a "pull" where it stood still is no push; marking still again finds the real pull again.
    auto* plot = visual->findChild<QWidget*>("imuPlot");
    const auto drag = [&](double from, double to) {
      const auto x = [&](double s) { return int(40 + (plot->width() - 46) * s / 4.99); };
      QTest::mousePress(plot, Qt::LeftButton, {}, QPoint(x(from), plot->height() / 2));
      QTest::mouseRelease(plot, Qt::LeftButton, {}, QPoint(x(to), plot->height() / 2));
    };
    visual->findChild<QRadioButton*>("markPull")->setChecked(true);
    drag(1.2, 2.2);
    QVERIFY2(words->text().contains("no push across gravity"), qPrintable(words->text()));
    visual->findChild<QRadioButton*>("markStill")->setChecked(true);
    drag(0.2, 1.2);
    QVERIFY2(words->text().contains("x left; y up; z forward"), qPrintable(words->text()));
    visual->findChild<QPushButton*>("imuCopy")->click();
    QVERIFY(QApplication::clipboard()->text().contains("extrinsicRot: [0, 0, 1, 1, 0, 0, 0, 1, 0]"));
    visual->findChild<QPushButton*>("imuUse")->click();
    QVERIFY(!visual->isVisible());
    QCOMPARE(d.findChild<QLineEdit*>("extrinsicRot")->text(), QString("0, 0, 1, 1, 0, 0, 0, 1, 0"));
    QCOMPARE(d.findChild<QLineEdit*>("extrinsicRPY")->text(), QString("0, 1, 0, 0, 0, 1, 1, 0, 0"));
    QVERIFY(d.findChild<ImuView*>("imuView")->findChild<QLabel*>("imuWords")->text().contains("x left; y up; z forward"));

    // Readings in g, with the page's checkbox: the same solution.
    std::vector<ImuSample> inG = drive(1.5);
    for (auto& s : inG) s.linearAcceleration /= 9.81;
    const QString gPath = at("imu-in-g.mcap");
    writeBag(gPath.toStdString(), {}, inG);
    SettingsDialog g(Config{}, Config{});
    g.setRecording(gPath);
    g.openPage("IMU");
    g.findChild<QCheckBox*>("imuAccelerationInG")->setChecked(true);
    g.findChild<QLineEdit*>("imuGravity")->setText("9.81");
    auto* inGVisual = open(g);
    QVERIFY(inGVisual);
    QVERIFY(inGVisual->findChild<QLabel*>("imuVisualWords")->text().contains("x left; y up; z forward"));

    // Nothing read: no crash, nothing to use.
    ImuVisualDialog empty(ImuTrace{}, Mounting{});
    auto* emptyPlot = empty.findChild<QWidget*>("imuPlot");
    QTest::mouseClick(emptyPlot, Qt::LeftButton, {}, QPoint(50, 50));
    empty.findChild<QPushButton*>("imuPlay")->click();
    QTest::qWait(120);
    QVERIFY(!empty.findChild<QPushButton*>("imuUse")->isEnabled());

    SettingsDialog calm(Config{}, Config{});  // never pulls away: nothing to use
    calm.setRecording(still);
    auto* nothing = open(calm);
    QVERIFY(nothing);
    QVERIFY(!nothing->findChild<QPushButton*>("imuUse")->isEnabled());
    QVERIFY(nothing->findChild<QLabel*>("imuVisualWords")->text().contains("no push"));

    // An attitude that differs from the rotation on purpose (LIO-SAM's example) is kept: it cannot be measured here.
    SettingsDialog keep(Config{}, Config{});
    keep.setRecording(moving);
    keep.openPage("IMU");
    keep.findChild<QPushButton*>("lioSamExample")->click();
    auto* kept = open(keep);
    QVERIFY(kept);
    QVERIFY(kept->findChild<QLabel*>("imuVisualWords")->text().contains("attitude"));
    kept->findChild<QPushButton*>("imuUse")->click();
    QCOMPARE(keep.findChild<QLineEdit*>("extrinsicRot")->text(), QString("0, 0, 1, 1, 0, 0, 0, 1, 0"));
    // The IMU's own offset between its two sets of axes is kept: extrinsicRPY × extrinsicRot stays the same.
    QCOMPARE(keep.findChild<QLineEdit*>("extrinsicRPY")->text(), QString("0, 0, 1, 0, 1, 0, -1, 0, 0"));

    SettingsDialog none(Config{}, Config{});  // no recording: says what to do
    emit none.findChild<ImuView*>("imuView")->pictureClicked();
    none.findChild<QDialog*>("imuAngles")->findChild<QPushButton*>("checkImu")->click();
    auto* box = none.findChild<QMessageBox*>("imuVisualMessage");
    QVERIFY(box && box->text().contains("Import a recording"));
    QVERIFY(!none.findChild<QDialog*>("imuVisual"));
  }

  void turningKeepsTheImusOwnOffset() {
    Mounting m;  // LIO-SAM's example: the two rows differ on purpose
    m.rot << -1, 0, 0, 0, 1, 0, 0, 0, -1;
    m.rpy << 0, 1, 0, -1, 0, 0, 0, 0, 1;
    const Eigen::Matrix3d offset = m.rpy * m.rot;
    for (int axis = 0; axis < 3; ++axis) {
      const Mounting t = turned(m, axis);
      QVERIFY2((t.rpy * t.rot).isApprox(offset), qPrintable(QString::number(axis)));
    }
    Mounting plain;  // rows that agree still stay each other's transpose
    const Mounting t = turned(plain, 2);
    QVERIFY(t.rpy.isApprox(t.rot.transpose()));
  }

  void anglesInWordsFollowTheRotations() {
    QCOMPARE(QString::fromStdString(anglesInWords(Eigen::Matrix3d::Identity())),
             QString("IMU roll+ is lidar roll+; pitch+ is lidar pitch+; yaw+ is lidar yaw+"));
    Eigen::Matrix3d rot, rpy;  // LIO-SAM's example: the IMU turned over under the lidar, x back and z down
    rot << -1, 0, 0, 0, 1, 0, 0, 0, -1;
    rpy << 0, 1, 0, -1, 0, 0, 0, 0, 1;
    QCOMPARE(QString::fromStdString(measuredInWords(rot)), QString("IMU x points back; y left; z down"));
    QCOMPARE(QString::fromStdString(anglesInWords(rpy)),
             QString("IMU roll+ is lidar pitch+; pitch+ is lidar roll−; yaw+ is lidar yaw+"));
    Eigen::Matrix3d tilted = Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    QVERIFY(QString::fromStdString(anglesInWords(tilted)).contains("17° off"));
  }

  void anglesWindowShowsTheLioSamExample() {
    SettingsDialog d(Config{}, Config{});
    d.openPage("IMU");
    auto* rot = d.findChild<QLineEdit*>("extrinsicRot");
    auto* rpy = d.findChild<QLineEdit*>("extrinsicRPY");
    d.findChild<QPushButton*>("lioSamExample")->click();
    QCOMPARE(rot->text(), QString("-1, 0, 0, 0, 1, 0, 0, 0, -1"));
    QCOMPARE(rpy->text(), QString("0, 1, 0, -1, 0, 0, 0, 0, 1"));
    QVERIFY(!d.findChild<QLabel*>("imuProblem")->text().contains("mistake"));
    emit d.findChild<ImuView*>("imuView")->pictureClicked();
    auto* angles = d.findChild<QDialog*>("imuAngles");
    QVERIFY(angles && angles->isVisible());
    auto* words = angles->findChild<QLabel*>("anglesWords");
    QVERIFY2(words->text().contains("IMU x points back; y left; z down"), qPrintable(words->text()));
    QVERIFY(words->text().contains("IMU roll+ is lidar pitch+; pitch+ is lidar roll−; yaw+ is lidar yaw+"));
    auto* picture = angles->findChild<QWidget*>("anglesPicture");
    const QImage example = picture->grab().toImage();
    rpy->setText("1, 0, 0, 0, 1, 0, 0, 0, 1");  // follows the page
    QVERIFY(words->text().contains("IMU roll+ is lidar roll+"));
    QVERIFY(picture->grab().toImage() != example);
    auto* window = qobject_cast<AnglesWindow*>(angles);
    QVERIFY(window->showsImu() && window->showsTurns());
    rpy->setText("1, 2, 3, 4, 5, 6, 7, 8, 9");  // an attitude that is not a rotation: no turns drawn from it
    QVERIFY2(words->text().contains("IMU attitude rotation"), qPrintable(words->text()));
    QVERIFY(window->showsImu() && !window->showsTurns());
    rpy->setText("1, 0, 0, 0, 1, 0, 0, 0");  // cannot be read: nothing of the IMU shown as if current
    QVERIFY(!window->showsImu());
    rpy->setText("1, 0, 0, 0, 1, 0, 0, 0, 1");
    QVERIFY(window->showsImu() && window->showsTurns());
    rot->setText("1, 2, 3, 4, 5, 6, 7, 8, 9");  // not a rotation
    QVERIFY2(words->text().contains("IMU rotation to lidar"), qPrintable(words->text()));
    rot->setText("1, 0, 0, 0, 1, 0, 0, 0, 1");
    d.findChild<QCheckBox*>("imuHasOrientation")->setChecked(false);
    QVERIFY2(words->text().contains("gravity"), qPrintable(words->text()));
  }

  void imuPictureFollowsTheNumbers() {
    Config c;
    SettingsDialog d(c, c);
    auto* picture = d.findChild<MountingPicture*>();
    auto* rot = d.findChild<QLineEdit*>("extrinsicRot");
    auto* rpy = d.findChild<QLineEdit*>("extrinsicRPY");
    auto* words = d.findChild<QLabel*>("imuWords");
    auto* problem = d.findChild<QLabel*>("imuProblem");
    auto* match = d.findChild<QPushButton*>("matchAttitude");
    QVERIFY(words->text().contains("x forward; y left; z up") && problem->text().isEmpty() && !match->isEnabled());
    const QImage before = picture->grab().toImage();
    const QSize size = picture->size();
    const QPointF ahead = picture->arrow(0), left = picture->arrow(1);
    rot->setText("0, -1, 0, 1, 0, 0, 0, 0, 1");
    QVERIFY(words->text().contains("x left; y back; z up"));
    QCOMPARE(picture->size(), size);
    QVERIFY(picture->arrow(0) == left && (picture->arrow(1) + ahead).manhattanLength() < 1e-9);
    QVERIFY(picture->arrow(2).y() < -10);  // up on the screen
    QVERIFY(picture->grab().toImage() != before);
    QVERIFY(problem->text().contains("90°") && match->isEnabled());
    match->click();
    QCOMPARE(rpy->text(), QString("0, 1, 0, -1, 0, 0, 0, 0, 1"));
    QVERIFY(problem->text().isEmpty());
    d.findChild<QPushButton*>("turnImuZ")->click();
    QCOMPARE(rot->text(), QString("-1, 0, 0, 0, -1, 0, 0, 0, 1"));
    QCOMPARE(d.config().extrinsicRPY(0, 0), -1.0);
    rpy->setText("1, 0, 0, 0, 1, 0, 0, 0, 1");
    QVERIFY(problem->text().contains("180°"));
    d.findChild<QCheckBox*>("imuHasOrientation")->setChecked(false);  // then it is not used
    QVERIFY(problem->text().isEmpty());
    rot->setText("1, 0, 0, 0, 1");  // while typing
    QVERIFY(problem->text().contains("extrinsicRot") && !d.findChild<QPushButton*>("turnImuX")->isEnabled());
    rot->setText("1, 0, 0, 0, 1, 0, 0, 0, 2");
    QVERIFY(problem->text().contains("not a rotation"));
    d.findChild<QPushButton*>("restore")->click();
    QVERIFY(problem->text().isEmpty() && words->text().contains("x forward"));
    const QImage car = picture->grab().toImage();
    d.findChild<QComboBox*>("vehicle")->setCurrentIndex(1);
    const QImage pack = picture->grab().toImage();
    QVERIFY(car != pack);
    QTest::mousePress(picture, Qt::LeftButton, {}, {100, 100});
    QMouseEvent move(QEvent::MouseMove, QPointF(160, 120), Qt::LeftButton, Qt::LeftButton, {});
    QApplication::sendEvent(picture, &move);
    QVERIFY(picture->grab().toImage() != pack);
    QTest::mouseDClick(picture, Qt::LeftButton);
    QVERIFY(picture->grab().toImage() == pack);
  }

  void choosingALandmarkZoomsToIt() {
    MainWindow w;
    w.resize(1400, 900);
    w.show();
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    addThree(w);
    QCOMPARE(result(w, [&] { w.addLandmark(90, "P0", Eigen::Vector3d(0, 1, 0)); }), QString());  // seen twice
    Scene& s = w.scene();
    s.window()->SetSize(1000, 600);
    auto* camera = s.window()->GetRenderers()->GetFirstRenderer()->GetActiveCamera();
    auto* table = w.findChild<QTableWidget*>("landmarkTable");
    const auto place = [&](int i, std::size_t visit = 0) {
      return positionOf(w.map(), w.map().landmarks[std::size_t(i)].seen[visit]);
    };
    const auto off = [&](const Eigen::Vector3d& at) { return (Eigen::Vector3d(camera->GetFocalPoint()) - at).norm(); };
    const auto click = [&](int row) {
      QTest::mouseClick(table->viewport(), Qt::LeftButton, {}, table->visualItemRect(table->item(row, 0)).center());
    };
    w.setView(View::Top);
    s.frameAll();
    QVERIFY(camera->GetParallelScale() > 10);
    click(1);
    QVERIFY(off(place(1)) < 1e-6 && camera->GetParallelScale() <= 4);
    camera->SetParallelScale(2);
    QTest::keyClick(table, Qt::Key_Down);  // the keys do, too, and stay as close as one is
    QVERIFY(off(place(2)) < 1e-6 && camera->GetParallelScale() == 2);
    click(0);
    QVERIFY(off(place(0, 0)) < 1e-6);
    click(0);
    QVERIFY(off(place(0, 1)) < 1e-6 && w.statusBar()->currentMessage().contains("place 2 of 2"));
    click(0);
    QVERIFY(off(place(0, 0)) < 1e-6);

    w.setView(View::Perspective);
    s.frameAll();
    click(1);
    QVERIFY(off(place(1)) < 1e-6 && std::abs(camera->GetDistance() * std::tan(camera->GetViewAngle() * M_PI / 360) - 4) < 0.01);
    w.setView(View::Fpv);
    click(2);
    const Eigen::Vector3d eye(camera->GetPosition()), ahead = Eigen::Vector3d(camera->GetFocalPoint()) - eye;
    QVERIFY((eye - place(2)).norm() < 3);
    QVERIFY(ahead.normalized().dot((place(2) - eye).normalized()) > 0.999);
    QCOMPARE(w.findChild<QSlider*>("rideSlider")->value(), 100);
    w.setView(View::Top);

    // What is not a choice leaves the view alone: changes to the map, and the boxes of the chosen point.
    QCOMPARE(result(w, [&] { w.adjustMap(); }), QString());
    s.lookAt({20, 9, 0});
    table->item(1, table->columnCount() - 1)->setCheckState(Qt::Unchecked);
    QTRY_VERIFY(!w.map().landmarks[1].vertical);
    QVERIFY(off({20, 9, 0}) < 1e-6 && table->currentRow() == 2);
    click(1);
    QVERIFY(off(place(1)) < 1e-6);

    // Not placed yet: where its coordinates say.
    std::ofstream(at("more.csv").toStdString()) << "Q,30,1,0\n";
    w.importLandmarksFrom(at("more.csv"));
    const int q = table->rowCount() - 1;
    table->selectRow(q);
    QVERIFY(off(Eigen::Vector3d(30, 1, 0) - *w.map().origin) < 1e-6 && w.statusBar()->currentMessage().contains("not placed"));
  }
  void unplacedLandmarksWithoutCoordinatesLeaveTheView() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    std::ofstream(at("alone.csv").toStdString()) << "Q,30,1,0\n";
    w.importLandmarksFrom(at("alone.csv"));
    auto* camera = w.scene().window()->GetRenderers()->GetFirstRenderer()->GetActiveCamera();
    const double before = camera->GetFocalPoint()[0];
    w.findChild<QTableWidget*>("landmarkTable")->selectRow(0);
    QCOMPARE(camera->GetFocalPoint()[0], before);
    QVERIFY(w.statusBar()->currentMessage().contains("Place landmark"));
  }
  void measuresFromAbove() {
    MainWindow w;
    w.resize(1400, 900);
    w.show();
    QVERIFY(!enabled(w, "measure"));
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    addThree(w);
    Scene& s = w.scene();
    s.window()->SetSize(1000, 600);
    auto* tool = w.findChild<QAction*>("measure");
    auto* panel = w.findChild<MeasurePanel*>();
    auto* kind = w.findChild<QComboBox*>("measureKind");
    QVERIFY(!w.findChild<QComboBox*>("measureUnit"));  // the map says
    auto* list = w.findChild<QTableWidget*>("measureList");
    tool->trigger();
    QVERIFY(w.isMeasuring() && tool->isChecked() && s.view() == View::Top && panel->isVisible());
    auto* mouse = s.window()->GetInteractor();
    const auto click = [&](double x, double y, int beside = 0) {
      const Eigen::Vector2d at = s.toPixels({x, y, 0}) + Eigen::Vector2d(beside, 0);
      drag(mouse, at, at);
      QTest::qWait(1);
    };
    // Landmarks catch a click a few pixels off. They are exactly 50 m apart along x, and 0.5 m aside.
    const auto first = w.map().landmarks[0].seen[0], second = w.map().landmarks[1].seen[0];
    const Eigen::Vector3d a = positionOf(w.map(), first), b = positionOf(w.map(), second);
    click(a.x(), a.y(), 4);
    QVERIFY(panel->measuring());
    // The length follows the mouse before the second click.
    const Eigen::Vector2d to = s.toPixels(b);
    mouse->SetEventInformation(int(to.x()), int(to.y()));
    mouse->InvokeEvent(vtkCommand::MouseMoveEvent);
    QVERIFY(w.findChild<QLabel*>("measureNow")->text().contains(" m"));
    click(b.x(), b.y(), -4);
    QVERIFY(!panel->measuring());
    QCOMPARE(int(panel->all().size()), 1);
    QVERIFY(std::abs(lengthOf(panel->all()[0]) - (b - a).head<2>().norm()) < 1e-9);
    if (qEnvironmentVariableIsSet("MEASURE_PICTURE")) w.grab().save(qEnvironmentVariable("MEASURE_PICTURE"));

    // Control in feet makes it a feet map, and the tool follows.
    const QString meters = list->item(0, 1)->text();
    QVERIFY(meters.startsWith("50.00 m"));
    giveFeetControl(w);
    QVERIFY2(list->item(0, 1)->text().startsWith("164.05 US ft"), qPrintable(list->item(0, 1)->text()));
    QCOMPARE(result(w, [&] { w.undo(); }), QString());
    QCOMPARE(list->item(0, 1)->text(), meters);

    // A path ends where its last place is clicked again, and an area at its first.
    w.findChild<QCheckBox*>("measureSnap")->setChecked(false);
    kind->setCurrentIndex(1);
    for (const double x : {10., 20., 30., 30.}) click(x, 10);
    QVERIFY(!panel->measuring());
    QVERIFY(std::abs(lengthOf(panel->all()[1]) - 20) < 0.3);  // to a pixel or two
    kind->setCurrentIndex(2);
    click(10, 10), click(30, 10), click(30, -10), click(10, -10), click(10, 10);
    QVERIFY(!panel->measuring());
    QVERIFY(std::abs(areaOf(panel->all()[2]) - 400) < 12);
    QCOMPARE(panel->table().count('\n'), 4);

    // Dragging still moves the view, and places nothing.
    drag(mouse, {500, 300}, {560, 300});
    QTest::qWait(1);
    QCOMPARE(int(panel->all().size()), 3);
    // Esc drops the unfinished one first, then closes the tool. The others are there when it is opened again.
    click(10, 10);
    QTest::keyClick(&w, Qt::Key_Backspace);
    QVERIFY(!panel->measuring());
    click(10, 10), click(30, 10);
    QTest::keyClick(&w, Qt::Key_Escape);
    QVERIFY(w.isMeasuring() && !panel->measuring() && panel->all().size() == 3);
    QTest::keyClick(&w, Qt::Key_Escape);
    QVERIFY(!w.isMeasuring() && !tool->isChecked() && !panel->isVisible());
    tool->trigger();
    QCOMPARE(int(panel->all().size()), 3);
    // Another view or tool ends it.
    w.setView(View::Side);
    QVERIFY(!w.isMeasuring());
    tool->trigger();
    w.findChild<QPushButton*>("placeLandmark")->click();
    QVERIFY(!w.isMeasuring());
    tool->trigger();
    QVERIFY(w.isMeasuring() && !w.findChild<QPushButton*>("placeLandmark")->isChecked());
    // They do not fit a map that has moved.
    QCOMPARE(result(w, [&] { w.adjustMap(); }), QString());
    QVERIFY(panel->all().empty() && w.isMeasuring());
    w.closeMap();
    QVERIFY(!w.isMeasuring() && !enabled(w, "measure"));
  }

  void measuringSnapsToCornersAndCenters() {
    // A building's corner at (10, 5) and a pole at (25, 5.2), on the ground beside a path.
    std::vector<TrajectoryPoint> path;
    for (int i = 0; i <= 30; ++i) path.push_back({double(i), {double(i), 0, 1}, {0, 0, 0}});
    Map map = makeMap(path, {{0, 1, -1}}, {{0, -1, -1}});
    const auto add = [&](double x, double y, double z) {
      pcl::PointXYZI p;
      p.x = float(x), p.y = float(y), p.z = float(z);
      map.cloud->push_back(p);
    };
    for (double z = 0; z < 4; z += 0.2) {
      for (double s = 0; s < 6; s += 0.04) add(10 - s, 5, z), add(10, 5 + s, z);
      for (int i = 0; i < 24; ++i) add(25 + 0.1 * std::cos(i * M_PI / 12), 5.2 + 0.1 * std::sin(i * M_PI / 12), z);
    }
    map.sizes.clear();  // its extra points belong to no scan
    const std::string file = at("corner.pcd").toStdString();
    exportCloud(*map.cloud, file);

    MainWindow w;
    w.resize(1400, 900);
    w.show();
    QCOMPARE(result(w, [&] { w.openMapAt(QString::fromStdString(file)); }), QString());
    auto* snap = w.findChild<QAction*>("snap");
    auto* box = w.findChild<QCheckBox*>("measureSnap");
    auto* panel = w.findChild<MeasurePanel*>();
    QVERIFY(snap->isEnabled() && snap->isChecked() && w.snapping() && box->isChecked());
    w.setMeasuring(true);
    Scene& s = w.scene();
    s.window()->SetSize(1000, 600);
    s.lookAt({17, 3, 0});
    auto* mouse = s.window()->GetInteractor();
    const auto pixel = [&](double x, double y) { return Eigen::Vector2d(s.toPixels({x, y, 0}) + Eigen::Vector2d(5, -4)); };
    const auto measure = [&] {
      for (const auto& p : {pixel(10, 5), pixel(25, 5.2)}) drag(mouse, p, p), QTest::qWait(1);
      return panel->all().back();
    };
    const auto snapped = measure();
    QVERIFY(snapped.done);
    QVERIFY2((snapped.at[0] - Eigen::Vector2d(10, 5)).norm() < 0.01, qPrintable(QString::number(snapped.at[0].x())));
    QVERIFY((snapped.at[1] - Eigen::Vector2d(25, 5.2)).norm() < 0.01);
    if (qEnvironmentVariableIsSet("SNAP_PICTURE")) w.grab().save(qEnvironmentVariable("SNAP_PICTURE"));
    // New words are there at once, also while the mouse rests: drawing again changes nothing.
    auto* view = w.findChild<QOpenGLWidget*>();
    const auto same = [&] {
      const QImage first = view->grab().toImage();
      s.window()->Render();
      return view->grab().toImage() == first;
    };
    QVERIFY(same());
    mouse->SetEventInformation(int(pixel(25, 5.2).x()), int(pixel(25, 5.2).y()));
    mouse->InvokeEvent(vtkCommand::MouseMoveEvent);
    QVERIFY(same());
    // The menu and the panel are one switch.
    snap->trigger();
    QVERIFY(!w.snapping() && !box->isChecked());
    QVERIFY((measure().at[0] - Eigen::Vector2d(10, 5)).norm() > 0.05);  // where it was clicked
    box->click();
    QVERIFY(w.snapping() && snap->isChecked());
    // What to click is said only while the tool is on.
    w.setMeasuring(false);
    w.setMeasuring(true);
    QVERIFY(w.statusBar()->currentMessage().startsWith("Measure:"));
    w.setMeasuring(false);
    QCOMPARE(w.statusBar()->currentMessage(), QString());
  }

  void measuresIn3d() {
    MainWindow w;
    w.resize(1400, 900);
    w.show();
    QVERIFY(!enabled(w, "measure3d"));
    QCOMPARE(result(w, [&] { w.openMapAt(cornerFolder()); }), QString());
    w.setSnapping(false);
    Scene& s = w.scene();
    s.window()->SetSize(1000, 600);
    w.setView(View::Top);
    auto* tool = w.findChild<QAction*>("measure3d");
    auto* flat = w.findChild<QAction*>("measure");
    auto* panel = w.findChild<MeasurePanel*>();
    tool->trigger();
    QVERIFY(w.isMeasuring3d() && tool->isChecked() && !flat->isChecked() && panel->isVisible());
    QVERIFY(s.view() == View::Perspective);
    auto* kind = w.findChild<QComboBox*>("measureKind");
    QVERIFY(!(kind->model()->flags(kind->model()->index(2, 0)) & Qt::ItemIsEnabled));
    s.lookAt({15, 4, 1});
    auto* mouse = s.window()->GetInteractor();
    const auto click = [&](const Eigen::Vector2d& at) {
      drag(mouse, at, at);
      QTest::qWait(1);
    };
    click(s.toPixels({10, 5, 0}));
    // The line and its length follow the mouse.
    const Eigen::Vector2d up = s.toPixels({10, 5, 3.8});
    mouse->SetEventInformation(int(up.x()), int(up.y()));
    mouse->InvokeEvent(vtkCommand::MouseMoveEvent);
    QVERIFY(w.measureLabels().size() == 1);
    click(up);
    QVERIFY(w.measureLabels().size() == 1);
    QCOMPARE(int(panel->all().size()), 1);
    const Measurement m = panel->all()[0];
    QVERIFY(m.done && m.height.size() == 2);
    QVERIFY2(std::abs(lengthOf(m) - 3.8) < 0.4, qPrintable(QString::number(lengthOf(m))));
    QVERIFY(horizontalOf(m) < 0.3);
    QVERIFY(std::abs(riseOf(m) - 3.8) < 0.4);
    QVERIFY(w.findChild<QTableWidget*>("measureList")->item(0, 1)->text().contains("Height +"));
    if (qEnvironmentVariableIsSet("MEASURE3D_PICTURE")) {
      w.grab().save(qEnvironmentVariable("MEASURE3D_PICTURE"));
      w.setView(View::Fpv);  // beside the path, with the measurement partly behind
      for (const double along : {4., 9.5, 12.}) {
        s.setAlong(along);
        s.look(1.2, 0);
        s.window()->Render();
        w.grab().save(qEnvironmentVariable("MEASURE3D_PICTURE") + QString(".fpv%1.png").arg(int(along)));
        s.look(-1.2, 0);
      }
      w.setView(View::Perspective);
      s.lookAt({15, 4, 1});
    }
    // Any view will do, and nothing is taken where there is nothing.
    w.setView(View::Side);
    QVERIFY(w.isMeasuring3d());
    click({2, 2});
    QVERIFY(!panel->measuring());
    QCOMPARE(w.statusBar()->currentMessage(), QString("No map point there"));
    // The other tool takes over, from above and without heights.
    flat->trigger();
    QVERIFY(w.isMeasuring() && !w.isMeasuring3d() && flat->isChecked() && !tool->isChecked() && s.view() == View::Top);
    s.lookAt({17, 3, 0});
    click(s.toPixels({10, 5, 0})), click(s.toPixels({25, 5, 0}));
    QVERIFY(panel->all().back().done && panel->all().back().height.empty());
    tool->trigger();
    QVERIFY(w.isMeasuring3d() && s.view() == View::Perspective);
    tool->trigger();
    QVERIFY(!w.isMeasuring() && !tool->isChecked() && !panel->isVisible());
  }

  void snapsIn3d() {
    MainWindow w;
    w.resize(1400, 900);
    w.show();
    QCOMPARE(result(w, [&] { w.openMapAt(cornerFolder()); }), QString());
    QCOMPARE(result(w, [&] { w.addLandmark(5, "A", Eigen::Vector3d(5, 0, 1)); }), QString());
    Scene& s = w.scene();
    s.window()->SetSize(1000, 600);
    auto* tool = w.findChild<QAction*>("measure3d");
    tool->trigger();
    QVERIFY(w.snapping());
    s.lookAt({15, 4, 1});
    auto* mouse = s.window()->GetInteractor();
    const auto hover = [&](const Eigen::Vector2d& at) {
      mouse->SetEventInformation(int(at.x()) + 2, int(at.y()) - 2);
      mouse->InvokeEvent(vtkCommand::MouseMoveEvent);
      return w.snapShown();
    };
    const auto click = [&](const Eigen::Vector2d& at) {
      drag(mouse, at, at);
      QTest::qWait(1);
    };
    // At the foot of a corner or of something round; higher up, the point under the mouse.
    QCOMPARE(hover(s.toPixels({10, 5, 0})), std::string("Corner"));
    QCOMPARE(hover(s.toPixels({25, 5.2, 0})), std::string("Center"));
    QCOMPARE(hover(s.toPixels({10, 5, 3})), std::string("Point"));
    const Eigen::Vector3d landmark = positionOf(w.map(), w.map().landmarks[0].seen[0]);
    QCOMPARE(hover(s.toPixels(landmark)), std::string("Landmark"));
    QCOMPARE(hover({2, 2}), std::string());
    click(s.toPixels({10, 5, 0}));
    QCOMPARE(hover(s.toPixels({10, 5, 0})), std::string("Landmark"));  // its own place, so that a path can end
    click(s.toPixels({25, 5.2, 0}));
    auto* panel = w.findChild<MeasurePanel*>();
    const Measurement m = panel->all().back();
    QVERIFY((m.at[0] - Eigen::Vector2d(10, 5)).norm() < 0.02 && std::abs(m.height[0]) < 0.02);
    QVERIFY((m.at[1] - Eigen::Vector2d(25, 5.2)).norm() < 0.02 && std::abs(m.height[1]) < 0.02);
    // Off: the scanned point, without a marker.
    w.findChild<QAction*>("snap")->trigger();
    QCOMPARE(hover(s.toPixels({10, 5, 0})), std::string());
    click(s.toPixels({10, 5, 3})), click(s.toPixels({10, 5, 0}));
    QVERIFY(std::abs(riseOf(panel->all().back())) > 2);
    // A file that does not say which scan saw each point has no corners in 3D.
    const std::string file = at("corner3d.pcd").toStdString();
    exportCloud(*w.map().cloud, file);
    MainWindow plain;
    plain.resize(1400, 900);
    plain.show();
    QCOMPARE(result(plain, [&] { plain.openMapAt(QString::fromStdString(file)); }), QString());
    Scene& p = plain.scene();
    p.window()->SetSize(1000, 600);
    plain.findChild<QAction*>("measure3d")->trigger();
    p.lookAt({15, 4, 1});
    const Eigen::Vector2d foot = p.toPixels({10, 5, 0});
    p.window()->GetInteractor()->SetEventInformation(int(foot.x()), int(foot.y()));
    p.window()->GetInteractor()->InvokeEvent(vtkCommand::MouseMoveEvent);
    QCOMPARE(plain.snapShown(), std::string("Point"));
  }

  void landmarksSnapToCornersAndCenters() {
    const std::string folder = cornerFolder().toStdString();

    MainWindow w;
    w.resize(1400, 900);
    w.show();
    QCOMPARE(result(w, [&] { w.openMapAt(QString::fromStdString(folder)); }), QString());
    w.setSnapping(false);
    auto* place = w.findChild<QPushButton*>("placeLandmark");
    place->click();
    QVERIFY(w.snapping());  // placing starts with it on
    QVERIFY(w.statusBar()->currentMessage().contains("F3"));
    Scene& s = w.scene();
    s.window()->SetSize(1000, 600);
    s.lookAt({17, 3, 0});
    auto* mouse = s.window()->GetInteractor();
    const auto pixel = [&](double x, double y) { return Eigen::Vector2d(s.toPixels({x, y, 0}) + Eigen::Vector2d(4, -3)); };
    const auto hover = [&](double x, double y) {
      mouse->SetEventInformation(int(pixel(x, y).x()), int(pixel(x, y).y()));
      mouse->InvokeEvent(vtkCommand::MouseMoveEvent);
      return w.snapShown();
    };
    const auto click = [&](double x, double y, const QString& name) {
      QTimer::singleShot(50, &w, [name] {
        auto* d = qobject_cast<QDialog*>(QApplication::activeModalWidget());
        if (!d) return;
        d->findChild<QComboBox*>()->setCurrentText(name);
        d->accept();
      });
      drag(mouse, pixel(x, y), pixel(x, y));
      QTest::qWait(150);
      return int(w.map().landmarks.size());
    };
    QCOMPARE(hover(10, 5), std::string("Corner"));
    QCOMPARE(hover(25, 5.2), std::string("Center"));
    QCOMPARE(hover(6, 5), std::string());  // a plain wall
    QCOMPARE(click(10, 5, "HC"), 1);
    QCOMPARE(click(25, 5.2, "LP"), 2);
    const auto placed = [&](int i) { return positionOf(w.map(), w.map().landmarks[std::size_t(i)].seen.at(0)); };
    QVERIFY((placed(0) - Eigen::Vector3d(10, 5, 0)).norm() < 0.02);
    QVERIFY((placed(1) - Eigen::Vector3d(25, 5.2, 0)).norm() < 0.02);
    QCOMPARE(int(w.map().landmarks[0].seen[0].keyframe), 17);

    // Off: the very point that was clicked, which from above is the top.
    hover(10, 5);
    w.findChild<QAction*>("snap")->trigger();
    QCOMPARE(w.snapShown(), std::string());
    QCOMPARE(hover(10, 5), std::string());
    QCOMPARE(click(10, 5, "top"), 3);
    QVERIFY(placed(2).z() > 3);
    // The marker goes with the tool, and with the view from above.
    w.setSnapping(true);
    QCOMPARE(hover(10, 5), std::string("Corner"));
    w.setView(View::Perspective);
    QCOMPARE(w.snapShown(), std::string());
    w.setView(View::Top);
    s.lookAt({17, 3, 0});
    QCOMPARE(hover(10, 5), std::string("Corner"));
    place->click();
    QCOMPARE(w.snapShown(), std::string());
    QCOMPARE(hover(10, 5), std::string());
  }

  // In 3D a click anywhere up a corner or a pole places the landmark at its foot, where it would be surveyed.
  void landmarksSnapToTheFootIn3d() {
    MainWindow w;
    w.resize(1400, 900);
    w.show();
    QCOMPARE(result(w, [&] { w.openMapAt(cornerFolder()); }), QString());
    auto* place = w.findChild<QPushButton*>("placeLandmark");
    place->click();
    w.setView(View::Perspective);
    QVERIFY(w.scene().view() == View::Perspective);
    Scene& s = w.scene();
    s.window()->SetSize(1000, 600);
    s.lookAt({17, 4, 1});
    auto* mouse = s.window()->GetInteractor();
    const auto pixel = [&](const Eigen::Vector3d& at) { return Eigen::Vector2d(s.toPixels(at)); };
    const auto hover = [&](const Eigen::Vector3d& at) {
      mouse->SetEventInformation(int(pixel(at).x()), int(pixel(at).y()));
      mouse->InvokeEvent(vtkCommand::MouseMoveEvent);
      return w.snapShown();
    };
    const auto click = [&](const Eigen::Vector3d& at, const QString& name) {
      QTimer::singleShot(50, &w, [name] {
        auto* d = qobject_cast<QDialog*>(QApplication::activeModalWidget());
        if (!d) return;
        d->findChild<QComboBox*>()->setCurrentText(name);
        d->accept();
      });
      drag(mouse, pixel(at), pixel(at));
      QTest::qWait(150);
      return int(w.map().landmarks.size());
    };
    const auto placed = [&](int i) { return positionOf(w.map(), w.map().landmarks[std::size_t(i)].seen.at(0)); };
    QCOMPARE(hover({10, 5, 2}), std::string("Corner"));
    QCOMPARE(click({10, 5, 2}, "HC"), 1);
    QVERIFY2((placed(0) - Eigen::Vector3d(10, 5, 0)).norm() < 0.02, qPrintable(QString::number(placed(0).z())));
    QCOMPARE(hover({25, 5.1, 2}), std::string("Center"));
    QCOMPARE(click({25, 5.1, 2}, "LP"), 2);
    QVERIFY((placed(1) - Eigen::Vector3d(25, 5.2, 0)).norm() < 0.02);
    // Off: the very point that was clicked, up where it is.
    w.findChild<QAction*>("snap")->trigger();
    QCOMPARE(hover({10, 5, 2}), std::string());
    QCOMPARE(click({10, 5, 2}, "up"), 3);
    QVERIFY(placed(2).z() > 1);
  }

  void snapMarkerSaysWhatItFound() {
    vtkNew<vtkRenderer> renderer;
    SnapMarker m(renderer);
    QCOMPARE(m.label(), std::string());
    for (const auto& [kind, name] : {std::pair{SnapKind::Corner, "Corner"},
                                     {SnapKind::Center, "Center"},
                                     {SnapKind::Mark, "Landmark"},
                                     {SnapKind::Wall, "Wall"}}) {
      m.show(Snap{{1, 2}, kind});
      QCOMPARE(m.label(), std::string(name));
    }
    m.show({});
    QCOMPARE(m.label(), std::string());
    // Turned away from its place, it is not drawn mirrored; turned back, it is there again.
    auto* camera = renderer->GetActiveCamera();
    const auto drawn = [&] {
      renderer->InvokeEvent(vtkCommand::StartEvent);
      return m.label();
    };
    camera->SetPosition(1, -20, 3), camera->SetFocalPoint(1, 2, 0);
    m.show(Snap{{1, 2}, SnapKind::Point});
    QCOMPARE(drawn(), std::string("Point"));
    camera->SetFocalPoint(1, -40, 3);
    QCOMPARE(drawn(), std::string());
    camera->SetFocalPoint(1, 2, 0);
    QCOMPARE(drawn(), std::string("Point"));
    m.show({});
    QCOMPARE(drawn(), std::string());
  }

  // In the view from above, what the height slice hides is not taken in 3D either.
  void sliceHidesFromMeasuringIn3d() {
    MainWindow w;
    w.resize(1400, 900);
    w.show();
    QCOMPARE(result(w, [&] { w.openMapAt(cornerFolder()); }), QString());
    Scene& s = w.scene();
    s.window()->SetSize(1000, 600);
    w.findChild<QAction*>("measure3d")->trigger();
    w.setView(View::Top);
    s.lookAt({15, 4, 1});
    auto* mouse = s.window()->GetInteractor();
    const auto hover = [&] {
      const Eigen::Vector2d at = s.toPixels({10, 5, 0});
      mouse->SetEventInformation(int(at.x()), int(at.y()));
      mouse->InvokeEvent(vtkCommand::MouseMoveEvent);
      return w.snapShown();
    };
    QCOMPARE(hover(), std::string("Corner"));
    s.setSlice(std::pair{1.f, 2.f});  // without the ground, and so without the foot
    QCOMPARE(hover(), std::string("Point"));
  }

  // Of two places close together on screen, a click takes the nearer one.
  void pathIn3dEndsAtItsLastPlace() {
    MainWindow w;
    w.resize(1400, 900);
    w.show();
    QCOMPARE(result(w, [&] { w.openMapAt(cornerFolder()); }), QString());
    w.setSnapping(false);
    Scene& s = w.scene();
    s.window()->SetSize(1000, 600);
    w.findChild<QAction*>("measure3d")->trigger();
    w.findChild<QComboBox*>("measureKind")->setCurrentIndex(1);
    s.lookAt({15, 4, 1});
    auto* mouse = s.window()->GetInteractor();
    auto* panel = w.findChild<MeasurePanel*>();
    for (const double x : {12., 15.}) {
      const Eigen::Vector2d at = s.toPixels({x, 0, 0});
      drag(mouse, at, at);
      QTest::qWait(1);
    }
    const auto place = [&](int i) {
      const Measurement& m = panel->all().back();
      return s.toPixels({m.at[std::size_t(i)].x(), m.at[std::size_t(i)].y(), m.height[std::size_t(i)]});
    };
    QCOMPARE(int(panel->all().back().at.size()), 2);
    for (int i = 0; i < 200 && (place(0) - place(1)).norm() > 3; ++i) s.renderer()->GetActiveCamera()->Dolly(0.97);
    s.renderer()->ResetCameraClippingRange();
    const Eigen::Vector2d last = place(1);
    drag(mouse, last, last);
    QTest::qWait(1);
    QVERIFY(!panel->measuring());
    QCOMPARE(int(panel->all().back().at.size()), 2);
  }

  void overlayDraws3dAtItsHeights() {
    vtkNew<vtkRenderer> renderer;
    MeasureOverlay o(renderer);
    const auto m = unitOf(Units::Meters, 0);
    const std::vector<Measurement> all{{MeasureKind::Distance, {{0, 0}, {3, 0}}, true, {1, 5}},
                                       {MeasureKind::Distance, {{0, 0}, {0, 2}}, true}};
    // Each tool draws only its own.
    o.show(all, {}, m);
    QCOMPARE(o.labels(), (std::vector<std::string>{"2.00 m"}));
    o.setSolid(true);
    o.show(all, {}, m);
    QCOMPARE(o.labels(), (std::vector<std::string>{"5.00 m"}));
    double b[6];
    renderer->ComputeVisiblePropBounds(b);  // lines in the map, which what is behind the eye is cut off
    QVERIFY2(b[4] <= 1 && b[5] >= 5, qPrintable(QString::number(b[5])));
    // Words over the lines, as from above; none for a place behind the eye.
    const auto written = [&] {
      renderer->InvokeEvent(vtkCommand::StartEvent);  // as at the start of each image
      int visible = 0;
      auto* props = renderer->GetViewProps();
      props->InitTraversal();
      while (auto* p = props->GetNextProp()) visible += vtkTextActor::SafeDownCast(p) && p->GetVisibility();
      return visible;
    };
    auto* camera = renderer->GetActiveCamera();
    camera->SetPosition(1.5, -20, 3), camera->SetFocalPoint(1.5, 0, 3);
    QCOMPARE(written(), 1);
    camera->SetFocalPoint(1.5, -40, 3);
    QCOMPARE(written(), 0);
    camera->SetFocalPoint(1.5, 0, 3);
    QCOMPARE(written(), 1);
    // Up to the mouse, at its height.
    o.show({{MeasureKind::Distance, {{0, 0}}, false, {1}}}, Eigen::Vector2d(0, 0), m, 4);
    QCOMPARE(o.labels(), (std::vector<std::string>{"3.00 m"}));
    o.hide();
    QVERIFY(o.labels().empty());
  }

  void overlaySaysHowLong() {
    vtkNew<vtkRenderer> renderer;
    MeasureOverlay o(renderer);
    const auto m = unitOf(Units::Meters, 0);
    const std::vector<Eigen::Vector2d> three{{0, 0}, {3, 4}, {3, 14}};
    o.show({{MeasureKind::Path, three, true}}, {}, m);
    QCOMPARE(o.labels(), (std::vector<std::string>{"5.00 m", "10.00 m", "Total 15.00 m"}));
    o.show({{MeasureKind::Distance, {{0, 0}}, false}}, Eigen::Vector2d(0, 2), m);  // up to the mouse
    QCOMPARE(o.labels(), (std::vector<std::string>{"2.00 m"}));
    o.show({{MeasureKind::Area, {{0, 0}, {2, 0}, {2, 2}}, true}}, {}, m);
    QCOMPARE(o.labels().back(), std::string("2.00 m²"));
    o.hide();
    QVERIFY(o.labels().empty());
  }

  void trajectoryEditorMovesNodes() {
    MainWindow w;
    w.resize(1400, 900);
    w.show();
    auto* editor = w.findChild<QAction*>("trajectoryEditor");
    QVERIFY(!editor->isEnabled());  // nothing to edit yet
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    addThree(w);
    Scene& s = w.scene();
    auto* mouse = s.window()->GetInteractor();
    editor->trigger();
    QVERIFY(w.statusBar()->currentMessage().startsWith("Trajectory editor:"));
    editor->trigger();
    QVERIFY(!s.isEditor());
    QCOMPARE(w.statusBar()->currentMessage(), QString());  // what to do is said only while it is open
    editor->trigger();
    QVERIFY(s.isEditor() && editor->isChecked() && s.view() == View::Top);
    QVERIFY(!s.isVisible(Layer::Map) && !s.isVisible(Layer::Gps) && s.isVisible(Layer::Path) && s.isVisible(Layer::Landmarks));
    s.window()->SetSize(1000, 600);  // stays 0 where there is no OpenGL, as on the CI machine
    // What comes before each picture. Without OpenGL there are none.
    const auto prepare = [&] { s.window()->GetRenderers()->GetFirstRenderer()->InvokeEvent(vtkCommand::StartEvent); };
    prepare();
    QVERIFY(s.hasGrid() && s.gridStep() > 0);
    if (w.findChild<QOpenGLWidget*>()->isValid()) {  // Really drawn, also with the names of landmarks in view.
      vtkNew<vtkWindowToImageFilter> picture;
      picture->SetInput(s.window());
      picture->ReadFrontBufferOff();
      picture->Update();
      auto* image = picture->GetOutput();
      const auto* pixels = static_cast<const unsigned char*>(image->GetScalarPointer());
      int grid = 0;
      for (vtkIdType i = 0; i < image->GetNumberOfPoints(); ++i)
        grid += std::abs(pixels[3 * i] - 69) < 3 && std::abs(pixels[3 * i + 1] - 77) < 3 && std::abs(pixels[3 * i + 2] - 87) < 3;
      QVERIFY2(grid > 500, qPrintable(QString::number(grid)));
    }
    auto* x = w.findChild<QDoubleSpinBox*>("nodeX");
    auto* y = w.findChild<QDoubleSpinBox*>("nodeY");
    auto* fade = w.findChild<QDoubleSpinBox*>("nodeFade");
    QVERIFY(x->isVisible());

    // Closer, so that the nodes are well apart.
    s.lookAt(w.map().trajectory[50].position);
    for (int i = 0; i < 12; ++i) mouse->InvokeEvent(vtkCommand::MouseWheelForwardEvent);
    const auto at = [&](std::size_t k) { return s.toPixels(w.map().trajectory[k].position); };
    QVERIFY((at(51) - at(50)).norm() > 25);
    drag(mouse, at(52), at(52));  // a click chooses
    QVERIFY(w.selectedNode() == 52 && w.map().trajectory[52].position.x() == 52);
    QCOMPARE(x->value(), 52.0);

    // Dragging one node, alone.
    fade->setValue(0);
    const Map before = w.map();
    const double meter = (at(51) - at(50)).norm() / (before.trajectory[51].position - before.trajectory[50].position).norm();
    QCOMPARE(result(w, [&] { drag(mouse, at(50), at(50) + Eigen::Vector2d(10, 30)); }), QString());
    const auto moved = [&](std::size_t k) {
      return Eigen::Vector3d(w.map().trajectory[k].position - before.trajectory[k].position);
    };
    QVERIFY((moved(50) - Eigen::Vector3d(10, 30, 0) / meter).norm() < 1.5 / meter);
    QVERIFY(moved(49).isZero() && moved(51).isZero() && w.selectedNode() == 50);
    QVERIFY(s.isEditor() && !s.isVisible(Layer::Map));  // still
    QVERIFY(std::abs(y->value() - w.map().trajectory[50].position.y()) < 0.001);
    // Its scan's points went along.
    QVERIFY(((*w.map().cloud)[50].getVector3fMap() - (*before.cloud)[50].getVector3fMap()).norm() > 0.1);
    QCOMPARE(result(w, [&] { w.undo(); }), QString());
    QVERIFY(moved(50).isZero());

    // By its coordinates, with its neighbors following.
    fade->setValue(5);
    w.selectNode(50);
    y->setValue(y->value() + 1);
    QCOMPARE(result(w, [&] { w.findChild<QPushButton*>("moveNode")->click(); }), QString());
    QVERIFY(std::abs(moved(50).y() - 1) < 0.001 && moved(50).x() == 0);
    QVERIFY(moved(48).y() > 0.1 && moved(48).y() < 0.9 && moved(40).isZero());

    // Saved with the map, and there again when it is opened.
    QCOMPARE(result(w, [&] { w.saveMapTo(this->at("nodes")); }), QString());
    MainWindow again;
    QCOMPARE(result(again, [&] { again.openMapAt(this->at("nodes")); }), QString());
    for (const std::size_t k : {40, 48, 50}) {
      QVERIFY((again.map().trajectory[k].position - w.map().trajectory[k].position).norm() < 1e-3);
      QVERIFY(((*again.map().cloud)[k].getVector3fMap() - (*w.map().cloud)[k].getVector3fMap()).norm() < 1e-3);
    }

    QCOMPARE(result(w, [&] { w.findChild<QPushButton*>("deleteNode")->click(); }), QString());
    QCOMPARE(int(w.map().trajectory.size()), 100);

    w.findChild<QCheckBox*>("gridLines")->setChecked(false);
    prepare();
    QCOMPARE(s.gridStep(), 0.0);
    w.findChild<QToolButton*>("viewPerspective")->click();  // another view leaves the editor
    QVERIFY(!s.isEditor() && !editor->isChecked() && s.isVisible(Layer::Map) && !x->isVisible());
    QVERIFY(s.view() == View::Perspective);
    editor->trigger();
    QVERIFY(s.isEditor());
    w.findChild<QPushButton*>("closeEditor")->click();
    QVERIFY(!s.isEditor() && s.view() == View::Perspective);
  }
  void colorsTheNodesThatControlPointsAreTiedTo() {
    MainWindow w;
    w.resize(1400, 900);
    w.show();
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    addThree(w);  // at nodes 0, 50 and 100
    Scene& s = w.scene();
    w.findChild<QAction*>("trajectoryEditor")->trigger();
    QCOMPARE(s.tiedNodes(TieRole::Control), std::size_t(3));
    QCOMPARE(s.tiedNodes(TieRole::Check), std::size_t(0));
    w.setCheck(1, true);
    if (!s.isEditor()) w.findChild<QAction*>("trajectoryEditor")->trigger();
    QCOMPARE(s.tiedNodes(TieRole::Control), std::size_t(2));
    QCOMPARE(s.tiedNodes(TieRole::Check), std::size_t(1));
    auto* about = w.findChild<QLabel*>("tied");
    w.selectNode(50);
    QCOMPARE(about->text(), QString("Check only: P50"));
    w.selectNode(100);
    QCOMPARE(about->text(), QString("Control: P100"));
    w.selectNode(20);
    QVERIFY(about->text().isEmpty());
  }

  void snapsToNodesInTheTrajectoryEditor() {
    // Out along x, and back 1 m beside it: node 81 is beside node 20, 61 m further along the path.
    std::vector<TrajectoryPoint> path;
    for (int i = 0; i <= 50; ++i) path.push_back({double(i), {double(i), 0, 0}, {0, 0, 0}});
    for (int i = 0; i <= 50; ++i) path.push_back({51.0 + i, {50.0 - i, 1, 0.3}, {0, 0, M_PI}});
    saveMap(makeMap(path, {{0, 1, 0}}, {{0, -1, 0}}), at("passes").toStdString());
    MainWindow w;
    w.resize(1400, 900);
    w.show();
    QCOMPARE(result(w, [&] { w.openMapAt(at("passes")); }), QString());
    Scene& s = w.scene();
    auto* mouse = s.window()->GetInteractor();
    w.findChild<QAction*>("trajectoryEditor")->trigger();
    s.window()->SetSize(1000, 600);
    const Eigen::Vector3d here = path[20].position;
    for (int i = 0; i < 18; ++i) mouse->InvokeEvent(vtkCommand::MouseWheelForwardEvent);
    s.lookAt(here);
    const auto pixel = [&](std::size_t k) { return s.toPixels(w.map().trajectory[k].position); };
    QVERIFY((pixel(81) - pixel(20)).norm() > 40);
    const auto hover = [&](const Eigen::Vector2d& to) {
      mouse->SetEventInformation(int(std::lround(to.x())), int(std::lround(to.y())));
      mouse->InvokeEvent(vtkCommand::MouseMoveEvent);
    };
    // The mouse near a node: the marker names it.
    w.setSnapping(true);
    hover(pixel(20) + Eigen::Vector2d(5, 3));
    QCOMPARE(w.snapShown(), std::string("Node 20"));
    hover(pixel(20) + Eigen::Vector2d(0, -60));
    QCOMPARE(w.snapShown(), std::string());
    // Dragged close to a node of the other pass, it lands exactly on it, and keeps its height.
    w.findChild<QDoubleSpinBox*>("nodeFade")->setValue(0);
    const Eigen::Vector3d other = path[81].position;
    QCOMPARE(result(w, [&] { drag(mouse, pixel(20), pixel(81) + Eigen::Vector2d(5, 4)); }), QString());
    QVERIFY((w.map().trajectory[20].position - Eigen::Vector3d(other.x(), other.y(), here.z())).norm() < 1e-9);
    QCOMPARE(w.snapShown(), std::string());
    QCOMPARE(result(w, [&] { w.undo(); }), QString());
    // Not onto its own neighbors.
    const Eigen::Vector2d beside = pixel(21) + Eigen::Vector2d(4, 3);
    QCOMPARE(result(w, [&] { drag(mouse, pixel(20), beside); }), QString());
    QVERIFY((w.map().trajectory[20].position - w.map().trajectory[21].position).norm() > 1e-3);
    QCOMPARE(result(w, [&] { w.undo(); }), QString());
    // With Snap off, no marker, and the node goes where it is dropped.
    w.setSnapping(false);
    hover(pixel(20));
    QCOMPARE(w.snapShown(), std::string());
    QCOMPARE(result(w, [&] { drag(mouse, pixel(20), pixel(81) + Eigen::Vector2d(5, 4)); }), QString());
    QVERIFY((w.map().trajectory[20].position.head<2>() - other.head<2>()).norm() > 1e-3);
  }

  void insertsANodeAtAScan() {
    // The drifted path, with the scans recorded along it: four to a meter, the last of them the next node's own.
    Map drifted = openMap(driftedFolder().toStdString());
    for (std::size_t k = 0; k + 1 < drifted.trajectory.size(); ++k) {
      const Eigen::Isometry3d next = drifted.trajectory[k].transform().inverse() * drifted.trajectory[k + 1].transform();
      for (int j = 1; j <= 4; ++j) {
        Eigen::Isometry3d pose = next;
        pose.translation() *= j / 4.0;
        const auto ns = std::int64_t(std::llround((drifted.trajectory[k].time + j / 4.0) * 1e9));
        drifted.scans.push_back({ns, std::uint32_t(k), pose});
      }
    }
    saveMap(drifted, at("scanned").toStdString());

    MainWindow w;
    w.resize(1400, 900);
    w.show();
    QCOMPARE(result(w, [&] { w.openMapAt(at("scanned")); }), QString());
    Scene& s = w.scene();
    auto* mouse = s.window()->GetInteractor();
    w.findChild<QAction*>("trajectoryEditor")->trigger();
    s.window()->SetSize(1000, 600);
    s.lookAt(w.map().trajectory[50].position);
    for (int i = 0; i < 16; ++i) mouse->InvokeEvent(vtkCommand::MouseWheelForwardEvent);

    auto* insert = w.findChild<QPushButton*>("insertNode");
    QVERIFY(insert && !insert->isEnabled());
    const std::size_t nodes = w.map().trajectory.size(), points = w.map().cloud->size(), scans = w.map().scans.size();
    const std::size_t scan = 4 * 50 + 1;  // half way from node 50 to 51
    const Eigen::Vector3d place = scanPoses(w.map())[scan].translation();
    QVERIFY((s.toPixels(place) - s.toPixels(w.map().trajectory[50].position)).norm() > 12);
    drag(mouse, s.toPixels(place), s.toPixels(place));
    QCOMPARE(w.selectedScan(), std::optional<std::size_t>(scan));
    QVERIFY(insert->isEnabled());
    QCOMPARE(result(w, [&] { insert->click(); }), QString());
    QCOMPARE(w.map().trajectory.size(), nodes + 1);
    QCOMPARE(w.map().cloud->size(), points);
    QCOMPARE(w.selectedNode(), std::size_t(51));
    QVERIFY(!w.selectedScan() && !insert->isEnabled() && !w.windowTitle().contains("path edited"));
    QVERIFY(pressable(w, "reset"));  // the map is not as opened
    // Undo takes it away and another can be chosen.
    QCOMPARE(result(w, [&] { w.undo(); }), QString());
    QCOMPARE(w.map().trajectory.size(), nodes);
    drag(mouse, s.toPixels(place), s.toPixels(place));
    QCOMPARE(w.selectedScan(), std::optional<std::size_t>(scan));
    QCOMPARE(result(w, [&] { insert->click(); }), QString());
    // Delete node takes just that node away again.
    QCOMPARE(result(w, [&] { w.findChild<QPushButton*>("deleteNode")->click(); }), QString());
    QCOMPARE(w.map().trajectory.size(), nodes);
    QCOMPARE(w.map().scans.size(), scans);
    QCOMPARE(w.map().cloud->size(), points);
    // Inserting does not throw away what Adjust said about the control points.
    addThree(w);
    auto* table = w.findChild<QTableWidget*>("landmarkTable");
    QCOMPARE(result(w, [&] { w.findChild<QPushButton*>("adjust")->click(); }), QString());
    QVERIFY(table->item(0, 2)->text().contains(QChar(0x2192)));
    w.findChild<QAction*>("trajectoryEditor")->trigger();  // Adjust closed it
    w.selectScan(4 * 50 + 1);
    QCOMPARE(result(w, [&] { insert->click(); }), QString());
    QVERIFY(table->item(0, 2)->text().contains(QChar(0x2192)));
    // A drag that starts on a tick moves the view, and chooses nothing.
    const Eigen::Vector3d tick = scanPoses(w.map())[4 * 50 + 2].translation();
    for (int i = 0; i < 16; ++i) mouse->InvokeEvent(vtkCommand::MouseWheelForwardEvent);
    s.lookAt(tick);  // reopening the editor showed the whole path again
    const Eigen::Vector2d on = s.toPixels(tick);
    for (const auto& p : w.map().trajectory) QVERIFY((s.toPixels(p.position) - on).norm() > 9);  // a tick, not a node
    drag(mouse, on, on + Eigen::Vector2d(0, 60));
    QVERIFY((s.toPixels(tick) - on).norm() > 30);
    QVERIFY(!w.selectedScan());
    // Zoomed out, ticks lie under nodes, and a click means the node.
    for (int i = 0; i < 16; ++i) mouse->InvokeEvent(vtkCommand::MouseWheelBackwardEvent);
    drag(mouse, s.toPixels(place), s.toPixels(place));
    QVERIFY(!w.selectedScan());
    // A map that did not record its scans says so where the ticks are explained.
    MainWindow old;
    QCOMPARE(result(old, [&] { old.openMapAt(driftedFolder()); }), QString());
    old.findChild<QAction*>("trajectoryEditor")->trigger();
    QVERIFY(old.findChild<QLabel*>("scan")->text().contains("Process the recording again"));
  }

  void checksAFolderOfSubmittals() {
    MainWindow w;
    const QString in = driveFolder();
    QTemporaryDir dir;
    const QString out = dir.filePath("results");
    QCOMPARE(result(w, [&] { w.runCertifyingMapAt(in, out); }), QString());
    QVERIFY(QFileInfo::exists(out + "/summary.html"));
    QVERIFY(QFileInfo::exists(out + "/summary.csv"));
    // Not over results that are there.
    QVERIFY(result(w, [&] { w.runCertifyingMapAt(in, out); }).contains("already holds files"));
  }

  void listsSlamWarningsColorsTheStretchAndExportsThem() {
    MainWindow w;
    w.resize(1400, 900);
    w.show();
    auto* action = w.findChild<QAction*>("slamWarnings");
    QVERIFY(action && !action->isEnabled());
    Map map = openMap(cornerFolder().toStdString());
    SlamLog log;
    const auto& path = map.trajectory;
    log.events = {{SlamEvent::WeakGeometry, path.front().timeNs, path.back().timeNs, 2, 5, "2 directions"}};
    map.slam = log;
    saveMap(map, at("warned").toStdString());
    QCOMPARE(result(w, [&] { w.openMapAt(at("warned")); }), QString());
    QVERIFY(action->isEnabled());
    action->trigger();
    auto* table = w.findChild<QTableWidget*>("slamWarningsTable");
    QVERIFY(table && table->isVisible());
    QCOMPARE(table->rowCount(), 1);
    QCOMPARE(table->item(0, 3)->text(), QString("Weak geometry"));
    QVERIFY(w.slamStretchesShown() > 0);
    QCOMPARE(result(w, [&] { w.exportSlamLogTo(at("warnings.csv")); }), QString());
    QVERIFY(QFile::exists(at("warnings.csv")));
    action->trigger();
    QVERIFY(!table->isVisible());
    QCOMPARE(int(w.slamStretchesShown()), 0);
  }

  void listsTheSurveyStepsAndCleansTheMapAsOne() {
    MainWindow w;
    w.resize(1400, 900);
    w.show();
    auto* guide = w.findChild<QAction*>("guide");
    auto* clean = w.findChild<QAction*>("cleanMap");
    QVERIFY(guide && clean && !clean->isEnabled());
    guide->trigger();
    auto* table = w.findChild<QTableWidget*>("guideTable");
    auto* next = w.findChild<QPushButton*>("guideNext");
    QVERIFY(table && table->isVisible());
    QCOMPARE(table->rowCount(), 7);
    QVERIFY(next->text().contains("recording"));
    saveMap(openMap(cornerFolder().toStdString()), at("guided").toStdString());
    QCOMPARE(result(w, [&] { w.openMapAt(at("guided")); }), QString());
    QVERIFY(clean->isEnabled());
    QCOMPARE(table->item(0, 1)->text(), QString("Done"));
    QVERIFY(next->text().contains("moving"));
    // It asks for the box around the vehicle; Settings cannot be opened here, without a bag.
    QString asked;
    QTimer::singleShot(0, &w, [&] {
      if (auto* dialog = qobject_cast<QInputDialog*>(QApplication::activeModalWidget())) {
        asked = dialog->textValue();
        dialog->setTextValue("-100, 100, -100, 100, -100, 100");
        dialog->accept();
      }
    });
    QCOMPARE(result(w, [&] { next->click(); }), QString());
    QCOMPARE(asked, QString("0, 0, 0, 0, 0, 0"));
    QVERIFY(w.statusBar()->currentMessage().startsWith("Removed "));
    QVERIFY(!w.statusBar()->currentMessage().startsWith("Removed 0 "));
  }

  void showsEdgesAndLinesAndSnapsToTheirEnds() {
    MainWindow w;
    w.resize(1400, 900);
    w.show();
    auto* action = w.findChild<QAction*>("edgesAndLines");
    QVERIFY(action && !action->isEnabled());
    // The map of cornerFolder() in survey coordinates, and lines in the same: a wall's foot and the corner above its end.
    const Eigen::Vector3d origin(436500, 3352200, 0);
    Map map = openMap(cornerFolder().toStdString());
    map.origin = origin;
    saveMap(map, at("surveyed").toStdString());
    const auto ply = at("lines.ply");
    writeLines({{{4, 5, 0}, {10, 5, 0}, SegmentKind::Ground}, {{10, 5, 0}, {10, 5, 4}, SegmentKind::Corner}}, origin, 32617,
               ply.toStdString());
    // Opened with no map, they are shown by themselves, and their ends as points.
    QCOMPARE(result(w, [&] { w.openMapAt(ply); }), QString());
    QTRY_COMPARE(int(w.linesShown()), 2);
    QCOMPARE(int(w.scene().shownPoints()), 4);
    w.closeMap();
    QCOMPARE(result(w, [&] { w.openMapAt(at("surveyed")); }), QString());
    QVERIFY(action->isEnabled() && !action->isChecked());
    QCOMPARE(result(w, [&] { w.openMapAt(ply); }), QString());  // onto the map that is open
    QCOMPARE(int(w.linesShown()), 2);
    QVERIFY(action->isChecked());
    // Measure takes the end of a line, also where no map point is shown.
    w.setSnapping(true);
    w.setMeasuring(true);
    Scene& s = w.scene();
    s.window()->SetSize(1000, 600);
    w.scene().setVisible(Layer::Map, false);
    s.lookAt({7, 5, 0});
    s.window()->Render();
    const Eigen::Vector2d end = s.toPixels({4, 5, 0});
    auto* mouse = s.window()->GetInteractor();
    mouse->SetEventInformation(int(std::lround(end.x())) + 3, int(std::lround(end.y())));
    mouse->InvokeEvent(vtkCommand::MouseMoveEvent);
    QCOMPARE(w.snapShown(), std::string("line end"));
    w.setMeasuring(false);
    // The trajectory editor shows the path only.
    w.setEditor(true);
    QCOMPARE(int(w.linesShown()), 0);
    w.setEditor(false);
    QCOMPARE(int(w.linesShown()), 2);
    // Hidden, and nothing to snap to.
    action->trigger();
    QCOMPARE(int(w.linesShown()), 0);
    // Lines from somewhere else are refused.
    writeLines({{{4, 5, 0}, {10, 5, 0}, SegmentKind::Ground}}, origin + Eigen::Vector3d(5000, 0, 0), 32617,
               at("elsewhere.ply").toStdString());
    QVERIFY(result(w, [&] { w.openLinesAt(at("elsewhere.ply")); }).contains("nowhere near"));
    QCOMPARE(int(w.linesShown()), 0);
    // They go with the map.
    QCOMPARE(result(w, [&] { w.openLinesAt(ply); }), QString());
    w.closeMap();
    QCOMPARE(int(w.linesShown()), 0);
    QVERIFY(!action->isEnabled());
  }

  void drawsAnApprovedArea() {
    MainWindow w;
    w.resize(1400, 900);
    w.show();
    auto* action = w.findChild<QAction*>("approvedArea");
    QVERIFY(action && !action->isEnabled());
    QCOMPARE(result(w, [&] { w.openMapAt(driveFolder()); }), QString());
    QVERIFY(action->isEnabled());
    action->trigger();
    QVERIFY(w.isDrawingArea() && action->isChecked());
    QCOMPARE(w.scene().view(), View::Top);
    AreaTool& tool = w.approvedArea();
    auto* save = w.findChild<QPushButton*>("saveArea");
    QVERIFY(!save->isEnabled());
    // A click in the view is a corner.
    Scene& s = w.scene();
    s.window()->SetSize(1000, 600);
    auto* mouse = s.window()->GetInteractor();
    drag(mouse, {300, 200}, {300, 200});
    QTest::qWait(10);
    QCOMPARE(int(tool.corners().size()), 1);
    tool.clear();
    for (const auto& c : {Eigen::Vector2d(0, 0), Eigen::Vector2d(40, 0), Eigen::Vector2d(40, 20), Eigen::Vector2d(0, 20)})
      tool.add(c);
    QVERIFY(save->isEnabled());
    QVERIFY(w.findChild<QLabel*>("areaSize")->text().contains("800"));
    s.lookAt({20, 10, 0});
    s.window()->Render();
    // A dot every 10 pixels or so along the outline, however near or far the view is.
    const auto around = [&] {
      double out = 0;
      for (std::size_t i = 0; i < 4; ++i) {
        const auto a = tool.corners()[i], b = tool.corners()[(i + 1) % 4];
        out += (s.toPixels({b.x(), b.y(), 0}) - s.toPixels({a.x(), a.y(), 0})).norm();
      }
      return out;
    };
    QVERIFY2(std::abs(tool.dots() - around() / 10) <= 4, qPrintable(QString("%1 %2").arg(tool.dots()).arg(around())));
    // Escape leaves the tool; the outline stays.
    QTest::keyClick(&w, Qt::Key_Escape);
    QVERIFY(!w.isDrawingArea());
    QCOMPARE(int(tool.corners().size()), 4);
    // Saved in full coordinates, and read back.
    tool.save(at("approved-area.csv"));
    QFile file(at("approved-area.csv"));
    QVERIFY(file.open(QIODevice::ReadOnly));
    QVERIFY(file.readAll().startsWith("x,y\n"));
    tool.clear();
    tool.open(at("approved-area.csv"));
    QCOMPARE(int(tool.corners().size()), 4);
    QVERIFY((tool.corners()[2] - Eigen::Vector2d(40, 20)).norm() < 0.01);
    // It is saved in the map's unit of the moment, also when that changes with the tool on.
    w.setDrawingArea(true);
    giveFeetControl(w);
    tool.clear();
    for (const auto& c : {Eigen::Vector2d(0, 0), Eigen::Vector2d(100, 0), Eigen::Vector2d(100, 100)}) tool.add(c);
    tool.save(at("feet-area.csv"));
    QFile feet(at("feet-area.csv"));
    QVERIFY(feet.open(QIODevice::ReadOnly));
    const QByteArray written = feet.readAll();
    // The second corner is 100 m east of the first: 328.083 US survey feet.
    const auto lines = written.split('\n');
    const double east = lines[2].split(',')[0].toDouble() - lines[1].split(',')[0].toDouble();
    QVERIFY2(std::abs(east - 328.083) < 0.002, written.constData());
    w.setMeasuring(true);
    QVERIFY(!w.isDrawingArea());
  }

  void localizesAnOpenLasByClickingItsPoints() {
    const auto write = [&](const char* name, const std::string& text) {
      std::ofstream(at(name).toStdString(), std::ios::binary) << text;
      return at(name);
    };
    const QString las = write("site.las", las_file::las({{100, 200, 10}, {140, 200, 11}, {100, 230, 12}}));
    // Where A and B must be: a quarter turn about A, then 5 east, and 5 up.
    const QString targets = write("site-to.csv", "name,x,y,z\nA,105,200,15\nB,105,240,16\n");

    MainWindow w;
    w.resize(1400, 900);
    w.show();
    QVERIFY(!enabled(w, "localizeLas"));
    QCOMPARE(result(w, [&] { w.openMapAt(las); }), QString());
    QVERIFY(enabled(w, "localizeLas"));
    w.setView(View::Top);
    w.setSnapping(false);
    w.findChild<QAction*>("localizeLas")->trigger();
    auto* dialog = w.findChild<LasLocalizeDialog*>();
    QVERIFY(dialog && dialog->isVisible() && !dialog->isModal());
    auto* save = dialog->findChild<QPushButton*>("lasSave");
    auto* table = dialog->findChild<QTableWidget*>("lasPoints");
    QVERIFY(!dialog->waiting() && !save->isEnabled());
    dialog->loadTargets(targets);
    QCOMPARE(table->rowCount(), 2);
    // Nothing is taken from the map until the button is pressed.
    auto* pick = dialog->findChild<QPushButton*>("lasPick");
    auto* x = dialog->findChild<QLineEdit*>("lasSourceX");
    auto* y = dialog->findChild<QLineEdit*>("lasSourceY");
    auto* z = dialog->findChild<QLineEdit*>("lasSourceZ");
    QVERIFY(pick && x && y && z);
    QVERIFY(pick->isEnabled() && !dialog->waiting() && table->currentRow() == 0 && !save->isEnabled());
    QVERIFY(x->text().isEmpty());
    pick->click();
    QVERIFY(dialog->waiting());

    Scene& s = w.scene();
    QVERIFY(QTest::qWaitForWindowExposed(&w));
    QTest::qWait(100);
    // With graphics the view has the size that the layout gives it, and takes a size set by hand back at any moment.
    // Without, as on a server with no display, it has none.
    if (s.window()->GetSize()[0] == 0) s.window()->SetSize(1000, 600);
    const auto click = [&](double x, double y, double z) {
      const Eigen::Vector2d pixel = s.toPixels(Eigen::Vector3d(x, y, z) - *w.map().origin);
      drag(s.window()->GetInteractor(), pixel, pixel);
      QTest::qWait(1);
    };
    click(100, 200, 10);
    QCOMPARE(table->currentRow(), 1);
    click(140, 200, 11);
    QVERIFY(!dialog->waiting() && !pick->isChecked());  // all are picked: a click is for looking again
    table->setCurrentCell(0, 0);                        // the boxes show the selected point
    QCOMPARE(x->text(), QString("100.000"));
    QCOMPARE(y->text(), QString("200.000"));
    QCOMPARE(z->text(), QString("10.000"));
    // Or type it. Enter keeps the dialog open and saves nothing.
    QVERIFY(!x->isReadOnly());
    x->selectAll();
    QTest::keyClicks(x, "101");
    QTest::keyClick(x, Qt::Key_Return);
    QCOMPARE(table->item(0, 1)->text(), QString("101.000"));
    QCOMPARE(table->currentRow(), 0);
    QVERIFY(dialog->isVisible() && save->isEnabled());
    x->selectAll();
    QTest::keyClicks(x, "100");
    QTest::keyClick(x, Qt::Key_Return);
    QCOMPARE(table->item(0, 1)->text(), QString("100.000"));
    QVERIFY2(save->isEnabled(), qPrintable(dialog->findChild<QPlainTextEdit*>("lasReport")->toPlainText()));
    QVERIFY(dialog->findChild<QPlainTextEdit*>("lasReport")->toPlainText().contains("turned +90"));

    if (const auto shot = qEnvironmentVariable("LOCALIZE_LAS_SHOT"); !shot.isEmpty()) dialog->grab().save(shot);
    QCOMPARE(result(w, [&] { w.localizeLasTo(at("moved.las")); }), QString());
    const Map moved = openLas(at("moved.las").toStdString());
    QCOMPARE(int(moved.cloud->size()), 3);
    const auto& c = (*moved.cloud)[2];
    QVERIFY(std::abs(c.x + moved.origin->x() - 75) < 0.01 && std::abs(c.y + moved.origin->y() - 200) < 0.01);
    QVERIFY(QFile::exists(at("moved.txt")) && QFile::exists(at("moved-picked.csv")));

    // Another file: what was picked in this one is no use there.
    QCOMPARE(result(w, [&] { w.openMapAt(at("moved.las")); }), QString());
    QTRY_VERIFY(!w.findChild<LasLocalizeDialog*>() || !w.findChild<LasLocalizeDialog*>()->isVisible());
  }

  void colorsByTheThreeThemes() {
    Map varied = driveMap(0.5, true);
    for (std::size_t i = 0; i < varied.cloud->size(); ++i) (*varied.cloud)[i].intensity = float(i % 100);
    saveMap(varied, at("themes").toStdString());
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(at("themes")); }), QString());
    auto* colorBy = w.findChild<QComboBox*>("colorBy");
    QCOMPARE(colorBy->count(), 7);
    for (int i = 0; i < 3; ++i) {
      QCOMPARE(colorBy->itemText(4 + i), QString("Theme-%1").arg(i + 1));
      QVERIFY(!colorBy->itemData(4 + i, Qt::ToolTipRole).toString().isEmpty());
      QVERIFY(colorBy->model()->flags(colorBy->model()->index(4 + i, 0)) & Qt::ItemIsEnabled);
    }
    const MapCloud* cloud = w.map().cloud.get();  // again after opening another map
    const auto colorOf = [&](std::size_t point) {
      auto* actors = w.scene().renderer()->GetActors();
      actors->InitTraversal();
      while (auto* actor = actors->GetNextActor()) {
        auto* data = actor->GetMapper() ? vtkPolyData::SafeDownCast(actor->GetMapper()->GetInput()) : nullptr;
        auto* rgb = data ? vtkUnsignedCharArray::SafeDownCast(data->GetPointData()->GetScalars()) : nullptr;
        if (rgb && rgb->GetNumberOfTuples() == vtkIdType(cloud->size()))
          return QColor(rgb->GetValue(3 * point), rgb->GetValue(3 * point + 1), rgb->GetValue(3 * point + 2));
      }
      return QColor();
    };
    const auto lowest = [&](auto value) {
      return std::size_t(std::min_element(cloud->begin(), cloud->end(), [&](auto& a, auto& b) { return value(a) < value(b); }) -
                         cloud->begin());
    };
    const auto highest = [&](auto value) {
      return std::size_t(std::max_element(cloud->begin(), cloud->end(), [&](auto& a, auto& b) { return value(a) < value(b); }) -
                         cloud->begin());
    };
    const auto z = [](const pcl::PointXYZI& p) { return p.z; };
    const auto intensity = [](const pcl::PointXYZI& p) { return p.intensity; };

    colorBy->setCurrentIndex(4);  // rainbow by height
    QCOMPARE(colorOf(lowest(z)), QColor(0, 0, 255));
    QCOMPARE(colorOf(highest(z)), QColor(255, 0, 0));
    colorBy->setCurrentIndex(5);  // grayscale by intensity
    QCOMPARE(colorOf(lowest(intensity)), QColor(0, 0, 0));
    QCOMPARE(colorOf(highest(intensity)), QColor(255, 255, 255));
    colorBy->setCurrentIndex(6);  // the rainbow, shaded by intensity
    const QColor top = colorOf(highest(z));
    QVERIFY2(top.red() > 0 && top.green() == 0 && top.blue() == 0, qPrintable(top.name()));

    // All of one intensity: as if all were strong, not all black.
    QCOMPARE(result(w, [&] { w.openMapAt(driveFolder()); }), QString());
    cloud = w.map().cloud.get();
    QCOMPARE(colorBy->currentIndex(), 6);
    QCOMPARE(colorOf(highest(z)), QColor(255, 0, 0));
    colorBy->setCurrentIndex(5);
    QCOMPARE(colorOf(0), QColor(255, 255, 255));
  }

  void opensLasFilesForLookingAt() {
    std::vector<las_file::P> points;
    for (int i = 0; i < 200; ++i)
      points.push_back({1000000.0 + i, 500000.0 + (i % 20), i < 150 ? 100.0 : 130.0, std::uint8_t(i < 150 ? 2 : 6), 65535});
    const std::string bytes = las_file::las(
        points,
        "PROJCS[\"feet\",GEOGCS[\"g\",DATUM[\"d\",SPHEROID[\"s\",6378137,298.257]],PRIMEM[\"Greenwich\",0],"
        "UNIT[\"degree\",0.0174532925199433]],PROJECTION[\"Transverse_Mercator\"],PARAMETER[\"central_meridian\",-81],"
        "UNIT[\"US survey foot\",0.304800609601219]]");
    QFile file(at("feet.las"));
    QVERIFY(file.open(QIODevice::WriteOnly));
    file.write(bytes.data(), qint64(bytes.size()));
    file.close();

    MainWindow w;
    w.resize(1400, 900);
    w.show();
    const QString normal = driveFolder();
    QCOMPARE(result(w, [&] { w.openMapAt(normal); }), QString());
    auto* colorBy = w.findChild<QComboBox*>("colorBy");
    const auto offered = [&](int i) { return (colorBy->model()->flags(colorBy->model()->index(i, 0)) & Qt::ItemIsEnabled) != 0; };
    QVERIFY(!offered(2) && !offered(3));

    // An audit trail on show does not stay up over a file that has none.
    w.findChild<QAction*>("auditTrail")->trigger();
    QDialog* trailWindow = w.findChild<AuditWindow*>();
    QVERIFY(trailWindow && trailWindow->isVisible());

    QCOMPARE(result(w, [&] { w.openMapAt(file.fileName()); }), QString());
    QVERIFY(w.map().las);
    QVERIFY(!trailWindow->isVisible());
    // Nothing asks for a recording to be processed again: there is none.
    for (const char* name : {"pathInfo", "landmarkHint"}) {
      const QString text = w.findChild<QLabel*>(name)->text();
      QVERIFY2(text.contains("only looked at") && !text.contains("bag"), qPrintable(text));
    }
    QCOMPARE(int(w.map().cloud->size()), 200);
    const QString info = w.findChild<QLabel*>("mapInfo")->text();
    QVERIFY2(info.contains("View only") && info.contains("US survey feet"), qPrintable(info));
    for (const char* name : {"saveMap", "saveMapAs", "export", "report", "trajectoryEditor", "exportTrajectory", "georeference"})
      if (auto* a = w.findChild<QAction*>(name)) QVERIFY2(!a->isEnabled(), name);
    for (const char* name : {"placeLandmark", "importLandmarks", "importReference"})
      QVERIFY2(!w.findChild<QPushButton*>(name)->isEnabled(), name);
    auto* trail = w.findChild<QAction*>("auditTrail");
    emit qobject_cast<QMenu*>(trail->parent())->aboutToShow();
    QVERIFY(!trail->isEnabled());
    w.saveMapTo(at("not-saved"));
    w.exportMapTo(at("not-exported.las"));
    QVERIFY(!QFileInfo::exists(at("not-saved")) && !QFileInfo::exists(at("not-exported.las")));

    // It keeps its own unit.
    QCOMPARE(w.map().units, Units::UsSurveyFeet);
    QVERIFY(!w.findChild<QAction*>("saveMap")->isEnabled());

    // Measuring stays.
    QVERIFY(w.findChild<QAction*>("measure")->isEnabled());
    w.setMeasuring(true);
    QVERIFY(w.isMeasuring());
    w.setMeasuring(false);
    // Colored by what the file holds.
    QVERIFY(offered(2) && offered(3));
    const auto colorOf = [&](vtkIdType point) {
      auto* actors = w.scene().renderer()->GetActors();
      actors->InitTraversal();
      while (auto* actor = actors->GetNextActor()) {
        auto* data = actor->GetMapper() ? vtkPolyData::SafeDownCast(actor->GetMapper()->GetInput()) : nullptr;
        auto* rgb = data ? vtkUnsignedCharArray::SafeDownCast(data->GetPointData()->GetScalars()) : nullptr;
        if (rgb && rgb->GetNumberOfTuples() == 200)
          return QColor(rgb->GetValue(3 * point), rgb->GetValue(3 * point + 1), rgb->GetValue(3 * point + 2));
      }
      return QColor();
    };
    colorBy->setCurrentIndex(2);
    QCOMPARE(colorOf(0), QColor(170, 130, 90));   // ground
    QCOMPARE(colorOf(199), QColor(225, 90, 60));  // building
    QVERIFY(info.contains("bridge"));
    colorBy->setCurrentIndex(3);
    QCOMPARE(colorOf(0), QColor(255, 0, 0));  // the file's own
    QCOMPARE(w.findChild<MeasurePanel*>()->unit().meters, kUsSurveyFoot);
    // The height slice is in the file's elevations and unit.
    w.setView(View::Top);
    auto* from = w.findChild<QDoubleSpinBox*>("sliceFrom");
    auto* to = w.findChild<QDoubleSpinBox*>("sliceTo");
    QVERIFY2(from->suffix().contains("ft"), qPrintable(from->suffix()));
    from->setValue(120), to->setValue(140);
    w.findChild<QCheckBox*>("slice")->setChecked(true);
    QCOMPARE(int(w.scene().shownPoints()), 50);
    w.findChild<QCheckBox*>("slice")->setChecked(false);

    // A map of the program's own afterward is as usable as before.
    QCOMPARE(result(w, [&] { w.openMapAt(normal); }), QString());
    QVERIFY(w.findChild<QPushButton*>("placeLandmark")->isEnabled());
    QVERIFY(w.findChild<QAction*>("saveMapAs")->isEnabled());
    QVERIFY(!offered(2) && !offered(3));
    QCOMPARE(colorBy->currentIndex(), 0);
    QCOMPARE(from->suffix(), QString(" m"));
    QCOMPARE(from->value(), -3.0);
  }

  void menuReachesEverything() {
    MainWindow w;
    QStringList names;
    for (auto* a : w.menuBar()->actions()) names << a->text().remove('&');
    QCOMPARE(names, QStringList({"File", "Edit", "View", "Export", "Tools", "Settings", "Help"}));
    // One line for each group of settings.
    QStringList pages;
    for (auto* a : w.menuBar()->actions().at(5)->menu()->actions()) pages << a->text().remove('&');
    QCOMPARE(pages, QStringList({"Mapping…", "Units…", "Loop closure…", "Lidar…", "IMU…", "GPS…", "Limits…"}));
    const auto menuOf = [&](const char* name) {
      for (auto* m : w.findChildren<QMenu*>())
        for (auto* a : m->actions())
          if (a->objectName() == name && !qobject_cast<QToolButton*>(m->parent())) return std::pair{m, a};
      return std::pair<QMenu*, QAction*>{};
    };
    for (const char* name : {"import",
                             "openFolder",
                             "openFile",
                             "saveMap",
                             "saveMapAs",
                             "closeMap",
                             "exit",
                             "export",
                             "exportTrajectory",
                             "exportLandmarks",
                             "exportLines",
                             "exportErrors",
                             "report",
                             "run",
                             "georeference",
                             "undo",
                             "measure",
                             "snap",
                             "pathShift",
                             "measure3d",
                             "certifyingMap",
                             "openLas",
                             "localize"})
      QVERIFY2(menuOf(name).first, name);
    // Those that stand for a button follow it.
    const auto [menu, place] = menuOf("menu_placeLandmark");
    QVERIFY(menu);
    emit menu->aboutToShow();
    QVERIFY(!place->isEnabled());
    emit menu->aboutToHide();
    QCOMPARE(result(w, [&] { w.openMapAt(driveFolder()); }), QString());
    emit menu->aboutToShow();
    QVERIFY(place->isEnabled() && !place->isChecked());
    place->trigger();
    QVERIFY(w.findChild<QPushButton*>("placeLandmark")->isChecked());
    const auto [tools, remove] = menuOf("menu_clearReference");
    emit tools->aboutToShow();
    QVERIFY(!remove->isEnabled());  // there is none
    // Each view's entry says what it does, and shows which one is on.
    for (const auto& [name, words] :
         {std::pair{"viewTop", "Top"}, {"viewSide", "Side"}, {"viewFpv", "First person"}, {"viewPerspective", "Perspective"}}) {
      const auto [views, entry] = menuOf(qPrintable(QString("menu_") + name));
      QVERIFY(views && entry->text().startsWith(words));
      entry->trigger();
      QVERIFY(w.findChild<QToolButton*>(name)->isChecked());
      emit views->aboutToShow();
      for (auto* a : views->actions())
        if (a->objectName().startsWith("menu_view")) QCOMPARE(a->isChecked(), a == entry);
      emit views->aboutToHide();
    }
    // No two share a shortcut: neither would work.
    QStringList keys;
    for (auto* a : w.findChildren<QAction*>())
      if (!a->shortcut().isEmpty()) keys << a->shortcut().toString();
    QCOMPARE(keys.removeDuplicates(), 0);
  }
  void fitsOnASmallScreen() {
    MainWindow w;
    QFont large = w.font();  // as with a text scaling of 1.25
    large.setPointSizeF(large.pointSizeF() * 1.25);
    w.setFont(large);
    w.resize(1280, 680);  // a laptop's 1366 x 768 without the desktop's bars
    w.show();
    QVERIFY(QTest::qWaitForWindowExposed(&w));
    QVERIFY2(w.height() <= 680 && w.width() <= 1280, qPrintable(QString("%1 x %2").arg(w.width()).arg(w.height())));
    auto* graph = w.findChild<QWidget*>("trackGraph");
    QVERIFY(graph->isVisible() && graph->height() >= 60 + 4 * graph->fontMetrics().height());  // room for the graph itself
    QVERIFY(graph->mapTo(&w, QPoint(0, graph->height())).y() <= w.height());
    // Scrolling over a box leaves its value alone.
    auto* units = w.findChild<QDoubleSpinBox*>("sliceFrom");
    const double before = units->value();
    const QPointF at(5, 5);
    QWheelEvent wheel(at, units->mapToGlobal(at.toPoint()), {}, {0, -120}, Qt::NoButton, Qt::NoModifier, Qt::NoScrollPhase,
                      false);
    QApplication::sendEvent(units, &wheel);
    QCOMPARE(units->value(), before);
  }
  void misclosureIsOfferedAndSpread() {
    Misclosure found;
    found.how = Misclosure::ClearMatch, found.error = {0.12344, -0.5, 0}, found.length = 500;
    Config c;
    SettingsDialog d(c, c, nullptr, found, unitOf(Units::UsSurveyFeet, 0));
    QVERIFY(d.findChild<QLabel*>("measuredMisclosure")->text().contains("1:971"));
    auto* ok = d.findChild<QDialogButtonBox*>()->button(QDialogButtonBox::Ok);
    auto* spread = d.findChild<QCheckBox*>("misclosureDistribute");
    spread->click();  // fills in the gap of this map
    QVERIFY(ok->isEnabled());
    QVERIFY(std::abs(d.config().misclosure.x() - 0.12344) < 2e-6);  // filled in as feet
    auto* amount = d.findChild<QLineEdit*>("misclosure");
    amount->setText("1, 2, 3");
    spread->click();                                                      // turning it off leaves the amount alone
    QVERIFY(std::abs(d.config().misclosure.x() - kUsSurveyFoot) < 1e-7);  // typed in feet
    d.findChild<QPushButton*>("useMeasured")->click();
    QVERIFY(std::abs(d.config().misclosure.x() - 0.12344) < 2e-6);
    spread->click();
    Config kept;  // an amount from a settings file is not replaced by opening the window
    kept.misclosureDistribute = true, kept.misclosure = {0.2, 0.1, 0};
    QCOMPARE(SettingsDialog(kept, kept, nullptr, found).config().misclosure.x(), 0.2);
    d.findChild<QCheckBox*>("loopClosureForce")->setChecked(true);
    QVERIFY(!ok->isEnabled());  // one or the other
    d.findChild<QCheckBox*>("loopClosureForce")->click();
    d.findChild<QCheckBox*>("loopClosureForce")->click();  // turning one on turns the other off
    QVERIFY(d.config().loopClosureForce && !d.config().misclosureDistribute && ok->isEnabled());
    spread->click();
    QVERIFY(!d.config().loopClosureForce && d.config().misclosureDistribute && ok->isEnabled());
    SettingsDialog real(c, c, nullptr, found, unitOf(Units::Meters, 0), "That gap is real.");
    QVERIFY(real.findChild<QLabel*>("measuredMisclosure")->text().endsWith("That gap is real."));
    SettingsDialog none(c, c);
    QVERIFY(!none.findChild<QPushButton*>("useMeasured")->isEnabled());
    none.findChild<QCheckBox*>("misclosureDistribute")->click();
    QVERIFY(!none.findChild<QDialogButtonBox*>()->button(QDialogButtonBox::Ok)->isEnabled());  // no map, no amount

    MainWindow w;  // and through a run
    importBox(w);
    QCOMPARE(result(w, [&] { w.runMapping(); }), QString());
    const Eigen::Vector3d end = w.map().trajectory.back().position, start = w.map().trajectory.front().position;
    c = w.config();
    c.misclosureDistribute = true;
    c.misclosure = {0.2, 0.1, 0};
    QCOMPARE(result(w, [&] { w.setConfig(c); }), QString());
    QCOMPARE(result(w, [&] { w.runMapping(); }), QString());
    QVERIFY((end - w.map().trajectory.back().position - c.misclosure).norm() < 1e-5);
    QVERIFY(w.map().trajectory.front().position == start);
    QVERIFY(w.statusBar()->currentMessage().contains("0.224 m spread along the path"));
    QCOMPARE(w.config().misclosure.x(), 0.2);  // the amount being used stays
  }

  void rightPanelHasLandmarksTopicsAndLogs() {
    const QString log = at("errors-tabs.csv");
    QFile::remove(log);
    qputenv("LIO_SAM_ERROR_LOG", log.toUtf8());
    MainWindow w;
    auto* dock = w.findChild<QDockWidget*>("rightDock");
    QVERIFY(dock);
    QCOMPARE(dock->windowTitle(), QString("Properties"));
    auto* tabs = w.findChild<QTabWidget*>("rightTabs");
    QVERIFY(tabs);
    QCOMPARE(tabs->count(), 4);
    QCOMPARE(tabs->tabText(0), QString("Landmarks"));
    QCOMPARE(tabs->tabText(1), QString("Topics"));
    QCOMPARE(tabs->tabText(2), QString("Config"));
    QCOMPARE(tabs->tabText(3), QString("Logs"));
    QVERIFY(w.findChild<QPushButton*>("placeLandmark"));  // the landmarks are on the first tab, as before

    // Topics: the imported recording, beside the settings.
    auto* topics = w.findChild<QTextBrowser*>("topicsView");
    QVERIFY(topics);
    importBox(w);
    QTRY_VERIFY2(topics->toPlainText().contains("box.mcap"), qPrintable(topics->toPlainText()));
    QTRY_VERIFY(topics->toPlainText().contains("Conflicts with the settings"));

    // Logs: each error as it happens, newest first.
    auto* errors = w.findChild<QTableWidget*>("logsTable");
    QVERIFY(errors);
    std::ofstream(at("bad-tabs.csv").toStdString()) << "A,1\n";
    const QString said = result(w, [&] { w.importLandmarksFrom(at("bad-tabs.csv")); });
    QVERIFY(!said.isEmpty());
    QTRY_COMPARE(errors->rowCount(), 1);
    QCOMPARE(errors->item(0, 3)->text(), QString(said).remove(QFileInfo(at("x")).absolutePath() + "/"));  // as the log keeps it
    qputenv("LIO_SAM_ERROR_LOG", at("errors.csv").toUtf8());
  }

  void savingWritesRosTopics() {
    MainWindow w;
    importBox(w);
    QCOMPARE(result(w, [&] { w.runMapping(); }), QString());
    // Read when the map was made, not again at each save: that can take long for a large or compressed recording.
    QVERIFY(QFile::rename(at("box.mcap"), at("box-away.mcap")));
    QCOMPARE(result(w, [&] { w.saveMapTo(at("with-topics")); }), QString());
    QVERIFY(QFile::rename(at("box-away.mcap"), at("box.mcap")));
    QFile report(at("with-topics/ROSTOPICS.md"));
    QVERIFY(report.open(QIODevice::ReadOnly));
    const QString text = QString::fromUtf8(report.readAll());
    QVERIFY2(text.startsWith("# box.mcap"), qPrintable(text));
    QVERIFY2(text.contains("## Conflicts with the settings"), qPrintable(text));
    // A map that was opened, not made from the recording, gets none.
    QCOMPARE(result(w, [&] { w.openMapAt(at("with-topics")); }), QString());
    QCOMPARE(result(w, [&] { w.saveMapTo(at("opened-again")); }), QString());
    QVERIFY(!QFile::exists(at("opened-again/ROSTOPICS.md")));
    // The settings it was made with go with the map, opened or not (plugins/report-config).
    for (const char* folder : {"with-topics", "opened-again"}) {
      QFile settings(at(folder) + "/RUN-Config.md");
      QVERIFY2(settings.open(QIODevice::ReadOnly), folder);
      QVERIFY(QString::fromUtf8(settings.readAll()).contains("- Recording: box.mcap"));
    }
  }

  void configTabShowsTheSettingsOfTheRun() {
    MainWindow w;
    auto* config = w.findChild<QTextBrowser*>("configView");
    QVERIFY(config);
    QVERIFY2(config->toPlainText().contains("Settings for the next run"), qPrintable(config->toPlainText()));
    importBox(w);
    QTRY_VERIFY2(config->toPlainText().contains("Lidar"), qPrintable(config->toPlainText()));
    QVERIFY(!config->toPlainText().contains("Recording: box.mcap"));
    QCOMPARE(result(w, [&] { w.runMapping(); }), QString());
    QTRY_VERIFY2(config->toPlainText().contains("Recording: box.mcap"), qPrintable(config->toPlainText()));
    QVERIFY(config->toPlainText().contains("Settings this map was made with"));
  }

  void rebuildsAlongTheEditedPath() {
    MainWindow w;
    importBox(w);
    QVERIFY(!enabled(w, "rebuild"));
    QCOMPARE(result(w, [&] { w.runMapping(); }), QString());
    QVERIFY(enabled(w, "rebuild"));
    const std::size_t few = w.map().cloud->size(), last = w.map().trajectory.size() - 1;
    w.setFlat(false);
    w.selectStretch(0, last);
    QCOMPARE(result(w, [&] { w.editPath({{0, 0, 2}, {0, 0, 0}}, 0); }), QString());
    const auto path = w.map().trajectory;
    const QString all = at("rebuilt-all"), thin = at("rebuilt-thin");
    QSignalSpy progress(&w, &MainWindow::progressed);
    QCOMPARE(result(w, [&] { w.rebuildTo(all, {0, true, 0}); }), QString());
    const std::size_t many = w.map().cloud->size();
    QVERIFY(many > 10 * few);
    QVERIFY(progress.count() > 0);
    QVERIFY(w.statusBar()->currentMessage().startsWith("Rebuilt from 120 scans"));
    QCOMPARE(w.map().trajectory.size(), path.size());
    QVERIFY(w.map().trajectory[last].position == path[last].position);
    QVERIFY(!enabled(w, "saveMap"));  // it already is
    QCOMPARE(openMap(all.toStdString()).cloud->size(), many);
    QCOMPARE(result(w, [&] { w.rebuildTo(thin, {0.2, true, 0}); }), QString());
    QVERIFY(w.map().cloud->size() < many / 10);
    // A bend after rebuilding is noted, and Undo takes the note away with the bend.
    w.setFlat(false);
    w.selectStretch(1, 2);
    QCOMPARE(result(w, [&] { w.editPath({{0, 0, 1}, {0, 0, 0}}, 0); }), QString());
    QVERIFY(w.map().rebuilt->pathChanged);
    QCOMPARE(result(w, [&] { w.undo(); }), QString());
    QVERIFY(!w.map().rebuilt->pathChanged);
    // Never over something that is there; and stopping leaves the map as it was.
    const auto cloud = w.map().cloud;
    QVERIFY(!result(w, [&] { w.rebuildTo(all, {}); }).isEmpty());
    const QString error = result(w, [&] {
      w.rebuildTo(at("rebuilt-stopped"), {});
      w.stopMapping();
    });
    QVERIFY2(error.contains("Stopped"), qPrintable(error));
    QVERIFY(w.map().cloud == cloud);
    QVERIFY(!QFile::exists(at("rebuilt-stopped/GlobalMap.pcd")));
    QVERIFY(enabled(w, "run"));
  }
  void rebuildDialogSetsTheThinning() {
    Map map = driveMap();
    BagSummary bag;
    bag.points = 50000000;
    map.units = Units::Meters;
    RebuildDialog d(map, "a.mcap", bag);
    auto* usual = d.findChild<QComboBox*>("thinning");
    auto* spacing = d.findChild<QDoubleSpinBox*>("spacing");
    QCOMPARE(d.options().spacing, 0.05);
    QVERIFY(d.options().everyScan);
    usual->setCurrentIndex(0);
    QCOMPARE(d.options().spacing, 0.0);
    QVERIFY(!spacing->isEnabled());
    QVERIFY(d.findChild<QLabel*>("rebuildAbout")->text().contains("8 GB"));
    usual->setCurrentIndex(1);
    QCOMPARE(d.options().spacing, 0.01);
    spacing->setValue(0.035);
    QCOMPARE(usual->currentIndex(), usual->count() - 1);
    QCOMPARE(d.options().spacing, 0.035);
    d.findChild<QRadioButton*>("keyframesOnly")->setChecked(true);
    QVERIFY(!d.options().everyScan);
    map.units = Units::UsSurveyFeet;
    RebuildDialog feet(map, "a.mcap", bag);
    QVERIFY(std::abs(feet.options().spacing - 0.2 * 1200 / 3937) < 1e-9);
    for (auto* x : {&d, &feet}) {
      checkRebuild(x->options());
      x->show();
      QCoreApplication::processEvents();
      for (auto* label : x->findChildren<QLabel*>())  // none is cut off
        QVERIFY2(label->height() >= label->heightForWidth(label->width()), qPrintable(label->text()));
    }
  }
  void importsAllPartsOfARecording() {
    MainWindow w;
    importBox(w);  // for its settings file
    for (int part = 0; part < 2; ++part) {
      std::vector<LidarScan> scans;
      std::vector<ImuSample> imu;
      for (int i = 0; i < 10; ++i)
        scans.push_back(boxScan(100 + part + 0.1 * i, 0, 0)), imu.push_back(imuAt(100 + part + 0.1 * i));
      writeBag(at(part == 0 ? "part_0.mcap" : "part_1.mcap").toStdString(), scans, imu);
    }
    QCOMPARE(result(w, [&] { w.importBagAt(at("part_1.mcap"), at("box.yaml")); }), QString());
    const QString text = w.findChild<QLabel*>("bagInfo")->text();
    QVERIFY(text.contains("20 lidar scans") && text.contains("In 2 files"));
  }

  void setsTheVehicleBoxAndGpsInTheSettings() {
    SettingsDialog dialog(Config{}, Config{});
    auto* box = dialog.findChild<QLineEdit*>("selfBox");
    auto* gps = dialog.findChild<QCheckBox*>("gpsFactors");
    auto* topic = dialog.findChild<QLineEdit*>("gpsFixTopic");
    QVERIFY(box && gps && topic);
    for (const char* name : {"useGpsElevation", "gpsCovThreshold", "gpsSampleDistance", "gpsAntenna"})
      QVERIFY2(dialog.findChild<QWidget*>(name), name);
    box->setText("-1, 3.5, -1.2, 1.2, -1, 0.3");
    gps->setChecked(true);
    topic->setText("/gnss1/fix");
    const Config c = dialog.config();
    QCOMPARE(c.selfBox[1], 3.5);
    QVERIFY(c.gpsFactors);
    QCOMPARE(c.gpsFixTopic, std::string("/gnss1/fix"));
  }

  void headsTheColorChoiceInBritishSpelling() {
    MainWindow w;
    QStringList texts;
    for (const auto* label : w.findChildren<QLabel*>()) texts << label->text();
    QVERIFY(texts.contains("<b>Color by</b>"));
  }

  void stacksTheLandmarkButtonsInPairs() {
    MainWindow w;
    w.resize(1400, 900);
    w.show();
    QVERIFY(QTest::qWaitForWindowExposed(&w));
    const auto named = [&](const char* name) { return w.findChild<QPushButton*>(name); };
    int above = -1;
    for (const auto& [left, right] : {std::pair{"placeLandmark", "importLandmarks"},
                                      {"editLandmark", "removeLandmark"},
                                      {"checkOnly", "reset"},
                                      {"adjust", "moveWhole"}}) {
      const auto *l = named(left), *r = named(right);
      QVERIFY2(l && r, left);
      QCOMPARE(r->y(), l->y());
      QVERIFY2(l->y() > above && r->x() > l->x(), left);
      QVERIFY2(l->width() >= l->sizeHint().width() && r->width() >= r->sizeHint().width(), left);
      above = l->y();
    }
    if (const auto path = qEnvironmentVariable("LANDMARK_SHOT"); !path.isEmpty())
      named("adjust")->parentWidget()->grab().save(path);
  }

  void runUsesChangedSettings() {
    MainWindow w;
    // Before there is a recording, the settings can be read and changed, and are kept.
    QVERIFY(enabled(w, "settings_mapping"));
    Config early = w.config();
    early.surroundingkeyframeAddingDistThreshold = 2.0f;
    QCOMPARE(result(w, [&] { w.setConfig(early); }), QString());
    QCOMPARE(w.config().surroundingkeyframeAddingDistThreshold, 2.0f);
    QVERIFY(w.statusBar()->currentMessage().contains("Save"));
    importBox(w);
    QVERIFY(enabled(w, "settings_mapping"));
    Config c = w.config();
    c.surroundingkeyframeAddingDistThreshold = 1.0f;  // was 0.3
    QCOMPARE(result(w, [&] { w.setConfig(c); }), QString());
    QCOMPARE(result(w, [&] { w.runMapping(); }), QString());
    QVERIFY(w.map().trajectory.size() >= 2 && w.map().trajectory.size() <= 4);
    c.numberOfCores = 0;
    QVERIFY(result(w, [&] { w.setConfig(c); }).contains("numberOfCores"));
    c.numberOfCores = 4;
    c.imuTopic = "/other";
    QVERIFY(result(w, [&] { w.setConfig(c); }).contains("/other"));  // not in this recording
    QCOMPARE(w.config().imuTopic, std::string("/imu"));
  }

  void georeferencesAndReports() {
    MainWindow w;
    importBox(w);  // for its settings file
    QVERIFY(!enabled(w, "georeference") && !enabled(w, "report"));
    std::vector<LidarScan> scans{boxScan(100, 0, 0)};
    std::vector<ImuSample> imu{imuAt(100)};
    std::vector<GnssFix> fixes;
    for (int i = 0; i <= 100; ++i) {  // north at 1 m/s, along the true path of driftedFolder()
      const Eigen::Vector3d g = fromGrid({{330000, 4690000.0 + i, 25}}, 32619)[0];
      GnssFix f;
      f.stampNs = i * 1000000000LL, f.status = 0, f.latitude = g.x(), f.longitude = g.y(), f.altitude = g.z();
      fixes.push_back(f);
    }
    writeBag(at("gps.mcap").toStdString(), scans, imu, fixes);
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    QVERIFY(enabled(w, "report") && !enabled(w, "georeference"));
    QCOMPARE(result(w, [&] { w.importBagAt(at("gps.mcap"), at("box.yaml")); }), QString());
    QVERIFY(enabled(w, "georeference"));
    QVERIFY(result(w, [&] { w.georeferenceMap(2222, {0, 0, 0}); }).contains("US survey feet"));
    QVERIFY(!w.map().origin);
    QCOMPARE(result(w, [&] { w.georeferenceMap(0, {0, 0, 0}); }), QString());
    QCOMPARE(w.map().epsg, 32619);
    QVERIFY((w.map().trajectory[50].position + *w.map().origin - Eigen::Vector3d(330000, 4690050, 25)).norm() < 1);
    QVERIFY(w.findChild<QLabel*>("mapInfo")->text().contains("EPSG:32619"));

    QCOMPARE(result(w, [&] { w.exportMapTo(at("geo.las")); }), QString());
    QVERIFY(QFile(at("geo.las")).size() > 375);
    ReportDetails details;
    details.project = "Test <1>";
    QCOMPARE(result(w, [&] { w.exportReportTo(at("report.html"), details); }), QString());
    QFile f(at("report.html"));
    QVERIFY(f.open(QIODevice::ReadOnly));
    const QByteArray html = f.readAll();
    QVERIFY(html.contains("Test &lt;1&gt;") && html.contains("Compared with GPS") && html.contains("gps.mcap"));

    QVERIFY(pressable(w, "reset"));
    QCOMPARE(result(w, [&] { w.undo(); }), QString());
    QVERIFY(!w.map().origin && w.map().epsg == 0);
  }

  void choosesACoordinateSystem() {
    const Place boston{42.36, -71.06};
    GeoreferenceDialog d(0, Units::System, boston, {0, 0, 0.5});
    auto* list = d.findChild<QComboBox*>("system");
    auto* near = d.findChild<QCheckBox*>("near");
    auto* ok = d.findChild<QDialogButtonBox*>()->button(QDialogButtonBox::Ok);
    QCOMPARE(d.epsg(), 0);
    QVERIFY(list->currentText().contains("UTM zone 19N") && ok->isEnabled());
    QCOMPARE(d.antenna().z(), 0.5);
    QVERIFY(near->isChecked() && list->count() > 10 && list->count() < 200);
    QVERIFY(list->findData(2249) > 0 && list->findData(26986) > 0 && list->findData(25832) < 0);  // not Germany's
    list->setCurrentIndex(list->findData(2249));
    QCOMPARE(d.epsg(), 2249);
    QVERIFY(d.findChild<QLabel*>("aboutSystem")->text().startsWith("In US survey feet"));
    near->setChecked(false);
    QCOMPARE(d.epsg(), 2249);  // stays chosen
    QVERIFY(list->count() > 4900 && list->findData(25832) > 0);
    list->setEditText("nonsense");
    QVERIFY(!ok->isEnabled());
    list->setEditText("4326");  // latitude and longitude
    QVERIFY(!ok->isEnabled() && d.findChild<QLabel*>("aboutSystem")->text().contains("no eastings"));
    list->setEditText("26986");
    QVERIFY(ok->isEnabled());
    QCOMPARE(d.epsg(), 26986);
    d.findChild<UnitsBox*>("units")->setUnits(Units::UsSurveyFeet);
    QVERIFY(d.units() == Units::UsSurveyFeet);
    GeoreferenceDialog anywhere(2249, Units::Meters, {}, {0, 0, 0});  // no GPS to say where
    QVERIFY(anywhere.epsg() == 2249 && anywhere.units() == Units::Meters);
  }

  void unitsChangeWhatIsShownNotTheMap() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    addThree(w);
    QVERIFY(!enabled(w, "exportErrors"));  // not in survey coordinates yet
    auto* table = w.findChild<QTableWidget*>("landmarkTable");
    const Eigen::Vector3d known = *w.map().landmarks[1].surveyed;
    const double before = w.map().trajectory[30].position.x();
    giveFeetControl(w);
    QVERIFY(w.map().units == Units::UsSurveyFeet);
    QVERIFY(w.findChild<QLabel*>("unitSource")->text().startsWith("US survey feet, from the control points"));
    QVERIFY(std::abs(table->item(1, 4)->text().section(',', 0, 0).toDouble() - known.x() * 3937 / 1200) < 0.001);
    QVERIFY(table->horizontalHeaderItem(2)->text().contains("US ft"));
    QVERIFY(*w.map().landmarks[1].surveyed == known);
    QCOMPARE(w.map().trajectory[30].position.x(), before);
    // Kept by the steps that replace the map.
    QCOMPARE(result(w, [&] { w.adjustMap(); }), QString());
    QVERIFY(w.map().units == Units::UsSurveyFeet && w.map().landmarks[0].used);
    QVERIFY(enabled(w, "exportErrors"));
    QVERIFY(enabled(w, "exportLines"));
    QCOMPARE(result(w, [&] { w.exportControlLinesTo(at("lines.dxf")); }), QString());
    QFile lines(at("lines.dxf"));
    QVERIFY(lines.open(QIODevice::ReadOnly) && lines.readAll().contains("DIFFERENCES_BEFORE"));
    QCOMPARE(result(w, [&] { w.exportPointErrorsTo(at("errors.csv")); }), QString());
    QFile errors(at("errors.csv"));
    QVERIFY(errors.open(QIODevice::ReadOnly));
    QCOMPARE(errors.readAll().count('\n'), qsizetype(1 + pointErrors(w.map()).size()));
    QCOMPARE(result(w, [&] { w.undo(); }), QString());
    QVERIFY(w.map().units == Units::UsSurveyFeet);
    QCOMPARE(result(w, [&] { w.exportReportTo(at("ft.html"), {}); }), QString());
    QFile f(at("ft.html"));
    QVERIFY(f.open(QIODevice::ReadOnly) && f.readAll().contains("US survey feet (1 foot"));

    // A file in feet, in a system in feet.
    std::ofstream(at("feet.csv").toStdString()) << "S1,775000,2960000,10\n";
    QVERIFY(result(w, [&] { w.importLandmarksFrom(at("feet.csv"), 2222); }).contains("feet"));
    MainWindow other;
    QCOMPARE(result(other, [&] { other.openMapAt(driftedFolder()); }), QString());
    QCOMPARE(result(other, [&] { other.importLandmarksFrom(at("feet.csv"), 2249); }), QString());
    QCOMPARE(other.map().epsg, 2249);
    QVERIFY(std::abs(other.map().landmarks[0].surveyed->x() - 775000.0 * 1200 / 3937) < 1e-6);
    QVERIFY(other.findChild<QTableWidget*>("landmarkTable")->item(0, 4)->text().startsWith("775000.000"));
    QCOMPARE(result(other, [&] { other.undo(); }), QString());
    QCOMPARE(other.map().epsg, 0);
    QVERIFY(other.findChild<QLabel*>("unitSource")->text().startsWith("meters"));
  }
  void aTypedControlPointStatesItsUnit() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    QTimer::singleShot(50, &w, [] {
      auto* d = qobject_cast<QDialog*>(QApplication::activeModalWidget());
      if (!d) return;
      d->findChild<QComboBox*>()->setCurrentText("S1");
      auto* units = d->findChild<QComboBox*>("landmarkUnits");
      if (!units) return d->reject();
      units->setCurrentIndex(1);
      const auto fields = d->findChildren<QLineEdit*>();
      for (auto* f : fields)
        if (f->objectName().startsWith("surveyed")) f->setText("100");
      d->accept();
    });
    const auto entry = askLandmark(&w, w.map().landmarks, nullptr, unitOf(Units::Meters, 0), true);
    QVERIFY(entry && entry->units == Units::UsSurveyFeet);
    QVERIFY(std::abs(entry->surveyed->x() - 100 * 1200.0 / 3937) < 1e-9);

    QCOMPARE(result(w, [&] { w.addLandmark(0, entry->name, entry->surveyed, true, *entry->units); }), QString());
    QVERIFY(w.map().units == Units::UsSurveyFeet);
    QCOMPARE(result(w, [&] { w.undo(); }), QString());
    QVERIFY(unitOf(w.map().units, 0).meters == 1);
  }
  void anUntouchedBlendKeepsItsMeters() {
    NodePanel node;
    node.setUnit(unitOf(Units::UsSurveyFeet, 0));
    QCOMPARE(node.fade(), 10.0);
    PathPanel path;
    const double fade = path.fade(), over = path.smoothOver();
    path.setUnit(unitOf(Units::UsSurveyFeet, 0));
    QVERIFY(path.fade() == fade && path.smoothOver() == over);
  }
  void aSystemOrAMoveKeepsToItsUnit() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    QCOMPARE(result(w, [&] { w.nameSystem(2249); }), QString());
    QVERIFY(w.map().units == Units::UsSurveyFeet);
    QVERIFY(w.findChild<QLabel*>("unitSource")->text().startsWith("US survey feet, from the coordinate system"));
    QCOMPARE(result(w, [&] { w.moveNode(50, {1, 0, 0}); }), QString());
    const QString note = QString::fromStdString(w.trail().steps().back().reason + w.trail().steps().back().details);
    QVERIFY2(note.contains("3.2808") && note.contains("US ft") && !note.contains(" m,"), qPrintable(note));

    // Another system in the import dialog starts again from that system's unit.
    SystemDialog dialog("Surveyed coordinates", "", 32619, Units::Meters, {}, "Not stated");
    dialog.unitsFollowSystem(32619, Units::Meters);
    auto* list = dialog.findChild<QComboBox*>("system");
    list->setCurrentIndex(list->findText("2249", Qt::MatchContains));
    QCOMPARE(dialog.epsg(), 2249);
    QVERIFY(dialog.units() == Units::System);
    list->setCurrentIndex(list->findText("32619", Qt::MatchContains));
    QVERIFY(dialog.units() == Units::Meters);

    // Undo of control that changed only the unit says so.
    MainWindow other;
    QCOMPARE(result(other, [&] { other.openMapAt(driftedFolder()); }), QString());
    giveFeetControl(other);
    QCOMPARE(result(other, [&] { other.undo(); }), QString());
    QVERIFY2(other.findChild<QLabel*>("unitSource")->text().startsWith("meters"),
             qPrintable(other.findChild<QLabel*>("unitSource")->text()));
  }

  void keepsEveryErrorInTheLog() {
    const QString log = at("errors-here.csv");
    QFile::remove(log);
    qputenv("LIO_SAM_ERROR_LOG", log.toUtf8());
    MainWindow w;
    const QString folder = driftedFolder();
    QCOMPARE(result(w, [&] { w.openMapAt(folder); }), QString());
    std::ofstream(at("bad-survey.csv").toStdString()) << "A,1\n";
    const QString first = result(w, [&] { w.importLandmarksFrom(at("bad-survey.csv")); });
    QVERIFY(!first.isEmpty());
    const QString second = result(w, [&] { w.openMapAt(at("no-such-map")); });  // in the background
    QVERIFY(!second.isEmpty());
    qputenv("LIO_SAM_ERROR_LOG", at("errors.csv").toUtf8());
    const auto all = readErrorLog(log.toStdString());
    QCOMPARE(int(all.size()), 2);
    const QString here = QFileInfo(at("x")).absolutePath() + "/";  // the log keeps file names, not folders
    QCOMPARE(QString::fromStdString(all[0].message), QString(first).remove(here));
    QCOMPARE(QString::fromStdString(all[0].where), QString("viewer"));
    QCOMPARE(QString::fromStdString(all[0].about), QFileInfo(folder).fileName());
    QCOMPARE(QString::fromStdString(all[1].message), QString(second).remove(here));
    QCOMPARE(QString::fromStdString(all[1].where), QString("viewer: Opening no-such-map"));  // names, not paths
    QCOMPARE(QString::fromStdString(all[1].about), QString("no-such-map"));  // what was being read, not what was open

    // Help, Error log: newest first, and exported.
    qputenv("LIO_SAM_ERROR_LOG", log.toUtf8());
    QString firstRow;
    QTimer::singleShot(0, this, [&] {
      auto* dialog = w.findChild<QDialog*>("errorLogDialog");
      if (!dialog) return;
      auto* table = dialog->findChild<QTableWidget*>("errorLogTable");
      if (table && table->rowCount() == 2) firstRow = table->item(0, 3)->text();
      dialog->close();
    });
    w.findChild<QAction*>("errorLog")->trigger();
    QTRY_COMPARE(firstRow, QString(second).remove(here));
    QCOMPARE(result(w, [&] { w.exportErrorLogTo(at("errors.html")); }), QString());
    QFile html(at("errors.html"));
    QVERIFY(html.open(QIODevice::ReadOnly) && html.readAll().contains("Error log"));
    qputenv("LIO_SAM_ERROR_LOG", at("errors.csv").toUtf8());
  }

  void settingsMenuOpensEachPage() {
    MainWindow w;
    const char* others[] = {"mapping", "loop", "lidar", "imu", "gps", "limits"};
    for (const char* page : others) QVERIFY(enabled(w, (std::string("settings_") + page).c_str()));  // also without a rosbag
    QVERIFY(enabled(w, "settings_units"));
    // Units says what the map is in, and needs no rosbag.
    QString said;
    const auto read = [&] {
      auto* box = qobject_cast<QMessageBox*>(QApplication::activeModalWidget());
      if (box) said = box->text(), box->accept();
    };
    QTimer::singleShot(0, this, read);
    w.findChild<QAction*>("settings_units")->trigger();
    QTRY_VERIFY2(said.contains("meters, as the recording is"), qPrintable(said));
    QString page;
    const auto look = [&] {
      auto* dialog = qobject_cast<QDialog*>(QApplication::activeModalWidget());
      if (!dialog) return;
      auto* tabs = dialog->findChild<QTabWidget*>();
      page = tabs->tabText(tabs->currentIndex());
      dialog->reject();
    };
    QTimer::singleShot(0, this, look);
    w.findChild<QAction*>("settings_imu")->trigger();  // before a recording is imported
    QTRY_COMPARE(page, QString("IMU"));
    importBox(w);
    QTimer::singleShot(0, this, look);
    w.findChild<QAction*>("settings_gps")->trigger();
    QTRY_COMPARE(page, QString("GPS"));
  }

  void settingsReadInFeet() {
    const double foot = kUsSurveyFoot;
    Config c;
    c.mappingSurfLeafSize = 0.4f;
    c.gpsCovThreshold = 2;
    SettingsDialog d(c, c, nullptr, {}, unitOf(Units::UsSurveyFeet, 0));
    for (const auto* label : d.findChildren<QLabel*>())
      QVERIFY2(!label->text().contains("(m)") && !label->text().contains("(m²)"), qPrintable(label->text()));
    for (const auto* field : d.findChildren<QWidget*>())
      QVERIFY2(!field->toolTip().contains(" meters") && !field->toolTip().contains('{'), qPrintable(field->toolTip()));
    auto* spacing = d.findChild<QLineEdit*>("mappingSurfLeafSize");
    QVERIFY2(spacing->text().startsWith("1.312"), qPrintable(spacing->text()));
    QVERIFY(d.findChild<QLineEdit*>("gpsCovThreshold")->text().startsWith("21.52"));  // square feet
    // What is not typed in stays exactly as it was.
    const Config same = d.config();
    QCOMPARE(same.mappingSurfLeafSize, c.mappingSurfLeafSize);
    QCOMPARE(same.lidarMaxRange, c.lidarMaxRange);
    QCOMPARE(same.extrinsicTrans.z(), c.extrinsicTrans.z());
    QCOMPARE(same.selfBox[1], c.selfBox[1]);
    spacing->setText("1");
    QVERIFY(std::abs(d.config().mappingSurfLeafSize - float(foot)) < 1e-7);
    d.findChild<QLineEdit*>("extrinsicTrans")->setText("1, 2, 3");
    QVERIFY(std::abs(d.config().extrinsicTrans.z() - 3 * foot) < 1e-7);
    // A preset means the same in either unit, and is still named.
    SettingsDialog meters(c, c);
    for (auto* form : {&meters, &d}) {
      auto* preset = form->findChild<QComboBox*>("preset");
      preset->setCurrentIndex(1);
      emit preset->activated(1);
      QCOMPARE(preset->currentIndex(), 1);
    }
    QVERIFY(std::abs(d.config().mappingSurfLeafSize - meters.config().mappingSurfLeafSize) < 1e-6);
    QVERIFY(std::abs(d.config().lidarMaxRange - meters.config().lidarMaxRange) < 1e-3);
  }

  // Everything written on `root` and its children that still speaks of meters.
  static QStringList sayingMeters(const QWidget* root) {
    const QRegularExpression meters("\\(m\\)|\\(m²\\)|\\bmeters\\b|^ m$|\\d m\\b");
    QStringList texts, found;
    for (const auto* w : root->findChildren<QWidget*>()) {
      texts << w->toolTip();
      if (const auto* l = qobject_cast<const QLabel*>(w)) texts << l->text();
      if (const auto* b = qobject_cast<const QAbstractButton*>(w)) texts << b->text();
      if (const auto* d = qobject_cast<const QDoubleSpinBox*>(w)) texts << d->suffix();
      if (const auto* t = qobject_cast<const QTableWidget*>(w))
        for (int c = 0; c < t->columnCount(); ++c)
          if (t->horizontalHeaderItem(c)) texts << t->horizontalHeaderItem(c)->text();
    }
    for (const auto* a : root->findChildren<QAction*>()) texts << a->text() << a->toolTip();
    for (const auto& text : texts)
      if (text.contains(meters)) found << text;
    return found;
  }

  void aFeetMapSaysNoMeters() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    addThree(w);
    auto* shift = w.findChild<QDoubleSpinBox*>("shiftX");
    auto* blend = w.findChild<QDoubleSpinBox*>("fade");
    QCOMPARE(blend->value(), 10.0);
    giveFeetControl(w);
    QVERIFY2(sayingMeters(&w).isEmpty(), qPrintable(sayingMeters(&w).join(" | ")));
    // The same lengths, now in feet.
    QVERIFY(std::abs(blend->value() - 10 / kUsSurveyFoot) < 0.05);
    shift->setValue(1);
    GeoreferenceDialog place(0, Units::UsSurveyFeet, {}, {0, 0, 1});
    QVERIFY2(sayingMeters(&place).isEmpty(), qPrintable(sayingMeters(&place).join(" | ")));
    QVERIFY(std::abs(place.antenna().z() - 1) < 1e-3);
    ReferenceSettings last;
    last.lever = {0, 0, 1};
    Track track;
    track.points.resize(2);
    ReferenceDialog reference("t", track, w.map(), last);
    QVERIFY2(sayingMeters(&reference).isEmpty(), qPrintable(sayingMeters(&reference).join(" | ")));
    QVERIFY(std::abs(reference.settings().lever.z() - 1) < 1e-3);
    CorrectDialog correct(Track{}, nullptr, true, unitOf(Units::UsSurveyFeet, 0));
    QVERIFY2(sayingMeters(&correct).isEmpty(), qPrintable(sayingMeters(&correct).join(" | ")));
    // Back in meters when the control is undone.
    QCOMPARE(result(w, [&] { w.undo(); }), QString());
    QVERIFY(std::abs(blend->value() - 10) < 0.05);
  }

  void aRosbagMapIsInMeters() {
    MainWindow w;
    importBox(w);
    QVERIFY(!w.findChild<UnitsBox*>());
    QVERIFY(w.findChild<QLabel*>("unitSource")->text().startsWith("meters"));
    Config c = w.config();
    c.units = Units::UsSurveyFeet;
    w.setConfig(c);
    QVERIFY(unitOf(w.map().units, w.map().epsg).meters == 1);
    QVERIFY2(w.statusBar()->currentMessage().contains("rosbag map is in meters"), qPrintable(w.statusBar()->currentMessage()));
  }

  void removingAllControlGoesBackAndUndoRestores() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    const auto feet = [&] { return unitOf(w.map().units, w.map().epsg).meters != 1; };
    giveFeetControl(w);
    QVERIFY(feet() && w.map().landmarks.size() == 1);
    QCOMPARE(result(w, [&] { w.removeLandmark(0); }), QString());
    QVERIFY(!feet());
    QCOMPARE(result(w, [&] { w.undo(); }), QString());
    QVERIFY(feet() && w.map().landmarks.size() == 1);
    QCOMPARE(result(w, [&] { w.undo(); }), QString());
    QVERIFY(!feet() && w.map().landmarks.empty());
  }

  void checkPointsAndAdjustingAgain() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    addThree(w);
    QCOMPARE(result(w, [&] { w.addLandmark(25, "bad", Eigen::Vector3d(25, 3, 0)); }), QString());  // 2 m wrong
    QCOMPARE(result(w, [&] { w.adjustMap(); }), QString());
    QVERIFY(w.map().trajectory[25].position.y() > 1);
    auto* table = w.findChild<QTableWidget*>("landmarkTable");
    table->selectRow(3);
    auto* check = w.findChild<QPushButton*>("checkOnly");
    QVERIFY(check->isEnabled() && !check->isChecked());
    QCOMPARE(result(w, [&] { QTimer::singleShot(0, check, &QPushButton::click); }), QString());
    QVERIFY(w.map().landmarks[3].check);
    QCOMPARE(table->item(3, 3)->text(), QString("check"));
    QVERIFY(check->isChecked() && check->isEnabled());  // still selected
    QCOMPARE(result(w, [&] { w.adjustMap(); }), QString());
    QVERIFY(std::abs(w.map().trajectory[25].position.y()) < 0.2);
    QVERIFY(std::abs(table->item(3, 2)->text().toDouble() - 2) < 0.2);  // its error now shows
    w.nameSystem(32619);
    QCOMPARE(result(w, [&] { w.adjustMap(); }), QString());
    QCOMPARE(w.map().epsg, 32619);  // remembered
  }

  void ticksSayWhatAPointCorrects() {
    MainWindow w;
    w.resize(1600, 900);
    w.show();
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    addThree(w);
    QCOMPARE(result(w, [&] { w.addLandmark(25, "odd", Eigen::Vector3d(25, 1, 4)); }), QString());  // 4 m too high
    QCOMPARE(result(w, [&] { w.addLandmark(75, "flat", Eigen::Vector3d(75, 1, 0), false); }), QString());
    QCOMPARE(result(w, [&] { w.addLandmark(80, "loose", {}); }), QString());
    auto* table = w.findChild<QTableWidget*>("landmarkTable");
    QCOMPARE(table->horizontalHeaderItem(5)->text() + table->horizontalHeaderItem(6)->text(), QString("HV"));
    const auto ticks = [&](int row) {
      QString out;
      for (int c : {5, 6})
        out += !table->item(row, c)->data(Qt::CheckStateRole).isValid() ? '-'
               : table->item(row, c)->checkState() == Qt::Checked       ? 'x'
                                                                        : 'o';
      return out;
    };
    const auto click = [&](int row, int column) {
      table->scrollToItem(table->item(row, column));
      QStyleOptionViewItem o;
      o.initFrom(table);
      o.rect = table->visualItemRect(table->item(row, column));
      o.features = QStyleOptionViewItem::HasCheckIndicator;
      const QPoint box = table->style()->subElementRect(QStyle::SE_ItemViewItemCheckIndicator, &o, table).center();
      return result(w, [&] { QTest::mouseClick(table->viewport(), Qt::LeftButton, {}, box); });
    };
    for (int c : {5, 6}) QVERIFY(table->columnViewportPosition(c) + table->columnWidth(c) <= table->viewport()->width());
    QCOMPARE(ticks(3) + ticks(4) + ticks(5), QString("xxx---"));
    QCOMPARE(result(w, [&] { w.adjustMap(); }), QString());
    QVERIFY(w.map().trajectory[25].position.z() > 1);
    QCOMPARE(click(3, 6), QString());  // horizontal only
    QCOMPARE(ticks(3), QString("xo"));
    QVERIFY(correctsHorizontal(w.map().landmarks[3]) && !correctsHeight(w.map().landmarks[3]));
    QCOMPARE(table->item(3, 3)->text(), QString("control"));
    QCOMPARE(result(w, [&] { w.adjustMap(); }), QString());
    QVERIFY(std::abs(w.map().trajectory[25].position.z()) < 0.2);
    QVERIFY(table->item(3, 0) && table->item(3, 2)->toolTip().contains("not counted"));
    QVERIFY(table->item(3, 2)->text().section(' ', -1).toDouble() < 0.1);
    QCOMPARE(click(3, 5), QString());  // neither
    QCOMPARE(ticks(3), QString("oo"));
    QVERIFY(w.map().landmarks[3].check);
    QCOMPARE(table->item(3, 3)->text(), QString("check"));
    QCOMPARE(click(3, 6), QString());  // height only
    QVERIFY(!correctsHorizontal(w.map().landmarks[3]) && correctsHeight(w.map().landmarks[3]));
    QCOMPARE(result(w, [&] { w.undo(); }), QString());
    QCOMPARE(ticks(3), QString("oo"));
    QCOMPARE(result(w, [&] { w.setCorrections(3, true, false); }), QString());
    QCOMPARE(result(w, [&] { w.saveMapTo(at("ticks")); }), QString());
    MainWindow other;
    QCOMPARE(result(other, [&] { other.openMapAt(at("ticks")); }), QString());
    QCOMPARE(QString(useOf(other.map().landmarks[3])), QString("horizontal"));
    // Without its height, a point that corrected only that has nothing left to correct.
    QCOMPARE(result(w, [&] { w.setCorrections(3, false, true); }), QString());
    QCOMPARE(result(w, [&] { w.setSurveyed(3, Eigen::Vector3d(25, 1, 0), false); }), QString());
    QVERIFY(w.map().landmarks[3].check);
    if (qEnvironmentVariableIsSet("LANDMARK_PICTURE")) w.grab().save(qEnvironmentVariable("LANDMARK_PICTURE"));
  }

  void runningAgainKeepsLandmarks() {
    MainWindow w;
    importBox(w);
    QCOMPARE(result(w, [&] { w.runMapping(); }), QString());
    QCOMPARE(result(w, [&] { w.addLandmark(5, "corner", Eigen::Vector3d(1, 2, 3)); }), QString());
    const Eigen::Vector3d before = positionOf(w.map(), w.map().landmarks[0].seen[0]);
    Config c = w.config();
    c.surroundingkeyframeAddingDistThreshold = 0.5f;  // was 0.3
    QCOMPARE(result(w, [&] { w.setConfig(c); }), QString());
    QCOMPARE(result(w, [&] { w.runMapping(); }), QString());
    QCOMPARE(int(w.map().landmarks.size()), 1);
    QVERIFY(w.map().landmarks[0].surveyed && w.map().landmarks[0].seen.size() == 1);
    QVERIFY((positionOf(w.map(), w.map().landmarks[0].seen[0]) - before).norm() < 0.1);
  }

  void savesMySensorAndTheSettingsLastUsed() {
    QDir(at("my-sensors")).removeRecursively();
    QFile::remove(at("last-settings.yaml"));
    Config rig = presetConfig("velodyne/vlp16");
    rig.extrinsicRot << -1, 0, 0, 0, 1, 0, 0, 0, -1;
    rig.extrinsicRPY << 0, 1, 0, -1, 0, 0, 0, 0, 1;

    // Settings, Save as sensor model: among the models from then on.
    SettingsDialog d(rig, rig);
    QVERIFY(d.findChild<QPushButton*>("saveAsSensor"));
    QVERIFY(d.saveAsSensor("Test rig").contains("Test rig"));
    MainWindow w;
    QVERIFY(w.importChoices().contains("Test rig (yours)"));
    QVERIFY(!w.importChoices().first().startsWith("Settings I last used"));  // none yet

    // OK in Settings remembers them; importing offers them first.
    importBox(w);
    QCOMPARE(result(w, [&] { w.importBagFrom(at("box.mcap"), "velodyne/vlp16"); }), QString());
    Config changed = w.config();
    changed.extrinsicRot = rig.extrinsicRot, changed.extrinsicRPY = rig.extrinsicRPY;
    QCOMPARE(result(w, [&] { w.setConfig(changed); }), QString());
    MainWindow again;
    const QString first = again.importChoices().first();
    QVERIFY2(first.startsWith("Settings I last used") && first.contains("x back"), qPrintable(first));
    QCOMPARE(result(again, [&] { again.importBagChoosing(at("box.mcap"), first); }), QString());
    QCOMPARE(again.config().extrinsicRPY, rig.extrinsicRPY);
    QCOMPARE(again.config().imuTopic, std::string("/imu"));
    // And my own model imports too.
    QCOMPARE(result(again, [&] { again.importBagChoosing(at("box.mcap"), "Test rig (yours)"); }), QString());
    QCOMPARE(again.config().extrinsicRot, rig.extrinsicRot);
  }

  void importsWithASensorModel() {
    MainWindow w;
    importBox(w);  // makes the recording
    QCOMPARE(result(w, [&] { w.importBagFrom(at("box.mcap"), "velodyne/vlp16"); }), QString());
    QCOMPARE(w.config().N_SCAN, 16);
    QCOMPARE(w.config().imuTopic, std::string("/imu"));  // the recording's, not the model's
    Config c = w.config();
    c.sensor = SensorType::Livox;
    QVERIFY(result(w, [&] { w.setConfig(c); }).contains("Livox"));  // checked against the recording at once
    QVERIFY(w.config().sensor == SensorType::Velodyne);
    QVERIFY(result(w, [&] { w.importBagFrom(at("box.mcap"), "riegl"); }).contains("RIEGL"));

    SettingsDialog d(presetConfig("livox/mid360"), c);
    QCOMPARE(d.findChild<QComboBox*>("sensor")->currentText(), QString("Livox"));
    QVERIFY(!d.findChild<QCheckBox*>("imuHasOrientation")->isChecked() &&
            d.findChild<QCheckBox*>("imuAccelerationInG")->isChecked());
    d.findChild<QComboBox*>("sensor")->setCurrentText("Ouster");
    d.findChild<QCheckBox*>("imuAccelerationInG")->setChecked(false);
    QVERIFY(d.config().sensor == SensorType::Ouster && !d.config().imuAccelerationInG);
  }

  void showsRecordingTimeToTheNanosecond() {
    std::vector<TrajectoryPoint> path;
    for (int i = 0; i < 3; ++i)
      path.push_back({1573567236.701553 + i, {double(i), 0, 0}, {0, 0, 0}, 1573567236701553001 + i * 1000000000LL});
    saveMap(makeMap(path, {{0, 1, 0}}, {{0, -1, 0}}), at("timed").toStdString());
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(at("timed")); }), QString());
    const auto* time = w.findChild<QLabel*>("time");
    QCOMPARE(time->text(), QString("Time 1573567236.701553001 s  =  1573567236701553001 ns"));
    w.selectStretch(1, 2);
    QVERIFY(w.findChild<QLabel*>("pathInfo")->text().contains("to 1573567238701553001 ns"));
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());  // like a map from an older version
    QVERIFY(time->text().contains("≈"));
    importBox(w);
    QCOMPARE(result(w, [&] { w.runMapping(); }), QString());
    QVERIFY(w.map().trajectory.front().timeNs >= 100000000000);
    QVERIFY(!time->text().contains("≈"));
  }

  void runBuildsAMapThatCanBeSaved() {
    MainWindow w;
    importBox(w);
    QVERIFY(enabled(w, "run"));
    QSignalSpy progress(&w, &MainWindow::progressed);
    QCOMPARE(result(w, [&] { w.findChild<QAction*>("run")->trigger(); }), QString());
    QVERIFY(!progress.isEmpty());
    QCOMPARE(progress.last()[0].toInt(), kScans);
    QCOMPARE(progress.last()[1].toInt(), kScans);
    QVERIFY(w.map().trajectory.size() >= 5);
    const double moved = (w.map().trajectory.back().position - w.map().trajectory.front().position).norm();
    const double seconds = w.map().trajectory.back().time - w.map().trajectory.front().time;
    QVERIFY(std::abs(moved - 0.25 * seconds) < 0.1);
    QVERIFY(w.scene().pointCount(Layer::Map) > 1000);
    QVERIFY(pressable(w, "placeLandmark"));
    // Save asks where a new map goes, and proposes a folder beside the recording.
    QVERIFY(enabled(w, "saveMap"));
    QTimer::singleShot(0, &w, [&w] {
      auto* dialog = w.findChild<QFileDialog*>("saveMapDialog");
      QVERIFY(dialog);
      QTimer::singleShot(0, dialog,
                         [dialog] { dialog->findChild<QDialogButtonBox*>()->button(QDialogButtonBox::Save)->click(); });
    });
    QCOMPARE(result(w, [&] { w.findChild<QAction*>("saveMap")->trigger(); }), QString());
    QVERIFY(!enabled(w, "saveMap"));
    QCOMPARE(openMap(at("box-map").toStdString()).sizes.size(), w.map().sizes.size());
    QCOMPARE(result(w, [&] { w.saveMapTo(at("run_out")); }), QString());
    QCOMPARE(openMap(at("run_out").toStdString()).sizes.size(), w.map().sizes.size());
  }

  void stoppingKeepsTheMapSoFar() {
    MainWindow w;
    importBox(w);
    QSignalSpy progress(&w, &MainWindow::progressed);
    QCOMPARE(result(w,
                    [&] {
                      w.runMapping();
                      QVERIFY(!enabled(w, "import"));
                      QVERIFY(enabled(w, "run"));  // it now reads Stop
                      QCOMPARE(w.findChild<QAction*>("run")->text(), QString("Stop"));
                      QTRY_VERIFY(!progress.isEmpty() && progress.last()[0].toInt() > 5);
                      QVERIFY(w.scene().pointCount(Layer::Map) > 0);  // the map grows on screen
                      QVERIFY(box(w, "layerMap")->isEnabled() && !box(w, "layerGps")->isEnabled());
                      w.findChild<QAction*>("run")->trigger();
                    }),
             QString());
    QCOMPARE(w.findChild<QAction*>("run")->text(), QString("Run"));
    QVERIFY(progress.last()[0].toInt() < kScans);
    QVERIFY(!w.map().trajectory.empty());
    QVERIFY(w.map().trajectory.back().time < 100 + 0.1 * (kScans - 1));
    QVERIFY(enabled(w, "import"));
  }

  void mappingHidesTheOldReference() {
    MainWindow w;
    importBox(w);
    QCOMPARE(result(w, [&] { w.openMapAt(driveFolder()); }), QString());
    QCOMPARE(result(w, [&] { w.importReferenceFrom(driveReference()); }), QString());
    QVERIFY(w.scene().pointCount(Layer::Reference) > 0);
    QVERIFY(menuLine(w, {"Tools", "Remove reference"})->isEnabled());
    int left = -1;  // when the new map first shows
    connect(&w, &MainWindow::progressed, &w, [&] {
      if (left < 0 && w.scene().pointCount(Layer::Path) != 301) left = w.scene().pointCount(Layer::Reference);
    });
    QCOMPARE(result(w, [&] { w.runMapping(); }), QString());
    QCOMPARE(left, 0);
  }

  void failedRunKeepsTheOpenMap() {
    MainWindow w;
    importBox(w);
    QCOMPARE(result(w, [&] { w.openMapAt(dir_.path()); }), QString());
    QVERIFY(QFile::rename(at("box.mcap"), at("moved.mcap")));
    const QString error = result(w, [&] { w.runMapping(); });
    QVERIFY(QFile::rename(at("moved.mcap"), at("box.mcap")));
    QVERIFY(error.contains("box.mcap"));
    QCOMPARE(w.scene().pointCount(Layer::Map), 5);
    QCOMPARE(w.scene().pointCount(Layer::Path), 2);
  }

  void closingWhileMappingStopsIt() {
    {
      MainWindow w;
      importBox(w);
      w.runMapping();
    }
    QElapsedTimer t;
    t.start();
    QVERIFY(QThreadPool::globalInstance()->waitForDone(5000));
    QVERIFY(t.elapsed() < 500);
  }

  void closingWhileLoadingIsSafe() {
    MainWindow w;
    w.openMapAt(dir_.path());
  }

 private:
  // The drive of tests/drive.hpp that drifts 0.5 m per 100 m, as a map folder, and its true path as a file.
  QString driveFolder(bool placed = true) {
    const QString folder = at(placed ? "drive" : "drive-unplaced");
    if (!QFile::exists(folder)) saveMap(driveMap(0.5, placed), folder.toStdString());
    return folder;
  }
  QString driveReference(const char* name = "truth.sbet") {
    Track t = driveTrack(0.1);
    for (auto& p : t.points) p.sigma = Eigen::Vector3d::Constant(0.02);
    writeTrack(t, at(name).toStdString());
    return at(name);
  }

 private slots:
  void comparesWithAReferenceAndCorrectsThePath() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(driveFolder()); }), QString());
    QVERIFY(!pressable(w, "correctPath"));
    QCOMPARE(w.scene().pointCount(Layer::Reference), 0);
    QCOMPARE(result(w, [&] { w.importReferenceFrom(driveReference()); }), QString());
    QVERIFY(w.comparison());
    QVERIFY(w.scene().pointCount(Layer::Reference) > 2900);
    const double before = w.comparison()->horizontal.largest;
    QVERIFY2(before > 5, qPrintable(QString::number(before)));
    QVERIFY(w.findChild<QLabel*>("referenceInfo")->text().startsWith("truth.sbet"));
    QCOMPARE(w.findChild<QComboBox*>("graphOf")->currentText(), QString("Off the reference"));
    QVERIFY(pressable(w, "correctPath"));
    QCOMPARE(result(w, [&] { w.correctPath(0); }), QString());
    QVERIFY(w.comparison()->horizontal.largest < 0.05);
    QCOMPARE(w.map().accuracy.size(), w.map().trajectory.size());
    QCOMPARE(result(w, [&] { w.undo(); }), QString());
    QCOMPARE(w.comparison()->horizontal.largest, before);
    w.clearReference();
    QVERIFY(!w.comparison());
    QCOMPARE(w.scene().pointCount(Layer::Reference), 0);
    QVERIFY(!pressable(w, "correctPath"));
  }
  void findsTheTimeOffsetOfAReference() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(driveFolder()); }), QString());
    ReferenceSettings s;
    s.findOffset = true;
    s.file.clock = Clock::UtcWeek;  // wrong by the 18 leap seconds
    QCOMPARE(result(w, [&] { w.importReferenceFrom(driveReference(), s); }), QString());
    QVERIFY(w.statusBar()->currentMessage().contains("Time offset found: -1"));
    QVERIFY(std::abs(w.comparison()->along.median) < 1);
    s = {};
    s.timeOffset = 5000;
    QVERIFY(result(w, [&] { w.importReferenceFrom(driveReference(), s); }).contains("not from the same time"));
    QVERIFY(w.comparison());  // the one before stays
  }
  void placesAMapWithAReference() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(driveFolder(false)); }), QString());
    QCOMPARE(result(w, [&] { w.importReferenceFrom(driveReference()); }), QString());
    QVERIFY(w.comparison()->fitted);
    QCOMPARE(result(w, [&] { w.correctPath(0); }), QString());
    QCOMPARE(w.map().epsg, kDriveSystem);
    QVERIFY(!w.comparison()->fitted);
    QVERIFY(w.comparison()->horizontal.largest < 0.05);
  }
  void typingACoordinateMovesThePosition() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(driveFolder()); }), QString());
    auto* model = w.findChild<QTableView*>("positions")->model();
    QCOMPARE(model->rowCount(), 301);
    const auto cell = model->index(100, 4);  // the height
    const double height = model->data(cell).toString().toDouble();
    QVERIFY(model->flags(cell) & Qt::ItemIsEditable);
    QVERIFY(!(model->flags(model->index(100, 1)) & Qt::ItemIsEditable));
    QCOMPARE(result(w, [&] { model->setData(cell, QString::number(height + 2, 'f', 3), Qt::EditRole); }), QString());
    QVERIFY(std::abs(w.map().trajectory[100].position.z() + kDriveOrigin.z() - height - 2) < 1e-3);
    QVERIFY(std::abs(model->data(model->index(100, 4)).toString().toDouble() - height - 2) < 1e-3);
    QVERIFY(enabled(w, "undo"));
  }
  void typedNumbersAreReadAsMeant() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(driveFolder()); }), QString());
    auto* model = w.findChild<QTableView*>("positions")->model();
    const auto cell = model->index(100, 3);  // the northing: 5,335,...
    const auto northing = [&] { return w.map().trajectory[100].position.y() + kDriveOrigin.y(); };
    for (const char* bad : {"nan", "inf", "-inf", "1e999", "north", ""}) QVERIFY2(!model->setData(cell, bad, Qt::EditRole), bad);
    const int whole = int(northing());
    const QString digits = QString::number(whole + 2);
    QCOMPARE(result(w, [&] { model->setData(cell, digits + ",250", Qt::EditRole); }), QString());
    QVERIFY(std::abs(northing() - whole - 2.25) < 1e-3);
    const QString grouped = digits.left(1) + "," + digits.mid(1, 3) + "," + digits.mid(4);
    QCOMPARE(result(w, [&] { model->setData(cell, grouped, Qt::EditRole); }), QString());
    QVERIFY(std::abs(northing() - whole - 2) < 1e-3);
    // One comma with three digits behind it could be either; the closer one is meant.
    const auto east = model->index(100, 2);
    const int easting = int(w.map().trajectory[100].position.x() + kDriveOrigin.x()) + 1;
    const QString six = QString::number(easting);
    QCOMPARE(result(w, [&] { model->setData(east, six.left(3) + "," + six.mid(3), Qt::EditRole); }), QString());
    QVERIFY(std::abs(w.map().trajectory[100].position.x() + kDriveOrigin.x() - easting) < 1e-3);
  }
  void gpsReferenceFollowsTheAntenna() {
    MainWindow w;
    importBox(w);  // for its settings file
    std::vector<LidarScan> scans{boxScan(100, 0, 0)};
    std::vector<ImuSample> imu{imuAt(100)};
    std::vector<GnssFix> fixes;
    for (int i = 0; i <= 100; ++i) {
      const Eigen::Vector3d g = fromGrid({{330000, 4690000.0 + i, 25}}, 32619)[0];
      GnssFix f;
      f.stampNs = i * 1000000000LL, f.status = 0, f.latitude = g.x(), f.longitude = g.y(), f.altitude = g.z();
      fixes.push_back(f);
    }
    writeBag(at("antenna.mcap").toStdString(), scans, imu, fixes);
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    QCOMPARE(result(w, [&] { w.importBagAt(at("antenna.mcap"), at("box.yaml")); }), QString());
    QCOMPARE(result(w, [&] { w.useGpsAsReference(); }), QString());
    QCOMPARE(result(w, [&] { w.georeferenceMap(0, {0.5, 0, 1.5}); }), QString());
    QVERIFY(w.comparison() && !w.comparison()->fitted);
    QVERIFY2(w.comparison()->height.rmse < 0.05, qPrintable(QString::number(w.comparison()->height.rmse)));
  }
  void referenceStaysWholeForOtherMaps() {
    std::vector<TrajectoryPoint> path;
    for (int i = 0; i <= 100; ++i) path.push_back(driveAt(i));
    Map start = makeMap(path, {{0, 2, 0}}, {{1, 0, 0}, {0, 0, 1}});
    start.origin = kDriveOrigin, start.epsg = kDriveSystem;
    saveMap(start, at("start").toStdString());
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(at("start")); }), QString());
    QCOMPARE(result(w, [&] { w.importReferenceFrom(driveReference()); }), QString());
    QCOMPARE(int(w.comparison()->at.size()), 101);
    QCOMPARE(result(w, [&] { w.openMapAt(driveFolder()); }), QString());
    QCOMPARE(int(w.comparison()->at.size()), 301);
  }
  void positionsTableWithTheMouse() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(driveFolder()); }), QString());
    auto* table = w.findChild<QTableView*>("positions");
    w.findChild<QTabWidget*>("trajectoryTabs")->setCurrentWidget(table);
    w.resize(900, 700);
    w.show();
    QVERIFY(QTest::qWaitForWindowExposed(&w));
    auto* across = table->horizontalScrollBar();
    QVERIFY(across->maximum() > 0);
    across->setValue(across->maximum());
    const auto place = [&](int row) { return table->visualRect(table->model()->index(row, 10)).center(); };
    QTest::mouseClick(table->viewport(), Qt::LeftButton, {}, place(1));
    QCOMPARE(across->value(), across->maximum());
    // Dragging over rows chooses them, as in the graph.
    const auto drag = [&](QEvent::Type type, int row, Qt::MouseButton button, Qt::MouseButtons buttons) {
      const QPoint p = place(row);
      QMouseEvent e(type, QPointF(p), QPointF(table->viewport()->mapToGlobal(p)), button, buttons, Qt::NoModifier);
      QCoreApplication::sendEvent(table->viewport(), &e);
    };
    drag(QEvent::MouseButtonPress, 1, Qt::LeftButton, Qt::LeftButton);
    drag(QEvent::MouseMove, 2, Qt::NoButton, Qt::LeftButton);
    drag(QEvent::MouseMove, 3, Qt::NoButton, Qt::LeftButton);
    drag(QEvent::MouseButtonRelease, 3, Qt::LeftButton, Qt::NoButton);
    QCoreApplication::processEvents();
    QVERIFY(w.selection());
    QCOMPARE(int(w.selection()->first()), 1);
    QCOMPARE(int(w.selection()->last()), 3);
  }
  static QString text(RecordDialog& d, const char* name) { return d.findChild<QLabel*>(name)->text(); }
  static QPushButton* key(RecordDialog& d, const char* name) { return d.findChild<QPushButton*>(name); }
  // Presses this button of the next question, and keeps what was asked.
  static void answerNext(QMessageBox::StandardButton with, QString* asked) {
    auto* t = new QTimer;
    QObject::connect(t, &QTimer::timeout, t, [=] {
      auto* box = qobject_cast<QMessageBox*>(QApplication::activeModalWidget());
      if (!box) return;
      t->deleteLater();
      *asked = box->text();
      box->button(with)->click();
    });
    t->start(20);
  }

  void recordsFromAScanner() {
    FakeOuster scanner;
    RecordDialog d(dir_.path(), nullptr, false);
    QVERIFY(!key(d, "startRecording")->isEnabled());
    d.connectTo(scanner.address());
    QTRY_VERIFY(text(d, "scannerInfo").contains("Connected"));
    QVERIFY(text(d, "scannerInfo").contains("991900000000"));
    const QString file = at("scanner.mcap");
    d.findChild<QLineEdit*>("recordingFile")->setText(file);
    key(d, "startRecording")->click();
    QTRY_VERIFY(text(d, "recordingStatus").contains("scans"));
    QCOMPARE(key(d, "startRecording")->text(), QString("Stop recording"));
    QVERIFY(!key(d, "openRecording")->isEnabled() && !key(d, "connectScanner")->isEnabled());
    QTest::qWait(500);
    key(d, "startRecording")->click();
    QTRY_VERIFY(text(d, "recordingStatus").startsWith("Recorded"));
    QVERIFY(scanner.commands.isEmpty());  // nothing was changed in it
    QVERIFY(key(d, "openRecording")->isEnabled());
    QCOMPARE(d.file(), file);
    Config c;
    findTopics(file.toStdString(), c);
    QVERIFY(summarizeBag(file.toStdString(), c).scans > 3);
    // Another recording never replaces the first.
    d.findChild<QLineEdit*>("recordingFile")->setText(file);
    key(d, "startRecording")->click();
    QVERIFY(text(d, "recordingStatus").contains("exists already"));
    QVERIFY(QFile::exists(file));
  }

  void opensWhatItRecorded() {
    FakeOuster scanner(64);
    RecordDialog d(dir_.path(), nullptr, false);
    d.connectTo(scanner.address());
    QTRY_VERIFY(text(d, "scannerInfo").contains("64 channels"));
    QCOMPARE(d.model(), QString("ouster/os64"));  // the usual settings, though there are others
    auto* settings = d.findChild<QComboBox*>("recordingSettings");
    QCOMPARE(settings->count(), 2);
    settings->setCurrentIndex(settings->findData("ouster/os64-indoor"));
    d.findChild<QLineEdit*>("recordingFile")->setText(at("open.mcap"));
    key(d, "startRecording")->click();
    QTRY_VERIFY(text(d, "recordingStatus").contains("scans"));
    key(d, "startRecording")->click();
    QTRY_VERIFY(key(d, "openRecording")->isEnabled());
    MainWindow w;
    QCOMPARE(result(w, [&] { w.importRecording(d.file(), d.model(), d.columns()); }), QString());
    QVERIFY(enabled(w, "run"));
    QCOMPARE(w.config().Horizon_SCAN, 64);
    QCOMPARE(w.config().lidarMinRange, 0.5f);
    QVERIFY(result(w, [&] { w.importRecording(d.file(), {}, 64); }).contains("no settings"));
  }

  void changesAScannerOnlyAfterAsking() {
    FakeOuster scanner;
    scanner.sendsTo = "192.0.2.7";
    RecordDialog d(dir_.path(), nullptr, false);
    d.connectTo(scanner.address());
    QTRY_VERIFY(text(d, "scannerInfo").contains("192.0.2.7"));
    d.findChild<QLineEdit*>("recordingFile")->setText(at("asked.mcap"));
    QString asked;
    answerNext(QMessageBox::No, &asked);
    key(d, "startRecording")->click();
    QVERIFY(asked.contains("192.0.2.7") && asked.contains("127.0.0.1"));
    QVERIFY(scanner.commands.isEmpty());
    answerNext(QMessageBox::Yes, &asked);
    key(d, "startRecording")->click();
    QTRY_VERIFY(text(d, "recordingStatus").contains("scans"));
    // Not save_config_params, which would make it last.
    QCOMPARE(scanner.commands, QStringList({"cmd/set_config_param?args=udp_dest%20127.0.0.1", "cmd/reinitialize"}));
    // Closing asks, and keeps what was recorded.
    answerNext(QMessageBox::Yes, &asked);
    QSignalSpy closed(&d, &QDialog::finished);
    key(d, "closeRecorder")->click();
    QTRY_COMPARE(closed.count(), 1);
    QVERIFY(QFileInfo(at("asked.mcap")).size() > 1000);
  }

  void saysWhyAScannerCannotBeRecorded() {
    FakeOuster scanner;
    scanner.silent = true;
    RecordDialog d(dir_.path(), nullptr, false);
    d.connectTo(scanner.address());
    QTRY_VERIFY(text(d, "scannerInfo").contains("Connected"));
    d.findChild<QLineEdit*>("recordingFile")->setText(at("silent.mcap"));
    key(d, "startRecording")->click();
    QTRY_VERIFY(text(d, "recordingStatus").contains("firewall", Qt::CaseInsensitive));
    QVERIFY(!QFile::exists(at("silent.mcap")));
    QVERIFY(!key(d, "openRecording")->isEnabled() && key(d, "startRecording")->isEnabled());
    scanner.profile = "RNG19_RFL8_SIG16_NIR16";
    d.connectTo(scanner.address());
    QTRY_VERIFY(text(d, "scannerInfo").contains("LEGACY"));
    QVERIFY(!key(d, "startRecording")->isEnabled());
    d.connectTo("127.0.0.1:1");
    QTRY_VERIFY_WITH_TIMEOUT(text(d, "scannerInfo").contains("No scanner answers"), 8000);
  }

  void longNamesDoNotWidenTheWindow() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(driveFolder()); }), QString());
    auto* panel = w.findChild<TrajectoryPanel*>();
    const int before = panel->minimumSizeHint().width();
    const QString name = at((std::string(100, 'n') + ".sbet").c_str());
    QVERIFY(QFile::copy(driveReference(), name));
    QCOMPARE(result(w, [&] { w.importReferenceFrom(name); }), QString());
    QVERIFY(panel->minimumSizeHint().width() < before + 150);  // the Remove button comes with it
    QVERIFY(w.findChild<QLabel*>("referenceInfo")->toolTip().contains("nnnnnn"));
  }
  void undoTakesBackTheCoordinateSystem() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    {
      std::ofstream points(at("feet.csv").toStdString());
      points << "P1,1000,2000,3\n";
    }
    QCOMPARE(result(w, [&] { w.addLandmark(10, "P1", {}); }), QString());
    QCOMPARE(result(w, [&] { w.importLandmarksFrom(at("feet.csv"), 2249, Units::System); }), QString());
    QVERIFY(w.findChild<QLabel*>("mapInfo")->text().contains("2249"));
    QCOMPARE(result(w, [&] { w.undo(); }), QString());
    QCOMPARE(w.map().epsg, 0);
    QVERIFY(!w.findChild<QLabel*>("mapInfo")->text().contains("2249"));
  }
  void findingsShowTheirPlace() {
    Map map = driveMap();
    map.trajectory[150].position.z() += 100;  // a jump
    map.sizes.clear();                        // cannot be edited, but looked at
    saveMap(map, at("jump").toStdString());
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(at("jump")); }), QString());
    auto* list = w.findChild<QListWidget*>("findings");
    QVERIFY(list->item(0)->text().startsWith("Position"));
    QSignalSpy picked(w.findChild<TrajectoryPanel*>(), &TrajectoryPanel::picked);
    emit list->itemClicked(list->item(0));
    QCOMPARE(picked.size(), 1);
  }
  void smoothsAStretch() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(driveFolder()); }), QString());
    w.selectStretch(50, 80);
    QVERIFY(pressable(w, "smoothStretch"));
    QCOMPARE(result(w, [&] { w.findChild<QPushButton*>("smoothStretch")->click(); }), QString());
    QVERIFY(w.selection());
    w.setFlat(true);
    QVERIFY(!pressable(w, "smoothStretch"));
  }
  void graphSelectsWhatIsDraggedOver() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(driveFolder()); }), QString());
    auto* graph = w.findChild<TrackGraph*>("trackGraph");
    graph->resize(800, 200);
    int a = 300, b = 500;
    const int from = graph->positionAt(a), to = graph->positionAt(b);
    QVERIFY(to > from + 20);
    QTest::mousePress(graph, Qt::LeftButton, {}, {a, 100});
    for (const int x : {400, b}) {  // QTest::mouseMove() of Qt 5 only moves the cursor, which a hidden widget does not see
      QMouseEvent move(QEvent::MouseMove, QPointF(x, 100), QPointF(graph->mapToGlobal(QPoint(x, 100))), Qt::NoButton,
                       Qt::LeftButton, Qt::NoModifier);
      QCoreApplication::sendEvent(graph, &move);
    }
    QTest::mouseRelease(graph, Qt::LeftButton, {}, {b, 100});
    QVERIFY(w.selection());
    QCOMPARE(int(w.selection()->first()), from);
    QCOMPARE(int(w.selection()->last()), to);
    const auto whole = graph->shown();
    QWheelEvent wheel(QPointF(400, 100), graph->mapToGlobal(QPoint(400, 100)), {}, {0, 120}, Qt::NoButton, Qt::NoModifier,
                      Qt::NoScrollPhase, false);
    QCoreApplication::sendEvent(graph, &wheel);
    QVERIFY(graph->shown().second - graph->shown().first < 0.9 * (whole.second - whole.first));
    QTest::mouseDClick(graph, Qt::LeftButton, {}, {400, 100});
    QCOMPARE(graph->shown(), whole);
    // Every graph can be drawn, with and without a reference.
    auto* what = w.findChild<QComboBox*>("graphOf");
    for (int round = 0; round < 2; ++round) {
      for (int i = 0; i < what->count(); ++i) {
        what->setCurrentIndex(i);
        QVERIFY(!graph->grab().isNull());
      }
      if (round == 0) QCOMPARE(result(w, [&] { w.importReferenceFrom(driveReference()); }), QString());
    }
  }
  // Drags a grip of the graph by so many pixels, up being positive.
  static void dragGrip(TrackGraph* graph, int position, int up, Qt::KeyboardModifiers keys = {}) {
    const QPoint from = graph->pointOf(position).toPoint();
    const auto send = [&](QEvent::Type type, const QPoint& at, Qt::MouseButton button, Qt::MouseButtons buttons) {
      QMouseEvent e(type, QPointF(at), QPointF(graph->mapToGlobal(at)), button, buttons, keys);
      QCoreApplication::sendEvent(graph, &e);
    };
    send(QEvent::MouseButtonPress, from, Qt::LeftButton, Qt::LeftButton);
    for (const int part : {2, 1}) send(QEvent::MouseMove, from - QPoint(0, up / part), Qt::NoButton, Qt::LeftButton);
    send(QEvent::MouseButtonRelease, from - QPoint(0, up), Qt::LeftButton, Qt::NoButton);
  }
  // A survey whose heights still can be improved: adjusted to three points, with a fourth that is only shown.
  void openAdjusted(MainWindow& w) {
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    addThree(w);
    QCOMPARE(result(w, [&] { w.adjustMap(); }), QString());
    w.setShift(false);
    w.findChild<TrackGraph*>("trackGraph")->resize(900, 220);
  }
  void showsTheFinalProfileAndTheOneBefore() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(driftedFolder()); }), QString());
    auto* graph = w.findChild<TrackGraph*>("trackGraph");
    QCOMPARE(int(graph->series().size()), 1);
    addThree(w);
    QCOMPARE(result(w, [&] { w.adjustMap(); }), QString());
    QCOMPARE(int(graph->series().size()), 2);
    QCOMPARE(graph->series()[0].name, QString("Final adjusted"));
    QCOMPARE(graph->series()[1].name, QString("Before Adjust"));
    QVERIFY(graph->series()[1].quiet);
    for (const int k : {0, 50, 100}) {
      QVERIFY(std::abs(graph->series()[1].values[std::size_t(k)] -
                       (w.map().unadjusted[std::size_t(k)].position.z() + w.map().origin->z())) < 1e-9);
      const auto& grips = w.findChild<TrajectoryPanel*>()->grips();
      QVERIFY(std::count(grips.begin(), grips.end(), std::size_t(k)));  // at the control points
    }
    QCOMPARE(int(graph->marks().size()), 3);
    w.undo();
    QCOMPARE(int(graph->series().size()), 1);
  }
  void draggingAGripCorrectsTheHeights() {
    MainWindow w;
    openAdjusted(w);
    auto* graph = w.findChild<TrackGraph*>("trackGraph");
    auto* panel = w.findChild<TrajectoryPanel*>();
    const auto before = w.map();
    const std::size_t grip = panel->grips()[2], beside = panel->grips()[3];
    QVERIFY(grip != 50 && beside != 50);
    QCOMPARE(result(w, [&] { dragGrip(graph, int(grip), 40); }), QString());
    const auto rise = [&](std::size_t k) { return w.map().trajectory[k].position.z() - before.trajectory[k].position.z(); };
    QVERIFY(rise(grip) > 0);
    QCOMPARE(rise(beside), 0.0);
    QCOMPARE(rise(100), 0.0);
    QCOMPARE(w.map().trajectory[grip].position.x(), before.trajectory[grip].position.x());
    QVERIFY(std::abs(w.map().cloud->at(grip).z - before.cloud->at(grip).z - rise(grip)) < 1e-4);
    QVERIFY(w.statusBar()->currentMessage().startsWith("Raised"));
    // The line from before Adjust is still there to compare with, and also after another edit.
    QCOMPARE(graph->series()[0].name, QString("Final, edited"));
    QCOMPARE(graph->series()[1].name, QString("Before Adjust"));
    const double coarse = rise(grip);
    w.undo();
    QCOMPARE(rise(grip), 0.0);
    QCOMPARE(graph->series()[0].name, QString("Final adjusted"));
    QCOMPARE(result(w, [&] { dragGrip(graph, int(grip), 40, Qt::ShiftModifier); }), QString());
    QVERIFY(std::abs(rise(grip) - coarse / 10) < coarse / 100);
    w.undo();
    // A click goes there, without changing anything.
    QSignalSpy picked(panel, &TrajectoryPanel::picked);
    dragGrip(graph, int(grip), 0);
    QCOMPARE(picked.count(), 1);
    QCOMPARE(rise(grip), 0.0);
  }
  void aGripGoesToAControlHeightButNotToACheck() {
    MainWindow w;
    openAdjusted(w);
    auto* graph = w.findChild<TrackGraph*>("trackGraph");
    auto* panel = w.findChild<TrajectoryPanel*>();
    // Someone surveyed the middle point again, 0.2 m higher.
    w.setSurveyed(1, Eigen::Vector3d(50, 1, 0.2));
    const auto fits = [&] { return std::abs(surveyOffset(w.map(), w.map().landmarks[1])->z()); };
    const auto mark = [&] {
      const auto& all = graph->marks();
      return *std::find_if(all.begin(), all.end(), [](const auto& m) { return m.name == "P50"; });
    };
    QVERIFY(mark().holds);
    QString said;  // while dragging
    const auto spy = connect(graph, &TrackGraph::gripDragged, &w, [&](int, double, const QString&, bool done) {
      if (!done) said = graph->heldText();
    });
    const auto pixels = [&] {
      const double each = graph->series()[0].values[50] - graph->valueAt(graph->pointOf(50).y() + 1);
      return int(std::lround((mark().value - graph->series()[0].values[50]) / each));
    };
    QCOMPARE(result(w, [&] { dragGrip(graph, 50, pixels() - 3); }), QString());
    QVERIFY(fits() < 1e-4);
    QVERIFY(w.statusBar()->currentMessage().contains("P50"));
    QVERIFY2(said.endsWith(", at P50"), qPrintable(said));
    w.undo();
    w.setCheck(1, true);
    QVERIFY(!mark().holds);
    QCOMPARE(result(w, [&] { dragGrip(graph, 50, pixels() - 3); }), QString());
    QVERIFY(fits() > 1e-3);
    QVERIFY2(said.endsWith(" from P50 (check)"), qPrintable(said));
    disconnect(spy);
    w.undo();
    QCOMPARE(result(w, [&] { panel->setGripHeight(50, w.map().origin->z() + 0.123); }), QString());
    QVERIFY(std::abs(w.map().trajectory[50].position.z() - 0.123) < 1e-9);
  }
  void gripsCanBeAddedRemovedAndHidden() {
    MainWindow w;
    openAdjusted(w);
    auto* graph = w.findChild<TrackGraph*>("trackGraph");
    auto* panel = w.findChild<TrajectoryPanel*>();
    const auto usual = panel->grips();
    const auto has = [&](std::size_t k) { return std::count(panel->grips().begin(), panel->grips().end(), k) == 1; };
    QVERIFY(!has(47));
    panel->addGrip(47);
    QVERIFY(has(47));
    QCOMPARE(result(w, [&] { dragGrip(graph, 47, 30); }), QString());
    QVERIFY(has(47));  // also after an edit
    panel->removeGrip(47);
    QVERIFY(!has(47));
    panel->removeGrip(50);
    panel->resetGrips();
    QVERIFY(panel->grips() == usual);
    // Hidden, or in another graph, there is nothing to grab: dragging selects.
    auto* box = w.findChild<QCheckBox*>("showGrips");
    box->setChecked(false);
    const auto z = w.map().trajectory[50].position.z();
    dragGrip(graph, 50, 30);
    QCOMPARE(w.map().trajectory[50].position.z(), z);
    w.findChild<QComboBox*>("graphOf")->setCurrentIndex(1);
    QVERIFY(box->isHidden());
    QVERIFY(!graph->grab().isNull());
  }
  void drawsLongPathsQuickly() {
    TrackGraph graph;
    graph.resize(1200, 250);
    std::vector<double> along, noisy;
    for (int i = 0; i < 50000; ++i) along.push_back(i), noisy.push_back((i * 7919 % 1000) * 0.001);
    graph.setData(along, "m", {{"a", noisy}, {"b", noisy}, {"c", noisy}}, "m", 3, "");
    qint64 best = 1000000;
    for (int i = 0; i < 3; ++i) {
      QElapsedTimer t;
      t.start();
      QVERIFY(!graph.grab().isNull());
      best = std::min(best, t.elapsed());
    }
    QVERIFY2(best < 2000, qPrintable(QString("%1 ms").arg(best)));  // about 0.2 s; as one long line, 5 s
  }
  void exportsThePathInEveryFormat() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(driveFolder()); }), QString());
    for (const auto& f : trackFormats()) {
      const QString path = at((std::string("path") + f.extension).c_str());
      QCOMPARE(result(w, [&] { w.exportTrajectoryTo(path, {Sampling::FixedRate, 10}); }), QString());
      QVERIFY(QFile::exists(path));
      QVERIFY(w.statusBar()->currentMessage().contains("3,001") || w.statusBar()->currentMessage().contains("3001"));
    }
  }
  void closesTheOutlineInADrawing() {
    MainWindow w;
    QCOMPARE(result(w, [&] { w.openMapAt(driveFolder()); }), QString());
    const auto last = w.map().trajectory.back().position;
    QCOMPARE(result(w, [&] { w.exportTrajectoryTo(at("outline.dxf"), {}, true); }), QString());
    QFile f(at("outline.dxf"));
    QVERIFY(f.open(QIODevice::ReadOnly) && f.readAll().contains("66\n1\n70\n9\n"));
    QVERIFY(w.map().trajectory.back().position == last);
    QVERIFY(!result(w, [&] { w.exportTrajectoryTo(at("outline.csv"), {}, true); }).isEmpty());
  }
  void trajectoryDialogsAskOnlyWhatIsNotKnown() {
    const Map map = driveMap();
    Track t = readTrack(driveReference().toStdString());
    ReferenceDialog places("truth.sbet", t, map, {});
    QVERIFY(places.findChild<QWidget*>("units")->isHidden());
    QCOMPARE(int(*places.settings().file.clock), int(Clock::GpsWeek));
    places.findChild<QCheckBox*>("findOffset")->setChecked(true);
    QVERIFY(places.settings().findOffset);
    t.frame = Track::Local;
    ReferenceDialog local("path.tum", t, map, {});
    QVERIFY(!local.findChild<QWidget*>("units")->isHidden());
    QCOMPARE(local.settings().file.epsg, kDriveSystem);  // that of the map, to begin with
    CorrectDialog known(t, nullptr, true, unitOf(Units::Meters, 0));
    QCOMPARE(known.sigma(), 0.0);
    known.findChild<QRadioButton*>("sigmaTyped")->setChecked(true);
    QCOMPARE(known.sigma(), 0.05);
    PathExportDialog drawing(map, "path.dxf");
    QVERIFY(!drawing.closed());
    drawing.findChild<QCheckBox*>("closed")->click();
    QVERIFY(drawing.closed());
    PathExportDialog positions(map, "path.csv");
    QVERIFY(!positions.findChild<QCheckBox*>("closed")->isEnabled());
    QVERIFY(!positions.findChild<QRadioButton*>("scans")->isEnabled());
    QCOMPARE(int(positions.sampling().how), int(Sampling::Keyframes));
    positions.findChild<QRadioButton*>("fixed")->setChecked(true);
    QCOMPARE(positions.sampling().rate, 100.0);
  }
};

QTEST_MAIN(ViewerTest)
#include "test_viewer.moc"
