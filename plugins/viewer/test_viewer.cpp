#include <QAction>
#include <QCheckBox>
#include <QLabel>
#include <QSignalSpy>
#include <QPushButton>
#include <QTableWidget>
#include <QTemporaryDir>
#include <QThreadPool>
#include <QtTest>
#include <fstream>

#include "../../tests/bag_writer.hpp"
#include "../../tests/map_maker.hpp"
#include "../../tests/synthetic.hpp"
#include "main_window.hpp"
using namespace lio_sam_offline;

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
  static QCheckBox* box(MainWindow& w, const char* name) { return w.findChild<QCheckBox*>(name); }

 private slots:
  void initTestCase() {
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
    std::ofstream(at("bad.csv").toStdString()) << "A,1,2\n";
    QVERIFY(result(w, [&] { w.importLandmarksFrom(at("bad.csv")); }).contains("line 1"));
  }

  void savesAndExports() {
    MainWindow w;
    QVERIFY(!enabled(w, "saveMap") && !enabled(w, "exportTrajectory") && !enabled(w, "exportLandmarks"));
    const QString source = driftedFolder();
    QCOMPARE(result(w, [&] { w.openMapAt(source); }), QString());
    QVERIFY(enabled(w, "saveMap") && enabled(w, "exportTrajectory") && !enabled(w, "exportLandmarks"));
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
};

QTEST_MAIN(ViewerTest)
#include "test_viewer.moc"
