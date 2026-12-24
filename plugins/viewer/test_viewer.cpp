#include <QAction>
#include <QCheckBox>
#include <QLabel>
#include <QSignalSpy>
#include <QPushButton>
#include <QTableWidget>
#include <QTemporaryDir>
#include <QtTest>
#include <fstream>

#include "../../tests/map_maker.hpp"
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
    for (int i = 0; i < 100 && ok.isEmpty() && bad.isEmpty(); ++i) QTest::qWait(20);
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
  static QCheckBox* box(MainWindow& w, const char* name) { return w.findChild<QCheckBox*>(name); }

 private slots:
  void initTestCase() {
    MapCloud c;
    for (int i = 0; i < 5; ++i) {
      pcl::PointXYZI p;
      p.x = i; p.y = 0; p.z = i; p.intensity = i;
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
      p.x = x; p.y = p.z = p.intensity = 0;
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
    const auto press = [&](int x, int y) { mouse->SetEventPosition(x, y); mouse->InvokeEvent(vtkCommand::LeftButtonPressEvent); };
    const auto release = [&](int x, int y) { mouse->SetEventPosition(x, y); mouse->InvokeEvent(vtkCommand::LeftButtonReleaseEvent); };
    press(50, 60); release(50, 60);
    QCOMPARE(clicks, 1);
    press(10, 60); release(50, 60);
    QCOMPARE(clicks, 1);
  }

  void closingWhileLoadingIsSafe() {
    MainWindow w;
    w.openMapAt(dir_.path());
  }
};

QTEST_MAIN(ViewerTest)
#include "test_viewer.moc"
