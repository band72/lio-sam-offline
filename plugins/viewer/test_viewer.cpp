#include <QAction>
#include <QCheckBox>
#include <QLabel>
#include <QSignalSpy>
#include <QTemporaryDir>
#include <QtTest>
#include <fstream>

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

  void closingWhileLoadingIsSafe() {
    MainWindow w;
    w.openMapAt(dir_.path());
  }
};

QTEST_MAIN(ViewerTest)
#include "test_viewer.moc"
