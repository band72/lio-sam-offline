// The menu bar: everything the window can do, including what the panels offer.
#include <QAbstractButton>
#include <QAction>
#include <QApplication>
#include <QCheckBox>
#include <QDesktopServices>
#include <QDockWidget>
#include <QMenu>
#include <QMenuBar>
#include <QMessageBox>
#include <QToolButton>
#include <QUrl>

#include "help_window.hpp"
#include "main_window.hpp"

namespace lio_sam_offline {

void MainWindow::makeMenu() {
  // Does what a button elsewhere in the window does, and can be used when that can.
  const auto press = [this](QMenu* menu, QAbstractButton* button, const QString& text, const QKeySequence& keys = {}) {
    auto* a = menu->addAction(text);
    a->setObjectName("menu_" + button->objectName());
    a->setShortcut(keys);
    a->setCheckable(button->isCheckable());
    const auto follow = [a, button] {
      // Hidden on purpose, not just because its window has not been shown yet.
      const bool away = button->isHidden() && button->testAttribute(Qt::WA_WState_ExplicitShowHide);
      a->setEnabled(button->isEnabled() && !away);
      a->setChecked(button->isChecked());
    };
    follow();
    connect(menu, &QMenu::aboutToShow, a, follow);
    if (!keys.isEmpty()) {  // The shortcut must work without opening the menu first. A disabled button ignores it.
      a->setEnabled(true);
      connect(menu, &QMenu::aboutToHide, a, [a] { a->setEnabled(true); });
    }
    connect(a, &QAction::triggered, button, [button] {
      if (!button->isHidden() || !button->testAttribute(Qt::WA_WState_ExplicitShowHide)) button->click();
    });
  };
  const auto named = [this](const char* name) {
    auto* b = findChild<QAbstractButton*>(name);
    Q_ASSERT(b);
    return b;
  };

  auto* file = menuBar()->addMenu("&File");
  import_->setShortcut(QKeySequence("Ctrl+I"));
  openFolder_->setShortcut(QKeySequence::Open);
  save_->setShortcut(QKeySequence::Save);
  saveAs_->setShortcut(QKeySequence("Ctrl+Shift+S"));
  closeMap_->setShortcut(QKeySequence("Ctrl+W"));
  record_->setShortcut(QKeySequence("Ctrl+Shift+R"));
  file->addActions({record_, import_});
  auto* open = file->addMenu("Open map");
  open->addActions({openFolder_, openFile_, openLas_});
  file->addSeparator();
  file->addActions({save_, saveAs_});
  file->addSeparator();
  auto* import = file->addMenu("Import");
  press(import, named("importLandmarks"), "Surveyed points…");
  press(import, named("importReference"), "Reference trajectory…");
  file->addSeparator();
  file->addAction(closeMap_);
  auto* exit = file->addAction("Exit", this, &QWidget::close);
  exit->setObjectName("exit");
  exit->setShortcut(QKeySequence("Ctrl+Q"));

  auto* edit = menuBar()->addMenu("&Edit");
  edit->addAction(undoAction_);
  press(edit, named("reset"), "Reset to the map as opened");
  edit->addSeparator();
  press(edit, named("placeLandmark"), "Place landmark");
  press(edit, named("editLandmark"), "Edit selected landmark…");
  press(edit, named("removeLandmark"), "Remove selected landmark");
  edit->addSeparator();
  press(edit, named("selectStretch"), "Select stretch");
  press(edit, named("clearSelection"), "Clear selection");
  press(edit, named("smoothStretch"), "Smooth stretch");
  press(edit, named("deleteStretch"), "Delete stretch");

  auto* view = menuBar()->addMenu("&View");
  press(view, named("viewTop"), "Top (2D)", QKeySequence("Ctrl+1"));
  press(view, named("viewSide"), "Side", QKeySequence("Ctrl+2"));
  press(view, named("viewPerspective"), "Perspective (3D)", QKeySequence("Ctrl+3"));
  press(view, named("viewFpv"), "First person (FPV)", QKeySequence("Ctrl+4"));
  editorAction_->setShortcut(QKeySequence("Ctrl+E"));
  view->addAction(editorAction_);
  shiftAction_->setShortcut(QKeySequence("Ctrl+D"));
  view->addAction(shiftAction_);
  auto* all = view->addAction("Show everything", this, [this] {
    scene_.frameAll();
    redraw();
  });
  all->setObjectName("showEverything");
  all->setShortcut(QKeySequence("Ctrl+0"));
  view->addSeparator();
  auto* layers = view->addMenu("Layers");
  for (auto* l : layers_) press(layers, l, l->text());
  auto* panels = view->addMenu("Panels");
  for (auto* d : findChildren<QDockWidget*>())
    if (d != nodeDock_ && d != measureDock_ && d != areaDock_ && d != shiftDock_) panels->addAction(d->toggleViewAction());
  view->addSeparator();
  auto* full = view->addAction("Full screen", this, [this] { setWindowState(windowState() ^ Qt::WindowFullScreen); });
  full->setShortcut(QKeySequence("F11"));

  auto* out = menuBar()->addMenu("E&xport");
  out->addActions({export_, exportTrajectory_, exportLandmarks_, exportLines_, exportErrors_});
  out->addSeparator();
  out->addAction(report_);

  auto* tools = menuBar()->addMenu("&Tools");
  run_->setShortcut(QKeySequence("F5"));
  tools->addAction(run_);
  tools->addAction(rebuild_);
  tools->addAction(undoAction_);
  tools->addSeparator();
  measureAction_->setShortcut(QKeySequence("Ctrl+M"));
  tools->addAction(measureAction_);
  measure3Action_->setShortcut(QKeySequence("Ctrl+Shift+M"));
  tools->addAction(measure3Action_);
  snapAction_->setShortcut(QKeySequence("F3"));
  tools->addAction(snapAction_);
  tools->addAction(areaAction_);
  tools->addAction(edgesAction_);
  tools->addAction(slamAction_);
  tools->addAction(cleanAction_);
  tools->addAction(guideAction_);
  tools->addSeparator();
  press(tools, named("adjust"), "Adjust map");
  press(tools, named("moveWhole"), "Best fit map");
  tools->addAction(localize_);
  tools->addAction(localizeLas_);
  tools->addAction(georeference_);
  tools->addSeparator();
  press(tools, named("useGps"), "Compare with the bag's GPS");
  press(tools, named("correctPath"), "Correct path to the reference…");
  press(tools, named("clearReference"), "Remove reference");
  tools->addSeparator();
  auto* trail = tools->addAction("Audit trail…", this, &MainWindow::showTrail);
  trail->setObjectName("auditTrail");
  connect(tools, &QMenu::aboutToShow, trail, [this, trail] { trail->setEnabled(map_.cloud && !map_.las); });
  tools->addAction(sealAction_);
  tools->addAction(checkSealAction_);
  auto* board = tools->addAction("Certifying map…", this, &MainWindow::chooseCertifyingMap);
  board->setObjectName("certifyingMap");
  board->setToolTip("Check a folder of submitted maps against ASPRS and NSSDA and write a report for each");
  connect(tools, &QMenu::aboutToShow, board, [this, board] { board->setEnabled(!busy_); });

  auto* settings = menuBar()->addMenu("&Settings");
  for (auto* a : settings_) settings->addAction(a);

  auto* help = menuBar()->addMenu("&Help");
  const auto topic = [this](QMenu* to, const QString& text, const QString& place) {
    auto* a = to->addAction(text);
    a->setObjectName("help_" + place);
    connect(a, &QAction::triggered, this, [this, place] { showHelp(place); });
    return a;
  };
  topic(help, "&Step-by-step guide", kStepByStep)->setShortcut(QKeySequence::HelpContents);
  topic(help, "&Example project", "example-project");
  help->addSeparator();
  for (const auto& group : helpGroups()) {
    auto* m = help->addMenu(group.title);
    for (const auto& t : group.topics)
      if (t.page != QString(kStepByStep) && t.page != QString("example-project")) topic(m, t.title, t.page);
  }
  help->addSeparator();
  topic(help, "&Mouse and keys", "viewer#mouse");
  topic(help, "Forcing the &closure", "settings#forcing-the-closure");
  topic(help, "How the path &shifted", "viewer#path-shift");
  topic(help, "&Rebuilding from the recording", "editing#rebuild-from-the-recording");
  topic(help, "Correcting &heights with grips", "trajectory#correct-the-heights");
  topic(help, "&Audit trail", "audit");
  topic(help, "S&ealing files", "audit#sealing-files");
  topic(help, "&Guidelines for the trajectory", "methodology#11-guidelines-for-the-trajectory");
  topic(help, "How Adjust works: method and &mathematics", "methodology");
  topic(help, "When something goes &wrong", "troubleshooting");
  auto* errors = help->addAction("&Error log…", this, &MainWindow::showErrorLog);
  errors->setObjectName("errorLog");
  errors->setToolTip("Every error the viewer and the command line met, newest first");
  help->addSeparator();
  auto* web = help->addAction("Project page on the web");
  connect(web, &QAction::triggered, this, [] { QDesktopServices::openUrl(QUrl("https://github.com/band72/lio-sam-offline")); });
  auto* about = help->addAction("&About");
  about->setObjectName("about");
  connect(about, &QAction::triggered, this, &MainWindow::showAbout);
}

void MainWindow::showHelp(const QString& place) {
  if (!help_) {
    help_ = new HelpWindow(this);
    connect(help_, &HelpWindow::webRequested, this, [](const QUrl& url) { QDesktopServices::openUrl(url); });
  }
  help_->open(place);
  help_->show();
  help_->raise();
  help_->activateWindow();
}

void MainWindow::showAbout() {
  auto* box = new QMessageBox(QMessageBox::NoIcon, "About LIO-SAM Offline",
                              "<h3>LIO-SAM Offline Viewer</h3><p><b>Version " LIO_SAM_VERSION "</b>" +
                                  QString(*LIO_SAM_REVISION ? "<br>Source revision " LIO_SAM_REVISION : "") +
                                  "<br>Built with Qt " + qVersion() +
                                  "</p><p>Makes survey maps from lidar and IMU recordings, without ROS.</p>"
                                  "<p>Developed by DS.Banks</p>"
                                  "<p>Based on LIO-SAM by Tixiao Shan and others (BSD 3-Clause). New code: MIT license.</p>",
                              QMessageBox::Ok, this);
  box->setObjectName("aboutBox");
  box->setTextInteractionFlags(Qt::TextBrowserInteraction);  // to copy the version into a report
  box->setAttribute(Qt::WA_DeleteOnClose);
  box->open();
}

}  // namespace lio_sam_offline
