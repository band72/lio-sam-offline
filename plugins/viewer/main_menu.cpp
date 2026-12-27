// The menu bar of the main window. Everything here can also be reached with a button; the menus have it in order.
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
namespace {

// A menu line that presses a button elsewhere in the window, and is grey or ticked when the button is.
QAction* press(QMenu* menu, QAbstractButton* button, const QString& text) {
  auto* a = menu->addAction(text);
  a->setObjectName("menu_" + button->objectName());
  a->setToolTip(button->toolTip());
  a->setCheckable(button->isCheckable());
  const auto follow = [a, button] {
    // Hidden on purpose, not just because its window has not been shown yet.
    const bool away = button->isHidden() && button->testAttribute(Qt::WA_WState_ExplicitShowHide);
    a->setEnabled(button->isEnabled() && !away);
    a->setChecked(button->isChecked());
  };
  follow();
  QObject::connect(menu, &QMenu::aboutToShow, a, follow);
  QObject::connect(a, &QAction::triggered, button, [button] { button->click(); });
  return a;
}

}  // namespace

void MainWindow::buildMenus() {
  const auto menu = [this](const char* name, const QString& text, QMenu* in = nullptr) {
    auto* m = in ? in->addMenu(text) : menuBar()->addMenu(text);
    m->setObjectName(name);
    m->setToolTipsVisible(true);
    return m;
  };
  const auto button = [this](const char* name) {
    auto* b = findChild<QAbstractButton*>(name);
    Q_ASSERT(b);
    return b;
  };
  record_->setIconText(record_->text());
  record_->setText("Record from Ouster…");
  import_->setIconText(import_->text());  // on the toolbar
  import_->setText("Bag…");
  import_->setShortcut(QKeySequence("Ctrl+I"));
  openFolder_->setShortcut(QKeySequence::Open);
  save_->setShortcut(QKeySequence::Save);
  run_->setShortcut(QKeySequence("Ctrl+R"));

  auto* file = menu("menuFile", "&File");
  file->addAction(record_);
  auto* open = menu("menuOpen", "&Open map", file);
  open->addActions({openFolder_, openFile_});
  file->addAction(save_);
  file->addSeparator();
  auto* in = menu("menuImport", "&Import", file);
  in->addAction(import_);
  press(in, button("importLandmarks"), "Surveyed points…")->setObjectName("menu_filePoints");
  press(in, button("importReference"), "Reference trajectory…")->setObjectName("menu_fileReference");
  menu("menuExport", "&Export", file)->addActions({export_, exportTrajectory_, exportLandmarks_, exportErrors_});
  file->addAction(report_);
  file->addSeparator();
  auto* quit = file->addAction("E&xit", this, &QWidget::close);
  quit->setObjectName("quit");
  quit->setShortcut(QKeySequence("Ctrl+Q"));

  auto* edit = menu("menuEdit", "&Edit");
  edit->addAction(undoAction_);
  press(edit, button("reset"), "Reset to the map as opened");
  edit->addSeparator();
  press(edit, button("selectStretch"), "Select stretch");
  press(edit, button("clearSelection"), "Clear selection");
  edit->addSeparator();
  press(edit, button("smoothStretch"), "Smooth stretch");
  press(edit, button("deleteStretch"), "Delete stretch");

  auto* view = menu("menuView", "&View");
  for (const View v : {View::Top, View::Side, View::Perspective, View::Fpv})
    press(view, viewButtons_[int(v)], viewButtons_[int(v)]->text());
  view->addSeparator();
  auto* layers = menu("menuLayers", "&Layers", view);
  for (auto* box : layers_) press(layers, box, box->text());
  press(view, slice_, "Height slice (2D)");
  view->addAction(trajectoryDock_->toggleViewAction());
  view->addSeparator();
  auto* full = view->addAction("Full screen");
  full->setObjectName("fullScreen");
  full->setCheckable(true);
  full->setShortcut(QKeySequence("F11"));
  connect(full, &QAction::triggered, this, [this] { setWindowState(windowState() ^ Qt::WindowFullScreen); });
  connect(view, &QMenu::aboutToShow, full, [this, full] { full->setChecked(isFullScreen()); });

  auto* process = menu("menuProcess", "&Process");
  process->addActions({settings_, run_});
  process->addSeparator();
  process->addAction(georeference_);

  auto* path = menu("menuTrajectory", "&Trajectory");
  press(path, button("importReference"), "Import reference…");
  press(path, button("useGps"), "Use the bag's GPS as reference");
  press(path, button("clearReference"), "Remove reference");
  path->addSeparator();
  press(path, button("correctPath"), "Correct path…");
  path->addSeparator();
  press(path, button("exportPath"), "Export trajectory…");

  auto* survey = menu("menuSurvey", "&Survey");
  press(survey, button("importLandmarks"), "Import surveyed points…");
  press(survey, button("placeLandmark"), "Place landmark");
  survey->addSeparator();
  press(survey, button("adjust"), "Adjust map");
  press(survey, button("moveWhole"), "Last step: move whole map to control");
  survey->addSeparator();
  survey->addAction(report_);

  auto* help = menu("menuHelp", "&Help");
  const auto topic = [this](QMenu* to, const QString& text, const QString& place) {
    auto* a = to->addAction(text);
    a->setObjectName("help_" + place);
    connect(a, &QAction::triggered, this, [this, place] { showHelp(place); });
    return a;
  };
  topic(help, "&Step-by-step guide", kStepByStep)->setShortcut(QKeySequence::HelpContents);
  help->addSeparator();
  for (const auto& group : helpGroups()) {
    auto* m = menu("", group.title, help);
    for (const auto& t : group.topics)
      if (t.page != QString(kStepByStep)) topic(m, t.title, t.page);
  }
  help->addSeparator();
  topic(help, "&Mouse and keys", "viewer#mouse");
  topic(help, "When something goes &wrong", "troubleshooting");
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
  auto* box =
      new QMessageBox(QMessageBox::NoIcon, "About LIO-SAM Offline",
                      "<h3>LIO-SAM Offline Viewer</h3><p>lio-sam-offline " LIO_SAM_VERSION ", with Qt " + QString(qVersion()) +
                          "</p><p>Makes survey maps from lidar and IMU recordings, without ROS.</p>"
                          "<p>Based on LIO-SAM by Tixiao Shan and others (BSD 3-Clause). New code: MIT licence.</p>",
                      QMessageBox::Ok, this);
  box->setObjectName("aboutBox");
  box->setAttribute(Qt::WA_DeleteOnClose);
  box->open();
}

}  // namespace lio_sam_offline
