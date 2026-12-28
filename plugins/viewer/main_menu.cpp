// The menu bar: everything the window can do, including what the panels offer.
#include <QAbstractButton>
#include <QAction>
#include <QCheckBox>
#include <QDockWidget>
#include <QMenu>
#include <QMenuBar>
#include <QMessageBox>
#include <QToolButton>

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
    connect(menu, &QMenu::aboutToShow, a, [a, button] {
      a->setEnabled(button->isEnabled() && !button->isHidden());
      a->setChecked(button->isChecked());
    });
    // The shortcut must work without opening the menu first. A disabled button ignores it.
    connect(menu, &QMenu::aboutToHide, a, [a] { a->setEnabled(true); });
    connect(a, &QAction::triggered, button, [button] {
      if (!button->isHidden()) button->click();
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
  file->addAction(import_);
  auto* open = file->addMenu("Open map");
  open->addActions({openFolder_, openFile_});
  file->addAction(save_);
  file->addSeparator();
  auto* import = file->addMenu("Import");
  press(import, named("importLandmarks"), "Surveyed points…");
  press(import, named("importReference"), "Reference trajectory…");
  file->addSeparator();
  auto* quit = file->addAction("Quit", this, &QWidget::close);
  quit->setShortcut(QKeySequence("Ctrl+Q"));

  auto* edit = menuBar()->addMenu("&Edit");
  edit->addAction(undoAction_);
  press(edit, named("reset"), "Reset to the map as opened");
  edit->addSeparator();
  press(edit, named("placeLandmark"), "Place landmark");
  press(edit, named("editLandmark"), "Edit selected landmark…");
  press(edit, named("removeLandmark"), "Remove selected landmark");
  edit->addSeparator();
  press(edit, named("selectStretch"), "Select stretch of the path");
  press(edit, named("clearSelection"), "Clear selection");
  press(edit, named("deleteStretch"), "Delete stretch");

  auto* view = menuBar()->addMenu("&View");
  press(view, named("viewTop"), "Top (2D)", QKeySequence("Ctrl+1"));
  press(view, named("viewSide"), "Side", QKeySequence("Ctrl+2"));
  press(view, named("viewPerspective"), "Perspective (3D)", QKeySequence("Ctrl+3"));
  press(view, named("viewFpv"), "First person (FPV)", QKeySequence("Ctrl+4"));
  editorAction_->setShortcut(QKeySequence("Ctrl+E"));
  view->addAction(editorAction_);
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
    if (d != nodeDock_) panels->addAction(d->toggleViewAction());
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
  tools->addAction(settings_);
  tools->addAction(undoAction_);
  tools->addSeparator();
  press(tools, named("adjust"), "Adjust map to control points");
  tools->addAction(georeference_);
  tools->addSeparator();
  press(tools, named("useGps"), "Compare with the bag's GPS");
  press(tools, named("correctPath"), "Correct path to the reference…");
  press(tools, named("clearReference"), "Remove reference");

  auto* help = menuBar()->addMenu("&Help");
  const auto page = [&](const QString& text, const char* name) {
    return help->addAction(text, this, [this, name] {
      if (!help_) help_ = new HelpWindow(this);
      help_->open(name);
    });
  };
  auto* guide = page("User guide", "README.md");
  guide->setObjectName("userGuide");
  guide->setShortcut(QKeySequence("F1"));
  page("Quick start", "quick-start.md");
  page("Control points", "control-points.md");
  page("Loop closure", "settings.md#forcing-the-closure");
  page("Troubleshooting", "troubleshooting.md");
  help->addSeparator();
  help->addAction("About", this, [this] {
    QMessageBox::about(this, "About LIO-SAM Offline Viewer",
                       "<b>LIO-SAM Offline Viewer " LIO_SAM_VERSION
                       "</b><p>Turns recorded lidar and IMU data into survey maps, without ROS. Based on LIO-SAM.</p>"
                       "<p><a href=\"https://github.com/band72/lio-sam-offline\">github.com/band72/lio-sam-offline</a></p>");
  });
}

}  // namespace lio_sam_offline
