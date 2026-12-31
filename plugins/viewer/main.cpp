#include <QVTKOpenGLNativeWidget.h>

#include <QApplication>
#include <QCommandLineParser>
#include <QMessageBox>
#include <QSurfaceFormat>

#include "main_window.hpp"

int main(int argc, char** argv) {
  // VTK 9.1 cannot draw on native Wayland, so go through X11 unless told otherwise.
  if (!qEnvironmentVariableIsSet("QT_QPA_PLATFORM") && qEnvironmentVariableIsSet("DISPLAY")) qputenv("QT_QPA_PLATFORM", "xcb");
  QSurfaceFormat::setDefaultFormat(QVTKOpenGLNativeWidget::defaultFormat());
  QApplication app(argc, argv);
  app.setApplicationName("lio-sam-viewer");
  QCommandLineParser args;
  args.setApplicationDescription("View, import and export LIO-SAM maps.");
  args.addHelpOption();
  args.addPositionalArgument("map", "Map folder, or a .pcd, .ply, .las or .laz file, to open.", "[map]");
  args.process(app);

  lio_sam_offline::MainWindow window;
  QObject::connect(&window, &lio_sam_offline::MainWindow::failed, &window, [&](const QString& message) {
    auto* box = new QMessageBox(QMessageBox::Warning, "Something went wrong", message, QMessageBox::Ok, &window);
    box->setAttribute(Qt::WA_DeleteOnClose);
    box->open();
  });
  window.show();
  if (!args.positionalArguments().isEmpty()) window.openMapAt(args.positionalArguments().first());
  return app.exec();
}
