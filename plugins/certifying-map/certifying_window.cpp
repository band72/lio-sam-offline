#include <QDesktopServices>
#include <QDir>
#include <QFileDialog>
#include <QStatusBar>
#include <QUrl>

#include "main_window.hpp"
#include "submittal.hpp"

namespace lio_sam_offline {

void MainWindow::runCertifyingMapAt(const QString& in, const QString& out) {
  inBackground<Summary>(
      "Checking the submittals in " + in + " …",
      [from = in.toStdString(), to = out.toStdString()] { return runCertifyingMap(from, to); },
      [this, out](const Summary& summary) {
        statusBar()->showMessage(QString("Checked %1; the reports are in %2").arg(summary.results.size()).arg(out));
      });
}

void MainWindow::chooseCertifyingMap() {
  const QString in = QFileDialog::getExistingDirectory(this, "Folder of submittals");
  if (in.isEmpty()) return;
  const QString out = QFileDialog::getExistingDirectory(this, "New or empty folder for the results", QDir(in).filePath(".."));
  if (out.isEmpty()) return;
  auto* once = new QObject(this);  // opens the summary when this run, and no other, ends
  connect(this, &MainWindow::finished, once, [once, out] {
    once->deleteLater();
    QDesktopServices::openUrl(QUrl::fromLocalFile(out + "/summary.html"));
  });
  connect(this, &MainWindow::failed, once, [once] { once->deleteLater(); });
  runCertifyingMapAt(in, out);
}

}  // namespace lio_sam_offline
