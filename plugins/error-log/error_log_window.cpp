// The error log in the main window: every failure is added to it, and Help, Error log shows it.
#include <QDialog>
#include <QFileDialog>
#include <QFileInfo>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QPushButton>
#include <QRegularExpression>
#include <QStatusBar>
#include <QTableWidget>
#include <QVBoxLayout>

#include "error_log.hpp"
#include "main_window.hpp"

namespace lio_sam_offline {

namespace {

// The file that `doing` works on, as "Reading /path/to/run 1.bag …" names it; empty if it names none. A path may hold spaces.
QString fileIn(QString doing) {
  doing = doing.trimmed();
  if (doing.endsWith("…")) doing.chop(1);
  const QString rest = doing.section(' ', 1).trimmed();
  return rest.contains('/') ? rest : QString();
}

// What was being done, with its path cut to the file name: the log says what, not where on this computer.
QString namesOnly(const QString& doing) {
  const QString file = fileIn(doing);
  if (file.isEmpty()) return doing.trimmed().remove(QRegularExpression("\\s*…$"));
  return doing.trimmed().section(' ', 0, 0) + ' ' + QFileInfo(file).fileName();
}

}  // namespace

void MainWindow::logFailure(const QString& message) {
  const QString doing = namesOnly(doing_);
  // What was being read or written, else the map or recording that is open.
  QString about = QFileInfo(fileIn(doing_)).fileName();
  for (const QString& p : {folder_, bagPath_})
    if (about.isEmpty() && !p.isEmpty()) about = QFileInfo(p).fileName();
  if (about.isEmpty()) about = title_;
  logError({"", doing.isEmpty() ? "viewer" : ("viewer: " + doing).toStdString(), about.toStdString(), message.toStdString()});
  updateLogs();
}

void MainWindow::showErrorLog() {
  auto* dialog = new QDialog(this);
  dialog->setObjectName("errorLogDialog");
  dialog->setAttribute(Qt::WA_DeleteOnClose);
  dialog->setWindowTitle("Error log");
  dialog->resize(900, 420);
  auto* layout = new QVBoxLayout(dialog);
  const auto entries = readErrorLog(errorLogPath());
  auto* table = new QTableWidget(int(entries.size()), 4, dialog);
  table->setObjectName("errorLogTable");
  table->setHorizontalHeaderLabels({"Time (UTC)", "Where", "About", "What went wrong"});
  table->setEditTriggers(QAbstractItemView::NoEditTriggers);
  table->setSelectionBehavior(QAbstractItemView::SelectRows);
  table->horizontalHeader()->setStretchLastSection(true);
  table->verticalHeader()->hide();
  for (int row = 0; row < int(entries.size()); ++row) {  // newest first
    const auto& e = entries[entries.size() - 1 - std::size_t(row)];
    const std::string cells[4] = {e.time, e.where, e.about, e.message};
    for (int c = 0; c < 4; ++c) table->setItem(row, c, new QTableWidgetItem(QString::fromStdString(cells[c])));
  }
  table->resizeColumnsToContents();
  layout->addWidget(table);
  auto* buttons = new QHBoxLayout;
  auto* exportButton = new QPushButton("Export log…", dialog);
  exportButton->setObjectName("exportErrorLog");
  exportButton->setEnabled(!entries.empty());
  auto* close = new QPushButton("Close", dialog);
  buttons->addStretch();
  buttons->addWidget(exportButton);
  buttons->addWidget(close);
  layout->addLayout(buttons);
  connect(close, &QPushButton::clicked, dialog, &QDialog::close);
  connect(exportButton, &QPushButton::clicked, this, [this, dialog] {
    const auto path =
        QFileDialog::getSaveFileName(dialog, "Export error log", "error-log.csv", "Comma-separated (*.csv);;Web page (*.html)");
    if (!path.isEmpty()) exportErrorLogTo(path);
  });
  dialog->show();
}

void MainWindow::exportErrorLogTo(const QString& path) {
  try {
    exportErrorLog(readErrorLog(errorLogPath()), path.toStdString());
    statusBar()->showMessage("Error log saved to " + path);
    emit finished();
  } catch (const std::exception& e) {
    emit failed(QString::fromUtf8(e.what()));
  }
}

}  // namespace lio_sam_offline
