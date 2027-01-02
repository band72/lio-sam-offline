// The Logs tab on the right of the main window: the error log, newest first, and the SLAM warnings of the map.
#include <QTableWidget>
#include <QTextBrowser>

#include "error_log.hpp"
#include "main_window.hpp"

namespace lio_sam_offline {

void MainWindow::updateLogs() {
  const auto entries = readErrorLog(errorLogPath());
  logsTable_->setRowCount(int(entries.size()));
  for (int row = 0; row < int(entries.size()); ++row) {
    const auto& e = entries[entries.size() - 1 - std::size_t(row)];
    const std::string cells[4] = {e.time, e.where, e.about, e.message};
    for (int c = 0; c < 4; ++c) {
      auto* item = new QTableWidgetItem(QString::fromStdString(cells[c]));
      item->setToolTip(item->text());  // a long message is cut in the cell
      logsTable_->setItem(row, c, item);
    }
  }
  logsTable_->resizeColumnsToContents();

  if (!map_.cloud) return slamView_->setPlainText("No map is open.");
  if (!map_.slam)
    return slamView_->setPlainText("None kept: the map was not made by a run of this program, or before it kept them.");
  if (map_.slam->events.empty()) return slamView_->setPlainText("None: the run that made this map noted nothing.");
  QString text;
  for (const auto& e : map_.slam->events) {
    text += QString("Scan %1").arg(e.firstScan);
    if (e.scans > 1) text += QString(" to %1").arg(e.firstScan + e.scans - 1);
    text += QString(": %1").arg(nameOf(e.kind));
    if (!e.detail.empty()) text += ", " + QString::fromStdString(e.detail);
    text += "\n";
  }
  slamView_->setPlainText(text);
}

}  // namespace lio_sam_offline
