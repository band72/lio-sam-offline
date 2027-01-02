// The Topics tab on the right of the main window: what the recording or the opened file holds, beside the settings.
#include <QFutureWatcher>
#include <QTextBrowser>
#include <QtConcurrent>
#include <filesystem>
#include <fstream>
#include <sstream>

#include "main_window.hpp"
#include "ros_topics.hpp"

namespace lio_sam_offline {

namespace {

constexpr const char* kNothing =
    "Import a recording to see its topics, its first scan and IMU readings, and where they disagree with the settings.\n\n"
    "Open a LAS, LAZ, PLY or PCD file to see its header.";

// For a map folder, the ROSTOPICS.md saved with it; for anything else, what the file holds.
QString topicsOf(const std::string& path, const Config* settings) {
  namespace fs = std::filesystem;
  try {
    if (fs::is_directory(path) && fs::exists(fs::path(path) / "GlobalMap.pcd")) {
      std::ifstream in(fs::path(path) / "ROSTOPICS.md");
      if (!in) return "This map folder has no ROSTOPICS.md. Maps made from a recording get one when they are saved.";
      std::stringstream text;
      text << in.rdbuf();
      return QString::fromStdString(text.str());
    }
    return QString::fromStdString(describeDataFile(path, settings));
  } catch (const std::exception& e) {
    return "Cannot tell what it holds: " + QString::fromUtf8(e.what());
  }
}

}  // namespace

void MainWindow::updateTopics() {
  const bool recording = openedPath_.isEmpty() && !bagPath_.isEmpty();
  const QString source = recording ? bagPath_ : openedPath_;
  const QString key = source + '\n' + (recording ? QString::fromStdString(settingsLine(config_)) : QString());
  if (key == topicsKey_) return;
  topicsKey_ = key;
  if (source.isEmpty()) return topicsView_->setMarkdown(kNothing);
  topicsView_->setMarkdown("Reading " + QFileInfo(source).fileName() + " …");
  auto* watcher = new QFutureWatcher<QString>(this);
  connect(watcher, &QFutureWatcher<QString>::finished, this, [this, watcher, key] {
    const QString text = watcher->result();
    watcher->deleteLater();
    if (key == topicsKey_) topicsView_->setMarkdown(text);  // else something newer is being read
  });
  watcher->setFuture(QtConcurrent::run(
      [path = source.toStdString(), config = config_, recording] { return topicsOf(path, recording ? &config : nullptr); }));
}

}  // namespace lio_sam_offline
