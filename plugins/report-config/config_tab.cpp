// The Config tab on the right of the main window: the settings of the map's run, or those of the next run.
#include <QTextBrowser>

#include "main_window.hpp"
#include "report_config.hpp"

namespace lio_sam_offline {

void MainWindow::updateConfig() {
  const bool made = map_.slam && !map_.slam->settings.empty();
  const std::string key = made ? "map\n" + map_.slam->recording + '\n' + map_.slam->made + '\n' + map_.slam->settings
                               : "next\n" + settingsLine(config_);
  if (key == configKey_) return;
  configKey_ = key;
  std::string text;
  try {
    text = made ? "Settings this map was made with.\n\n" + runConfigOfMap(map_)
                : "Settings for the next run. A map made with them keeps them, in RUN-Config.md when it is saved.\n\n" +
                      runConfigText(config_);
  } catch (const std::exception& e) {
    text = std::string("The settings this map was made with cannot be read: ") + e.what();
  }
  configView_->setMarkdown(QString::fromStdString(text));
}

}  // namespace lio_sam_offline
