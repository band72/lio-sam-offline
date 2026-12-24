#pragma once
#include <QDialog>
#include <functional>
#include <vector>

#include "lio_sam_offline/config.hpp"

class QLabel;

namespace lio_sam_offline {

// The SLAM settings as a form. Every field's object name is its name in the settings file. Leaves out the two
// that change nothing here: sensor (the points themselves tell) and surroundingKeyframeSize.
class SettingsDialog : public QDialog {
  Q_OBJECT
 public:
  // `imported`: what Restore goes back to.
  SettingsDialog(const Config& current, const Config& imported, QWidget* parent = nullptr);

  // Throws std::runtime_error naming the setting that cannot work.
  Config config() const;
  void show(const Config& config);

 private:
  void check();
  void load();
  void save();

  Config base_;  // carries what the form does not show
  std::vector<std::function<void(const Config&)>> fill_;
  std::vector<std::function<void(Config&)>> read_;
  QLabel* problem_;
};

}  // namespace lio_sam_offline
