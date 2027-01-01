#pragma once
#include <QDialog>
#include <QPointer>
#include <functional>
#include <map>
#include <vector>

#include "lio_sam_offline/config.hpp"
#include "lio_sam_offline/misclosure.hpp"
#include "presets.hpp"

class QComboBox;
class QLabel;
class QLineEdit;

namespace lio_sam_offline {

class AnglesWindow;

// The SLAM settings as a form. Every field's object name is its name in the settings file. Leaves out
// surroundingKeyframeSize, which changes nothing here.
class SettingsDialog : public QDialog {
  Q_OBJECT
 public:
  // `imported`: what Restore goes back to.
  // `measured`: the last run's misclosure, offered as the amount to spread. `gap`: see describeGap().
  SettingsDialog(const Config& current, const Config& imported, QWidget* parent = nullptr, const Misclosure& measured = {},
                 const LengthUnit& unit = unitOf(Units::Meters, 0), const QString& gap = {});

  // Throws std::runtime_error naming the setting that cannot work.
  Config config() const;
  void show(const Config& config);
  void openPage(const QString& title);  // the tab of that name
  // The imported recording, which IMU visual reads when the car on the IMU page is clicked. Empty if none.
  void setRecording(const QString& path) { recording_ = path; }
  // Saves the settings as a sensor model of one's own, offered when importing. Says what happened.
  QString saveAsSensor(const QString& name);

 private:
  void check();
  QString textOf(const std::string& key, double value) const;
  bool holds(const QLineEdit& field, const std::string& key, double value) const;
  void usePreset(int index);
  void load();
  void save();
  void askSaveAsSensor();

  std::map<std::string, double> factor_;  // of the fields not shown as stored: meters, or m², in one
  Config base_;                           // carries what the form does not show
  QString recording_;
  QPointer<AnglesWindow> angles_;  // Angles and directions, while open
  std::vector<std::function<void(const Config&)>> fill_;
  std::vector<std::function<void(Config&)>> read_;
  std::vector<TuningPreset> presets_;
  QComboBox* preset_;
  QLabel* problem_;
};

}  // namespace lio_sam_offline
