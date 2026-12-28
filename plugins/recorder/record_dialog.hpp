#pragma once
#include <QDialog>
#include <QThread>
#include <functional>
#include <optional>

#include "ouster_sensor.hpp"

class QComboBox;
class QLabel;
class QLineEdit;
class QPushButton;

namespace lio_sam_offline {

// Finds the scanner, records it, and says which file and settings to open afterwards.
class RecordDialog : public QDialog {
  Q_OBJECT
 public:
  // `search`: look on the network at once, and connect to what is there.
  explicit RecordDialog(const QString& folder, QWidget* parent = nullptr, bool search = true);
  ~RecordDialog() override;

  void connectTo(const QString& address);

  // After it was accepted.
  QString file() const { return file_; }
  QString model() const;  // settings, such as "ouster/os64"; empty if there are none for this scanner
  int columns() const { return sensor_ ? sensor_->format.columns : 0; }

 protected:
  void reject() override;

 private:
  template <class T>
  void inBackground(const QString& what, std::function<T()> work, std::function<void(T)> done);
  void search();
  void connected(const OusterInfo& sensor);
  void browse();
  void startOrStop();
  void startReceiving();
  void showStatus(const Received& so_far);
  void ended(const Received& all, const QString& problem);
  void say(const QString& text, bool problem = false);
  void update();
  QString newName() const;

  QString folder_, file_;
  QComboBox *address_, *place_;
  QLineEdit* name_;
  QLabel *scanner_, *status_;
  QPushButton *search_, *connect_, *browse_, *start_, *open_, *close_;
  std::optional<OusterInfo> sensor_;
  QThread thread_;
  OusterReceiver* receiver_ = nullptr;  // while recording
  bool busy_ = false, closing_ = false;
};

}  // namespace lio_sam_offline
