#pragma once
#include <QDialog>

class QTextBrowser;
class QUrl;

namespace lio_sam_offline {

// The user guide, docs/guide/, which is built into the program: no internet is needed to read it.
class HelpWindow : public QDialog {
  Q_OBJECT
 public:
  explicit HelpWindow(QWidget* parent = nullptr);
  void open(const QString& page);  // such as "settings.md" or "settings.md#lidar"

 private:
  void follow(const QUrl& link);
  void scrollTo(const QString& heading);
  QTextBrowser* text_;
};

}  // namespace lio_sam_offline
