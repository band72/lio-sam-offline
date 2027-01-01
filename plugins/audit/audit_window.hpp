#pragma once
#include <QDialog>
#include <QToolBar>

#include "lio_sam_offline/audit.hpp"

class QLabel;
class QLineEdit;
class QPlainTextEdit;
class QPushButton;
class QTableWidget;

namespace lio_sam_offline {

// The name that goes with the login in the audit trail. Kept for the next start.
QString operatorName();
void setOperatorName(const QString& name);

// Asks, without being in the way, why the path was edited by hand.
class ReasonBar : public QToolBar {
  Q_OBJECT
 public:
  explicit ReasonBar(QWidget* parent);
  void ask(const std::vector<std::size_t>& steps);  // none: goes away

 signals:
  void given(const QString& reason, const std::vector<std::size_t>& steps);

 private:
  QLabel* what_;
  QLineEdit* why_;
  std::vector<std::size_t> steps_;
};

// Shows the trail of the open map.
class AuditWindow : public QDialog {
  Q_OBJECT
 public:
  explicit AuditWindow(QWidget* parent);
  void show(const AuditTrail& trail, bool saved, const LengthUnit& unit = LengthUnit{1, "m", "meters"});
  void setFileCheck(const std::vector<std::string>& problems);

 signals:
  void reasonGiven(const QString& reason, const std::vector<std::size_t>& steps);
  void checkAsked();
  void exportAsked();

 private:
  std::vector<std::size_t> chosen() const;
  void updateButtons();
  QLabel *state_, *files_;
  QTableWidget* steps_;
  QPlainTextEdit* details_;
  QLineEdit *name_, *reason_, *fingerprint_;
  QPushButton *give_, *check_, *export_;
};

}  // namespace lio_sam_offline
