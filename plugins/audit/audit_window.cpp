#include "audit_window.hpp"

#include <QApplication>
#include <QClipboard>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QSettings>
#include <QTableWidget>
#include <QVBoxLayout>
#include <algorithm>
#include <map>

namespace lio_sam_offline {
namespace {

QString numbers(const std::vector<std::size_t>& steps) {
  QStringList out;
  for (const auto n : steps) out << QString::number(n);
  return (steps.size() == 1 ? "step " : "steps ") + out.join(", ");
}

}  // namespace

QString operatorName() {
  return QSettings(QSettings::IniFormat, QSettings::UserScope, "lio-sam-offline", "viewer").value("audit/name").toString();
}
void setOperatorName(const QString& name) {
  QSettings(QSettings::IniFormat, QSettings::UserScope, "lio-sam-offline", "viewer").setValue("audit/name", name.trimmed());
}

ReasonBar::ReasonBar(QWidget* parent) : QToolBar("Reason for an edit", parent) {
  setObjectName("reasonBar");
  setMovable(false);
  toggleViewAction()->setVisible(false);
  what_ = new QLabel;
  why_ = new QLineEdit;
  why_->setObjectName("editReason");
  why_->setPlaceholderText("Why was the path changed by hand? For example: double floor at the ramp, drift between CP3 and CP4");
  why_->setToolTip("Goes into the audit trail of the map. Several edits in a row can have one reason.");
  auto* keep = new QPushButton("Keep reason");
  keep->setObjectName("keepReason");
  keep->setEnabled(false);
  auto* later = new QPushButton("Later");
  later->setObjectName("laterReason");
  later->setToolTip("Tools → Audit trail… lists the edits that have no reason yet.");
  addWidget(what_), addWidget(why_), addWidget(keep), addWidget(later);
  const auto give = [this] {
    const QString text = why_->text().trimmed();
    if (text.isEmpty()) return;
    why_->clear();
    emit given(text, steps_);
  };
  connect(why_, &QLineEdit::textChanged, keep, [keep](const QString& t) { keep->setEnabled(!t.trimmed().isEmpty()); });
  connect(why_, &QLineEdit::returnPressed, this, give);
  connect(keep, &QPushButton::clicked, this, give);
  connect(later, &QPushButton::clicked, this, [this] { hide(); });
  hide();
}

void ReasonBar::ask(const std::vector<std::size_t>& steps) {
  steps_ = steps;
  what_->setText(" Edited by hand, " + numbers(steps) + ": ");
  setVisible(!steps.empty());
}

AuditWindow::AuditWindow(QWidget* parent) : QDialog(parent) {
  setObjectName("auditWindow");
  setWindowTitle("Audit trail");
  auto* all = new QVBoxLayout(this);
  auto* about = new QLabel(
      "Every step that changed this map. Steps cannot be changed or removed; undoing is a step too. The trail is saved with the map.");
  about->setWordWrap(true);
  all->addWidget(about);
  state_ = new QLabel;
  state_->setObjectName("auditState");
  state_->setWordWrap(true);
  all->addWidget(state_);
  steps_ = new QTableWidget(0, 5);
  steps_->setObjectName("auditSteps");
  steps_->setHorizontalHeaderLabels({"Step", "Time (UTC)", "What", "Details", "Reason"});
  steps_->verticalHeader()->hide();
  steps_->setEditTriggers(QAbstractItemView::NoEditTriggers);
  steps_->setSelectionBehavior(QAbstractItemView::SelectRows);
  steps_->setWordWrap(false);
  steps_->horizontalHeader()->setSectionResizeMode(3, QHeaderView::Stretch);
  all->addWidget(steps_, 1);
  details_ = new QPlainTextEdit;
  details_->setObjectName("auditDetails");
  details_->setReadOnly(true);
  details_->setFixedHeight(100);
  details_->setPlaceholderText("Choose a step to read all of it");
  all->addWidget(details_);

  auto* why = new QHBoxLayout;
  reason_ = new QLineEdit;
  reason_->setObjectName("auditReason");
  reason_->setPlaceholderText("Choose steps above and type the reason, or a note about them");
  give_ = new QPushButton("Add reason");
  give_->setObjectName("auditGive");
  why->addWidget(reason_, 1), why->addWidget(give_);
  all->addLayout(why);

  auto* form = new QFormLayout;
  name_ = new QLineEdit(operatorName());
  name_->setObjectName("auditName");
  name_->setPlaceholderText("Goes with the login into each step from now on");
  form->addRow("Your name", name_);
  auto* print = new QHBoxLayout;
  fingerprint_ = new QLineEdit;
  fingerprint_->setObjectName("auditFingerprint");
  fingerprint_->setReadOnly(true);
  fingerprint_->setToolTip(
      "Keep this elsewhere too, for example in the signed report or a message to the client. It shows later that the trail up to "
      "here was not written anew.");
  auto* copy = new QPushButton("Copy");
  print->addWidget(fingerprint_, 1), print->addWidget(copy);
  form->addRow("Fingerprint", print);
  all->addLayout(form);

  files_ = new QLabel;
  files_->setObjectName("auditFiles");
  files_->setWordWrap(true);
  all->addWidget(files_);
  auto* row = new QHBoxLayout;
  check_ = new QPushButton("Check saved files");
  check_->setObjectName("auditCheck");
  check_->setToolTip("Whether the files in the map folder are still those that the program saved. Large maps take a while.");
  export_ = new QPushButton("Export…");
  export_->setObjectName("auditExport");
  auto* close = new QPushButton("Close");
  row->addWidget(check_), row->addStretch(1), row->addWidget(export_), row->addWidget(close);
  all->addLayout(row);
  for (auto* b : {give_, copy, check_, export_, close}) b->setAutoDefault(false);

  connect(steps_, &QTableWidget::itemSelectionChanged, this, [this] {
    updateButtons();
    const auto rows = chosen();
    details_->setPlainText(rows.size() == 1 ? steps_->item(int(rows[0]) - 1, 3)->text() : "");
  });
  connect(reason_, &QLineEdit::textChanged, this, &AuditWindow::updateButtons);
  const auto give = [this] {
    if (!give_->isEnabled()) return;
    const QString text = reason_->text().trimmed();
    const auto steps = chosen();
    reason_->clear();
    emit reasonGiven(text, steps);
  };
  connect(give_, &QPushButton::clicked, this, give);
  connect(reason_, &QLineEdit::returnPressed, this, give);
  connect(name_, &QLineEdit::editingFinished, this, [this] { setOperatorName(name_->text()); });
  connect(copy, &QPushButton::clicked, this, [this] { QApplication::clipboard()->setText(fingerprint_->text()); });
  connect(check_, &QPushButton::clicked, this, &AuditWindow::checkAsked);
  connect(export_, &QPushButton::clicked, this, &AuditWindow::exportAsked);
  connect(close, &QPushButton::clicked, this, &QDialog::close);
  resize(1050, 640);
}

std::vector<std::size_t> AuditWindow::chosen() const {
  std::vector<std::size_t> out;
  for (const auto& i : steps_->selectionModel()->selectedRows()) out.push_back(std::size_t(i.row()) + 1);
  std::sort(out.begin(), out.end());
  return out;
}

void AuditWindow::updateButtons() { give_->setEnabled(!reason_->text().trimmed().isEmpty() && !chosen().empty()); }

void AuditWindow::show(const AuditTrail& trail, bool saved, const LengthUnit& unit) {
  const auto steps = trail.steps();
  std::map<std::size_t, QString> reasons, undone;
  for (const auto& s : steps)
    for (const auto n : s.about) {
      if (s.step == "undo") undone[n] = QString(" (undone in step %1)").arg(s.number);
      if (s.step == "reason") reasons[n] += (reasons[n].isEmpty() ? "" : "; ") + QString::fromStdString(s.reason);
    }
  const auto open = withoutReason(trail);
  steps_->clearSelection();
  steps_->setRowCount(int(steps.size()));
  for (int row = 0; row < int(steps.size()); ++row) {
    const auto& s = steps[std::size_t(row)];
    const std::size_t number = std::size_t(row) + 1;
    QString why = QString::fromStdString(s.reason);
    if (reasons.count(number)) why += (why.isEmpty() ? "" : "; ") + reasons[number];
    const bool missing = std::find(open.begin(), open.end(), number) != open.end();
    if (missing) why = "None yet";
    QString details = QString::fromStdString(s.details);
    if (s.step == "reason" || s.step == "undo") {
      QStringList about;
      for (const auto n : s.about) about << QString::number(n);
      details = "Step " + about.join(", ") + (details.isEmpty() ? "" : ". " + details);
    }
    if (s.step == "export" || s.step == "seal") {
      QStringList names;
      for (const auto& f : s.files) names << QString::fromStdString(f.name);
      details = names.join(", ") + ". " + details;
    }
    if (!s.horizontal.empty())
      details += QString(". Positions %1 to %2 moved by at most %3 %5 horizontally, %4 %5 in height")
                     .arg(QString::fromStdString(s.from), QString::fromStdString(s.to),
                          QString::fromStdString(moveIn(s.horizontal, unit)), QString::fromStdString(moveIn(s.height, unit)),
                          unit.label);
    if (!s.points.empty()) details += ". " + QString::fromStdString(s.points);
    const QString cells[] = {QString::number(number), QString::fromStdString(s.time).replace('T', ' ').remove('Z'),
                             QString::fromStdString(titleOf(s)) + undone[number], details, why};
    for (int column = 0; column < 5; ++column) {
      auto* item = new QTableWidgetItem(cells[column]);
      item->setToolTip("<qt>" + cells[column].left(3000).toHtmlEscaped() + "</qt>");
      if (missing && column == 4) {
        QFont bold = item->font();
        bold.setBold(true);
        item->setFont(bold);
      }
      steps_->setItem(row, column, item);
    }
  }
  for (const int column : {0, 1, 2, 4}) steps_->resizeColumnToContents(column);
  steps_->setColumnWidth(4, std::min(steps_->columnWidth(4), 220));
  steps_->scrollToBottom();
  const auto problems = checkTrail(trail);
  QString text = problems.empty() ? "The chain of steps is whole." : "";
  for (const auto& p : problems) text += "<b>" + QString::fromStdString(p).toHtmlEscaped() + "</b> ";
  if (!saved) text += " The last steps are not saved yet.";
  if (!open.empty())
    text += QString(" %1 by hand without a reason: %2.")
                .arg(open.size() == 1 ? "One edit" : QString("%1 edits").arg(open.size()), numbers(open));
  state_->setText(text);
  fingerprint_->setText(QString::fromStdString(trail.fingerprint()));
  files_->clear();
  check_->setEnabled(saved);
  export_->setEnabled(!steps.empty());
  updateButtons();
}

void AuditWindow::setFileCheck(const std::vector<std::string>& problems) {
  QString text = problems.empty() ? "The files in the map folder are those that the program saved." : "";
  for (const auto& p : problems) text += "<b>" + QString::fromStdString(p).toHtmlEscaped() + "</b> ";
  files_->setText(text);
}

}  // namespace lio_sam_offline
