#include "localize_las_dialog.hpp"

#include <QCheckBox>
#include <QDialogButtonBox>
#include <QHeaderView>
#include <QLabel>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QTableWidget>
#include <QVBoxLayout>
#include <algorithm>

namespace lio_sam_offline {

LasLocalizeDialog::LasLocalizeDialog(const QString& las, const LasFrame& frame, QWidget* parent)
    : QDialog(parent), las_(las), frame_(frame) {
  setObjectName("lasLocalizeDialog");
  setWindowTitle("Localize LAS or LAZ file");
  setAttribute(Qt::WA_DeleteOnClose);
  auto* column = new QVBoxLayout(this);
  auto* about = new QLabel(QString("1. Load the coordinates that points must have, in %1, the file's unit.  2. Click each "
                                   "point in the map.  3. Save a new file. With Snap on, a building corner or pole gives its "
                                   "foot, at ground height. Select a row to pick it again; double-click it to look there.")
                               .arg(lasUnit(frame).name));
  about->setWordWrap(true);
  column->addWidget(about);
  auto* load = new QPushButton("Load coordinates…");
  load->setObjectName("lasLoad");
  column->addWidget(load);
  table_ = new QTableWidget(0, 7);
  table_->setObjectName("lasPoints");
  table_->setHorizontalHeaderLabels({"Point", "x in file", "y in file", "z in file", "To x", "To y", "To z"});
  table_->setEditTriggers(QAbstractItemView::NoEditTriggers);
  table_->setSelectionBehavior(QAbstractItemView::SelectRows);
  table_->setSelectionMode(QAbstractItemView::SingleSelection);
  table_->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
  table_->verticalHeader()->hide();
  table_->setMaximumHeight(200);  // the report needs the room
  column->addWidget(table_);
  scale_ = new QCheckBox("Also scale horizontally (needs 3 points)");
  scale_->setObjectName("lasScale");
  column->addWidget(scale_);
  report_ = new QPlainTextEdit;
  report_->setObjectName("lasReport");
  report_->setReadOnly(true);
  QFont fixed("monospace");  // for the columns of the residuals
  fixed.setStyleHint(QFont::TypeWriter);
  report_->setFont(fixed);
  report_->setMinimumHeight(260);
  column->addWidget(report_);
  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Close);
  save_ = buttons->addButton("Save new file…", QDialogButtonBox::ActionRole);
  save_->setObjectName("lasSave");
  column->addWidget(buttons);
  connect(load, &QPushButton::clicked, this, &LasLocalizeDialog::loadAsked);
  connect(save_, &QPushButton::clicked, this, &LasLocalizeDialog::saveAsked);
  connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::close);
  connect(scale_, &QCheckBox::toggled, this, [this] { refresh(); });
  connect(table_, &QTableWidget::cellDoubleClicked, this, [this](int row, int) {
    const auto name = targets_.at(std::size_t(row)).name;
    for (const auto& l : picked_)
      if (l.name == name) emit lookAsked(*l.surveyed);
  });
  resize(760, 700);  // wide enough for the residuals
  refresh();
}

void LasLocalizeDialog::loadTargets(const QString& path) {
  std::vector<Landmark> read;
  try {
    for (auto& l : readLasPoints(path.toStdString(), frame_))
      if (l.surveyed) read.push_back(std::move(l));
    if (read.empty()) throw std::runtime_error("no point in it has coordinates");
  } catch (const std::exception& e) {
    report_->setPlainText(QString::fromUtf8(e.what()));
    return;
  }
  targets_ = std::move(read);
  targetsPath_ = path;
  picked_.clear();
  table_->setRowCount(int(targets_.size()));
  refresh();
  table_->setCurrentCell(0, 0);
}

bool LasLocalizeDialog::waiting() const { return table_->currentRow() >= 0; }
bool LasLocalizeDialog::scale() const { return scale_->isChecked(); }

void LasLocalizeDialog::picked(const Eigen::Vector3d& full) {
  const int row = table_->currentRow();
  if (row < 0) return;
  Landmark l;
  l.name = targets_.at(std::size_t(row)).name;
  l.surveyed = full;
  const auto named = [&](const std::string& name) {
    return std::find_if(picked_.begin(), picked_.end(), [&](const Landmark& o) { return o.name == name; });
  };
  if (const auto old = named(l.name); old != picked_.end())
    *old = l;
  else
    picked_.push_back(l);
  refresh();
  // On to the next one without a place; when there is none, a click is for looking again.
  for (std::size_t i = 0; i < targets_.size(); ++i) {
    if (named(targets_[i].name) != picked_.end()) continue;
    table_->setCurrentCell(int(i), 0);
    return;
  }
  table_->setCurrentCell(-1, -1);
  table_->clearSelection();
}

std::string LasLocalizeDialog::picks() const {
  std::string out = "name,x,y,z\n";
  for (const auto& l : picked_) {
    const auto& at = *l.surveyed;
    out += l.name + "," + QString::number(at.x() / frame_.horizontal, 'f', 4).toStdString() + "," +
           QString::number(at.y() / frame_.horizontal, 'f', 4).toStdString() + "," +
           QString::number(at.z() / frame_.vertical, 'f', 4).toStdString() + "\n";
  }
  return out;
}

void LasLocalizeDialog::refresh() {
  const Eigen::Vector3d unit(frame_.horizontal, frame_.horizontal, frame_.vertical);
  for (std::size_t i = 0; i < targets_.size(); ++i) {
    const Landmark& t = targets_[i];
    const Landmark* now = nullptr;
    for (const auto& l : picked_)
      if (l.name == t.name) now = &l;
    const auto cell = [&](int column, const QString& text) { table_->setItem(int(i), column, new QTableWidgetItem(text)); };
    cell(0, QString::fromStdString(t.name) + (t.check ? " (check)" : ""));
    for (int k = 0; k < 3; ++k) {
      cell(1 + k, now ? QString::number((*now->surveyed)[k] / unit[k], 'f', 3) : QString());
      cell(4 + k, k == 2 && !t.hasHeight ? QString("-") : QString::number((*t.surveyed)[k] / unit[k], 'f', 3));
    }
  }
  save_->setEnabled(false);
  if (targets_.empty()) {
    report_->setPlainText("Load a CSV file with name,x,y,z for each point: where it must be.");
    return;
  }
  try {
    LocalizePlan plan;
    std::vector<std::string> notes;
    plan.solution = solveLocalization(lasPoints(picked_, targets_, "the map: not picked", notes), scale(), lasUnit(frame_));
    plan.solution.notes.insert(plan.solution.notes.end(), notes.begin(), notes.end());
    report_->setPlainText(QString::fromStdString(describeLocalization(plan, lasUnit(frame_))));
    save_->setEnabled(true);
  } catch (const std::exception& e) {
    report_->setPlainText(QString::fromUtf8(e.what()));
  }
}

}  // namespace lio_sam_offline
