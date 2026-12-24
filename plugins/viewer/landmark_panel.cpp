#include "landmark_panel.hpp"

#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QFormLayout>
#include <QGridLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QPushButton>
#include <QTableWidget>
#include <QVBoxLayout>
#include <cmath>

namespace lio_sam_offline {

LandmarkPanel::LandmarkPanel(QWidget* parent) : QWidget(parent) {
  auto* column = new QVBoxLayout(this);
  table_ = new QTableWidget(0, 5);
  table_->setObjectName("landmarkTable");
  table_->setHorizontalHeaderLabels({"Name", "Placed", "Error (m)", "Use", "Surveyed"});
  table_->setSelectionBehavior(QAbstractItemView::SelectRows);
  table_->setSelectionMode(QAbstractItemView::SingleSelection);
  table_->setEditTriggers(QAbstractItemView::NoEditTriggers);
  table_->verticalHeader()->hide();
  table_->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
  table_->horizontalHeader()->setStretchLastSection(true);
  column->addWidget(table_);

  const auto button = [this](const char* name, const QString& text, const QString& tip) {
    auto* b = new QPushButton(text);
    b->setObjectName(name);
    b->setToolTip(tip);
    return b;
  };
  place_ = button("placeLandmark", "Place landmark", "Then click a point in the map. Dragging still turns the view.");
  place_->setCheckable(true);
  import_ = button("importLandmarks", "Import CSV…",
                   "Surveyed coordinates, one per line: name,x,y,z. Leave out z if the height is not known. You choose their "
                   "coordinate system and units next.");
  edit_ = button("editLandmark", "Edit…", "Change the surveyed coordinates");
  remove_ = button("removeLandmark", "Remove", "Remove the selected landmark");
  check_ = button("checkOnly", "Check only",
                  "Adjust ignores a check point, so its error shows how accurate the map really is. Press Adjust map again after "
                  "changing this.");
  check_->setCheckable(true);
  adjust_ = button("adjust", "Adjust map", "Bend the path so that landmarks meet their surveyed coordinates");
  reset_ = button("reset", "Reset", "Go back to the map as opened. Landmarks are kept.");
  auto* grid = new QGridLayout;
  grid->addWidget(place_, 0, 0);
  grid->addWidget(import_, 0, 1);
  grid->addWidget(edit_, 1, 0);
  grid->addWidget(remove_, 1, 1);
  grid->addWidget(check_, 2, 0, 1, 2);
  grid->addWidget(adjust_, 3, 0);
  grid->addWidget(reset_, 3, 1);
  column->addLayout(grid);
  hint_ = new QLabel;
  hint_->setObjectName("landmarkHint");
  hint_->setWordWrap(true);
  column->addWidget(hint_);
  advice_ = new QListWidget;
  advice_->setObjectName("advice");
  advice_->setWordWrap(true);
  advice_->setMaximumHeight(130);
  advice_->setToolTip("Double-click to look at the place");
  advice_->hide();
  column->addWidget(advice_);
  connect(advice_, &QListWidget::itemDoubleClicked, this, [this](QListWidgetItem* item) {
    if (item->data(Qt::UserRole).isValid()) emit placeRequested(item->data(Qt::UserRole).toInt());
  });
  connect(place_, &QPushButton::toggled, this, &LandmarkPanel::placingToggled);
  setMinimumWidth(280);

  connect(import_, &QPushButton::clicked, this, &LandmarkPanel::importRequested);
  connect(edit_, &QPushButton::clicked, this, [this] { emit editRequested(selected()); });
  connect(table_, &QTableWidget::cellDoubleClicked, this, [this](int row) {
    if (usable_) emit editRequested(row);
  });
  connect(remove_, &QPushButton::clicked, this, [this] { emit removeRequested(selected()); });
  connect(adjust_, &QPushButton::clicked, this, &LandmarkPanel::adjustRequested);
  connect(reset_, &QPushButton::clicked, this, &LandmarkPanel::resetRequested);
  connect(check_, &QPushButton::clicked, this, [this](bool on) { emit checkToggled(selected(), on); });
  connect(table_, &QTableWidget::itemSelectionChanged, this, &LandmarkPanel::selectionChanged);
}

void LandmarkPanel::selectionChanged() {
  const int row = selected();
  for (auto* b : {edit_, remove_, check_}) b->setEnabled(usable_ && row >= 0);
  check_->setChecked(row >= 0 && row < int(checks_.size()) && checks_[row]);
}

int LandmarkPanel::selected() const {
  const auto rows = table_->selectionModel()->selectedRows();
  return rows.isEmpty() ? -1 : rows.first().row();
}

void LandmarkPanel::show(const Map& map, const std::vector<LandmarkError>& errors) {
  const int before = selected();
  checks_.clear();
  const LengthUnit unit = unitOf(map.units, map.epsg);
  const double metres = unit.metres;
  table_->horizontalHeaderItem(2)->setText(QString("Error (%1)").arg(unit.label));
  table_->horizontalHeaderItem(4)->setText(QString("Surveyed (%1)").arg(unit.label));
  for (const auto& l : map.landmarks) checks_.push_back(l.check);
  table_->clearSelection();
  table_->setRowCount(static_cast<int>(map.landmarks.size()));
  for (int row = 0; row < table_->rowCount(); ++row) {
    const auto& l = map.landmarks[row];
    QString error;
    if (const auto e = surveyError(map, l)) error = QString::number(*e / metres, 'f', 3);
    for (const auto& e : errors)
      if (e.name == l.name) error = QString("%1 → %2").arg(e.before / metres, 0, 'f', 2).arg(e.after / metres, 0, 'f', 3);
    const QString surveyed = l.surveyed ? QString("%1, %2, %3")
                                              .arg(l.surveyed->x() / metres, 0, 'f', 3)
                                              .arg(l.surveyed->y() / metres, 0, 'f', 3)
                                              .arg(l.hasHeight ? QString::number(l.surveyed->z() / metres, 'f', 3) : "–")
                                        : "–";
    const QString placed = l.seen.empty() ? "no" : l.seen.size() == 1 ? "yes" : QString("%1 times").arg(l.seen.size());
    const QString cells[] = {QString::fromStdString(l.name), placed, error, l.surveyed ? (l.check ? "check" : "control") : "–",
                             surveyed};
    for (int c = 0; c < 5; ++c) table_->setItem(row, c, new QTableWidgetItem(cells[c]));
  }
  if (before >= 0 && before < table_->rowCount()) table_->selectRow(before);
}

void LandmarkPanel::showAdvice(const std::vector<Advice>& advice) {
  advice_->clear();
  for (const auto& a : advice) {
    auto* item = new QListWidgetItem(QString::fromStdString(a.text), advice_);
    if (a.keyframe) item->setData(Qt::UserRole, int(*a.keyframe));
  }
  advice_->setVisible(!advice.empty());
}

void LandmarkPanel::setState(bool usable, bool canAdjust, bool canReset, const QString& hint) {
  usable_ = usable;
  for (auto* b : {place_, import_}) b->setEnabled(usable);
  selectionChanged();
  adjust_->setEnabled(usable && canAdjust);
  reset_->setEnabled(usable && canReset);
  hint_->setText(!hint.isEmpty() ? hint
                 : usable        ? "Place at least two landmarks with surveyed coordinates; five or more spread along "
                                   "the path work best. Or place one landmark twice where drift shows it twice."
                                 : "");
}

bool LandmarkPanel::placing() const { return place_->isEnabled() && place_->isChecked(); }
void LandmarkPanel::stopPlacing() { place_->setChecked(false); }

std::optional<LandmarkEntry> askLandmark(QWidget* parent, const std::vector<Landmark>& existing, const Landmark* fixedName,
                                         const LengthUnit& unit) {
  QDialog dialog(parent);
  dialog.setWindowTitle(fixedName ? "Edit landmark" : "Place landmark");
  auto* form = new QFormLayout(&dialog);
  auto* name = new QComboBox;
  name->setEditable(true);
  name->addItem("");
  for (const auto& l : existing) name->addItem(QString::fromStdString(l.name));
  name->setToolTip("Choose an existing name if this is the same object seen again");
  form->addRow("Name", name);
  QLineEdit* fields[3];
  const char* labels[] = {"Surveyed x (easting)", "Surveyed y (northing)", "Surveyed z (height)"};
  for (int i = 0; i < 3; ++i) {
    fields[i] = new QLineEdit;
    fields[i]->setPlaceholderText("optional");
    form->addRow(QString("%1, %2").arg(labels[i], unit.label), fields[i]);
  }
  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
  form->addRow(buttons);
  const auto read = [&]() -> std::optional<LandmarkEntry> {  // nothing while the entry is incomplete
    LandmarkEntry entry{name->currentText().trimmed(), {}, true};
    try {
      checkLandmarkName(entry.name.toStdString());
    } catch (const std::exception&) {
      return std::nullopt;
    }
    if (fields[0]->text().isEmpty() && fields[1]->text().isEmpty() && fields[2]->text().isEmpty()) return entry;
    Eigen::Vector3d p = Eigen::Vector3d::Zero();
    entry.hasHeight = !fields[2]->text().trimmed().isEmpty();
    for (int i = 0; i < (entry.hasHeight ? 3 : 2); ++i) {
      bool ok = false;
      p[i] = fields[i]->text().trimmed().toDouble(&ok);
      if (!ok || !std::isfinite(p[i])) return std::nullopt;
    }
    entry.surveyed = p * unit.metres;
    return entry;
  };
  const auto fill = [&](const QString& chosen) {  // show what is already known about a landmark
    for (const auto& l : existing)
      if (l.surveyed && QString::fromStdString(l.name) == chosen.trimmed())
        for (int i = 0; i < 3; ++i)
          fields[i]->setText(i < 2 || l.hasHeight ? QString::number((*l.surveyed)[i] / unit.metres, 'f', 4) : "");
  };
  const auto check = [&] { buttons->button(QDialogButtonBox::Ok)->setEnabled(read().has_value()); };
  QObject::connect(name, &QComboBox::currentTextChanged, &dialog, [&](const QString& t) { fill(t), check(); });
  for (auto* f : fields) QObject::connect(f, &QLineEdit::textChanged, &dialog, check);
  QObject::connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
  QObject::connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
  if (fixedName) {
    name->setCurrentText(QString::fromStdString(fixedName->name));
    name->setEnabled(false);
  }
  check();
  return dialog.exec() == QDialog::Accepted ? read() : std::nullopt;
}

}  // namespace lio_sam_offline
