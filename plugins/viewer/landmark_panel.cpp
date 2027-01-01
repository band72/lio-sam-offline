#include "landmark_panel.hpp"

#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QEvent>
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

namespace {
enum Column { kName, kPlaced, kError, kUse, kSurveyed, kHorizontal, kVertical, kColumns };
}

LandmarkPanel::LandmarkPanel(QWidget* parent) : QWidget(parent) {
  auto* column = new QVBoxLayout(this);
  table_ = new QTableWidget(0, kColumns);
  table_->setObjectName("landmarkTable");
  table_->setHorizontalHeaderLabels({"Name", "Placed", "Error (m)", "Use", "Surveyed", "H", "V"});
  table_->horizontalHeaderItem(kHorizontal)
      ->setToolTip("Horizontal: Adjust moves the map to the surveyed x and y of the ticked points");
  table_->horizontalHeaderItem(kVertical)->setToolTip(
      "Vertical: Adjust moves the map to the surveyed height of the ticked points");
  table_->setSelectionBehavior(QAbstractItemView::SelectRows);
  table_->setToolTip("Click a point to zoom to it. Double-click to change its coordinates.");
  table_->setSelectionMode(QAbstractItemView::SingleSelection);
  table_->setEditTriggers(QAbstractItemView::NoEditTriggers);
  table_->verticalHeader()->hide();
  table_->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
  table_->horizontalHeader()->setMinimumSectionSize(30);
  table_->horizontalHeader()->setStretchLastSection(false);  // it would cut the coordinates short
  // Shown before the coordinates, which are long: after them, the boxes would be out of sight.
  table_->horizontalHeader()->moveSection(kSurveyed, kVertical);
  column->addWidget(table_);

  const auto button = [this](const char* name, const QString& text, const QString& tip) {
    auto* b = new QPushButton(text);
    b->setObjectName(name);
    b->setToolTip(tip);
    return b;
  };
  place_ = button("placeLandmark", "Place landmark",
                  "Then click a point in the map. In the Top view it goes to the building corner or the center of the "
                  "pole that you click near; F3 turns that off.");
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
  whole_ =
      button("moveWhole", "Best fit map",
             "Last, after editing and correcting: shifts and turns the finished map as a whole onto the surveyed points, without "
             "bending it. The table then shows what is left at each point. Adjust map would bend it again.");
  auto* grid = new QGridLayout;
  grid->addWidget(place_, 0, 0);
  grid->addWidget(import_, 0, 1);
  grid->addWidget(edit_, 1, 0);
  grid->addWidget(remove_, 1, 1);
  grid->addWidget(check_, 2, 0);
  grid->addWidget(reset_, 2, 1);
  grid->addWidget(adjust_, 3, 0);
  grid->addWidget(whole_, 3, 1);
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
  connect(table_, &QTableWidget::itemChanged, this, [this](QTableWidgetItem* item) {
    if (item->column() != kHorizontal && item->column() != kVertical) return;
    const auto ticked = [&](int column) { return table_->item(item->row(), column)->checkState() == Qt::Checked; };
    emit correctionsChanged(item->row(), ticked(kHorizontal), ticked(kVertical));
  });
  connect(table_, &QTableWidget::cellDoubleClicked, this, [this](int row, int column) {
    if (usable_ && column != kHorizontal && column != kVertical) emit editRequested(row);
  });
  connect(remove_, &QPushButton::clicked, this, [this] { emit removeRequested(selected()); });
  connect(adjust_, &QPushButton::clicked, this, &LandmarkPanel::adjustRequested);
  connect(whole_, &QPushButton::clicked, this, &LandmarkPanel::moveWholeRequested);
  connect(reset_, &QPushButton::clicked, this, &LandmarkPanel::resetRequested);
  connect(check_, &QPushButton::clicked, this, [this](bool on) { emit checkToggled(selected(), on); });
  connect(table_, &QTableWidget::itemSelectionChanged, this, &LandmarkPanel::selectionChanged);
  // Not when show() fills the table: that blocks its signals.
  connect(table_, &QTableWidget::itemSelectionChanged, this, [this] {
    if (selected() >= 0) emit landmarkChosen(selected(), false);
  });
  connect(table_, &QTableWidget::cellClicked, this, [this](int row, int column) {
    if (row == beforePress_ && column != kHorizontal && column != kVertical) emit landmarkChosen(row, true);
  });
  table_->viewport()->installEventFilter(this);
}

bool LandmarkPanel::eventFilter(QObject* object, QEvent* event) {
  if (event->type() == QEvent::MouseButtonPress) beforePress_ = selected();
  if (event->type() == QEvent::MouseButtonDblClick) beforePress_ = -1;  // that edits it
  return QWidget::eventFilter(object, event);
}

void LandmarkPanel::selectionChanged() {
  const int row = selected();
  for (auto* b : {edit_, remove_, check_}) b->setEnabled(usable_ && row >= 0);
  check_->setChecked(row >= 0 && row < int(checks_.size()) && checks_[row]);
}

void LandmarkPanel::enableBoxes() {
  const QSignalBlocker quiet(table_);
  for (int row = 0; row < table_->rowCount(); ++row)
    for (const int column : {kHorizontal, kVertical}) {
      auto* box = table_->item(row, column);
      const bool on = usable_ && box->data(Qt::CheckStateRole).isValid();
      box->setFlags(Qt::ItemIsSelectable | Qt::ItemIsEnabled | (on ? Qt::ItemIsUserCheckable : Qt::NoItemFlags));
    }
}

int LandmarkPanel::selected() const {
  const auto rows = table_->selectionModel()->selectedRows();
  return rows.isEmpty() ? -1 : rows.first().row();
}

void LandmarkPanel::show(const Map& map, const std::vector<LandmarkError>& errors) {
  const int before = selected();
  const QSignalBlocker quiet(table_);  // only what the user ticks is a change
  checks_.clear();
  const LengthUnit unit = unitOf(map.units, map.epsg);
  const double meters = unit.meters;
  table_->horizontalHeaderItem(kError)->setText(QString("Error (%1)").arg(unit.label));
  table_->horizontalHeaderItem(kSurveyed)->setText(QString("Surveyed (%1)").arg(unit.label));
  for (const auto& l : map.landmarks) checks_.push_back(l.check);
  table_->clearSelection();
  table_->setRowCount(static_cast<int>(map.landmarks.size()));
  for (int row = 0; row < table_->rowCount(); ++row) {
    const auto& l = map.landmarks[row];
    QString error;
    if (const auto e = surveyError(map, l)) error = QString::number(*e / meters, 'f', 3);
    for (const auto& e : errors)
      if (e.name == l.name) error = QString("%1 → %2").arg(e.before / meters, 0, 'f', 2).arg(e.after / meters, 0, 'f', 3);
    const QString surveyed = l.surveyed ? QString("%1, %2, %3")
                                              .arg(l.surveyed->x() / meters, 0, 'f', 3)
                                              .arg(l.surveyed->y() / meters, 0, 'f', 3)
                                              .arg(l.hasHeight ? QString::number(l.surveyed->z() / meters, 'f', 3) : "–")
                                        : "–";
    const QString placed = l.seen.empty() ? "no" : l.seen.size() == 1 ? "yes" : QString("%1 times").arg(l.seen.size());
    const QString cells[] = {QString::fromStdString(l.name), placed, error, l.surveyed ? (l.check ? "check" : "control") : "–",
                             surveyed};
    for (int c = 0; c <= kSurveyed; ++c) table_->setItem(row, c, new QTableWidgetItem(cells[c]));
    if (const auto off = surveyOffset(map, l))
      table_->item(row, kError)
          ->setToolTip(QString("Horizontal %1 %2").arg(off->head<2>().norm() / meters, 0, 'f', 3).arg(unit.label) +
                       (l.horizontal ? "" : ", not counted") +
                       (!l.hasHeight ? QString()
                                     : QString("\nHeight %1 %2").arg(off->z() / meters, 0, 'f', 3).arg(unit.label) +
                                           (l.vertical ? "" : ", not counted")));
    const auto box = [&](int column, bool known, bool on) {
      auto* item = new QTableWidgetItem(known ? "" : "–");
      if (known) item->setCheckState(on ? Qt::Checked : Qt::Unchecked);
      item->setToolTip(
          !l.surveyed ? "This point has no surveyed coordinates"
          : !known    ? "This point has no surveyed height"
                      : table_->horizontalHeaderItem(column)->toolTip() +
                         ".\nWith neither H nor V, the point is only a check. Press Adjust map again after changing this.");
      table_->setItem(row, column, item);
    };
    box(kHorizontal, l.surveyed.has_value(), correctsHorizontal(l));
    box(kVertical, l.surveyed && l.hasHeight, correctsHeight(l));
  }
  enableBoxes();
  if (before >= 0 && before < table_->rowCount()) table_->selectRow(before);
  selectionChanged();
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
  enableBoxes();
  adjust_->setEnabled(usable && canAdjust);
  whole_->setEnabled(usable && canAdjust);
  reset_->setEnabled(usable && canReset);
  hint_->setText(!hint.isEmpty() ? hint
                 : usable        ? "Place at least two landmarks with surveyed coordinates; five or more spread along "
                                   "the path work best. Or place one landmark twice where drift shows it twice."
                                 : "");
}

bool LandmarkPanel::placing() const { return place_->isEnabled() && place_->isChecked(); }
void LandmarkPanel::stopPlacing() { place_->setChecked(false); }

std::optional<LandmarkEntry> askLandmark(QWidget* parent, const std::vector<Landmark>& existing, const Landmark* fixedName,
                                         const LengthUnit& unit, bool mayState) {
  QDialog dialog(parent);
  dialog.setWindowTitle(fixedName ? "Edit landmark" : "Place landmark");
  auto* form = new QFormLayout(&dialog);
  auto* name = new QComboBox;
  name->setEditable(true);
  name->addItem("");
  for (const auto& l : existing) name->addItem(QString::fromStdString(l.name));
  name->setToolTip("Choose an existing name if this is the same object seen again");
  form->addRow("Name", name);
  QComboBox* units = nullptr;
  if (mayState) {
    units = new QComboBox;
    units->setObjectName("landmarkUnits");
    units->addItems({"meters", "US survey feet"});
    units->setCurrentIndex(unit.meters == 1 ? 0 : 1);
    units->setToolTip("Of the surveyed coordinates. The map is then in this unit");
    form->addRow("Units", units);
  }
  LengthUnit typed = unit;
  QLineEdit* fields[3];
  const char* labels[] = {"Surveyed x (easting)", "Surveyed y (northing)", "Surveyed z (height)"};
  const char* names[] = {"surveyedX", "surveyedY", "surveyedZ"};
  for (int i = 0; i < 3; ++i) {
    fields[i] = new QLineEdit;
    fields[i]->setPlaceholderText("optional");
    fields[i]->setObjectName(names[i]);
    form->addRow(QString("%1, %2").arg(labels[i], unit.label), fields[i]);
  }
  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
  form->addRow(buttons);
  const auto read = [&]() -> std::optional<LandmarkEntry> {  // nothing while the entry is incomplete
    LandmarkEntry entry{name->currentText().trimmed(), {}, true, {}};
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
    entry.surveyed = p * typed.meters;
    if (units) entry.units = units->currentIndex() == 0 ? Units::Meters : Units::UsSurveyFeet;
    return entry;
  };
  const auto fill = [&](const QString& chosen) {  // show what is already known about a landmark
    for (const auto& l : existing)
      if (l.surveyed && QString::fromStdString(l.name) == chosen.trimmed())
        for (int i = 0; i < 3; ++i)
          fields[i]->setText(i < 2 || l.hasHeight ? QString::number((*l.surveyed)[i] / typed.meters, 'f', 4) : "");
  };
  const auto check = [&] { buttons->button(QDialogButtonBox::Ok)->setEnabled(read().has_value()); };
  QObject::connect(name, &QComboBox::currentTextChanged, &dialog, [&](const QString& t) { fill(t), check(); });
  for (auto* f : fields) QObject::connect(f, &QLineEdit::textChanged, &dialog, check);
  QObject::connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
  QObject::connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
  if (units)  // the numbers typed stay; what they count in changes
    QObject::connect(units, QOverload<int>::of(&QComboBox::currentIndexChanged), &dialog, [&](int index) {
      typed = unitOf(index == 0 ? Units::Meters : Units::UsSurveyFeet, 0);
      for (int i = 0; i < 3; ++i)
        if (auto* label = qobject_cast<QLabel*>(form->labelForField(fields[i])))
          label->setText(QString("%1, %2").arg(labels[i], typed.label));
    });
  if (fixedName) {
    name->setCurrentText(QString::fromStdString(fixedName->name));
    name->setEnabled(false);
  }
  check();
  return dialog.exec() == QDialog::Accepted ? read() : std::nullopt;
}

}  // namespace lio_sam_offline
