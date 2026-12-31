#include "measure_panel.hpp"

#include <QApplication>
#include <QCheckBox>
#include <QClipboard>
#include <QComboBox>
#include <QFormLayout>
#include <QHeaderView>
#include <QLabel>
#include <QPushButton>
#include <QSignalBlocker>
#include <QStandardItemModel>
#include <QTableWidget>
#include <QVBoxLayout>

namespace lio_sam_offline {

MeasurePanel::MeasurePanel(QWidget* parent) : QWidget(parent) {
  auto* column = new QVBoxLayout(this);
  auto* form = new QFormLayout;
  kind_ = new QComboBox;
  kind_->setObjectName("measureKind");
  kind_->addItems({"Distance", "Path", "Area"});
  unit_ = new QComboBox;
  unit_->setObjectName("measureUnit");
  unit_->addItems({"Metres", "Feet"});
  unit_->setToolTip("Only for measuring. The map and its files keep their unit. Feet are US survey feet.");
  form->addRow("Measure", kind_);
  form->addRow("In", unit_);
  column->addLayout(form);
  snap_ = new QCheckBox("Snap to corners and centres (F3)");
  snap_->setObjectName("measureSnap");
  snap_->setChecked(true);
  snap_->setToolTip(
      "To building corners, the centre of poles and other round things, landmarks, and walls.\nOff: exactly where you click.");
  connect(snap_, &QCheckBox::toggled, this, &MeasurePanel::snapsToggled);
  column->addWidget(snap_);
  hint_ = new QLabel;
  hint_->setWordWrap(true);
  column->addWidget(hint_);
  now_ = new QLabel;
  now_->setObjectName("measureNow");
  now_->setWordWrap(true);
  now_->setTextInteractionFlags(Qt::TextSelectableByMouse);
  column->addWidget(now_);
  list_ = new QTableWidget(0, 2);
  list_->setObjectName("measureList");
  list_->setHorizontalHeaderLabels({"Measurement", "Result"});
  list_->horizontalHeader()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
  list_->horizontalHeader()->setStretchLastSection(true);
  list_->verticalHeader()->hide();
  list_->setEditTriggers(QAbstractItemView::NoEditTriggers);
  list_->setSelectionMode(QAbstractItemView::NoSelection);
  list_->setFocusPolicy(Qt::NoFocus);
  list_->setMinimumHeight(110);
  column->addWidget(list_);
  const auto button = [&](const char* name, const QString& text, const QString& tip) {
    auto* b = new QPushButton(text);
    b->setObjectName(name);
    b->setToolTip(tip);
    return b;
  };
  finish_ = button("measureFinish", "Finish", "End this path or area (Enter, or click its last place again)");
  remove_ = button("measureRemove", "Remove last", "Remove the last place, or the last measurement (Backspace)");
  copy_ = button("measureCopy", "Copy", "Copy all measurements with their coordinates, to paste into a spreadsheet");
  clear_ = button("measureClear", "Clear all", "Remove all measurements");
  auto* close = button("measureClose", "Close", "Stop measuring (Esc). The measurements stay until the map changes.");
  auto* grid = new QGridLayout;
  grid->addWidget(finish_, 0, 0);
  grid->addWidget(remove_, 0, 1);
  grid->addWidget(copy_, 1, 0);
  grid->addWidget(clear_, 1, 1);
  grid->addWidget(close, 2, 0, 1, 2);
  column->addLayout(grid);
  column->addStretch();

  connect(kind_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this] {
    finish();
    refresh();
  });
  connect(unit_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &MeasurePanel::refresh);
  connect(finish_, &QPushButton::clicked, this, &MeasurePanel::finish);
  connect(remove_, &QPushButton::clicked, this, &MeasurePanel::removeLast);
  connect(clear_, &QPushButton::clicked, this, &MeasurePanel::clear);
  connect(copy_, &QPushButton::clicked, this, [this] { QApplication::clipboard()->setText(table()); });
  connect(close, &QPushButton::clicked, this, &MeasurePanel::closeRequested);
  refresh();
}

MeasureKind MeasurePanel::kind() const { return static_cast<MeasureKind>(kind_->currentIndex()); }
void MeasurePanel::setSnaps(bool on) {
  const QSignalBlocker quiet(snap_);
  snap_->setChecked(on);
}
LengthUnit MeasurePanel::unit() const { return unitOf(unit_->currentIndex() == 1 ? Units::UsSurveyFeet : Units::Metres, 0); }
void MeasurePanel::setFeet(bool feet) { unit_->setCurrentIndex(feet ? 1 : 0); }

void MeasurePanel::setOrigin(const std::optional<Eigen::Vector3d>& origin) {
  origin_ = origin;
  refresh();
}

QString MeasurePanel::table() const {
  auto done = all_;
  if (measuring()) done.pop_back();
  const Eigen::Vector3d origin = origin_.value_or(Eigen::Vector3d::Zero());
  return QString::fromStdString(measurementTable(done, origin.head<2>(), unit(), origin.z()));
}

void MeasurePanel::setSolid(bool on) {
  finish();
  solid_ = on;
  auto* area = static_cast<QStandardItemModel*>(kind_->model())->item(int(MeasureKind::Area));
  area->setEnabled(!on);
  if (on && kind() == MeasureKind::Area) kind_->setCurrentIndex(int(MeasureKind::Distance));
  refresh();
}

void MeasurePanel::add(const Eigen::Vector2d& at, std::optional<double> height) {
  if (!measuring()) all_.push_back({kind(), {}, false});
  auto& m = all_.back();
  cursor_.reset();
  // In 3D, places above each other differ.
  const bool again = !m.at.empty() && m.at.back() == at && (!height || m.height.back() == *height);
  if (again || (m.kind == MeasureKind::Area && m.at.size() > 2 && m.at.front() == at)) {
    // The same place again ends a path, and the first one closes an area.
    if (m.kind != MeasureKind::Distance) finish();
    return;
  }
  m.at.push_back(at);
  if (height) m.height.push_back(*height);
  if (m.kind == MeasureKind::Distance && m.at.size() == 2) m.done = true;
  refresh();
}

void MeasurePanel::finish() {
  if (!measuring()) return;
  auto& m = all_.back();
  m.at.size() < (m.kind == MeasureKind::Area ? 3u : 2u) ? all_.pop_back() : void(m.done = true);
  cursor_.reset();
  refresh();
}

void MeasurePanel::removeLast() {
  if (all_.empty()) return;
  if (measuring()) {
    all_.back().at.pop_back();
    if (!all_.back().height.empty()) all_.back().height.pop_back();
  }
  if (!measuring() || all_.back().at.empty()) all_.pop_back();
  cursor_.reset();
  refresh();
}

void MeasurePanel::clear() {
  all_.clear();
  cursor_.reset();
  refresh();
}

void MeasurePanel::point(const std::optional<Eigen::Vector2d>& cursor, std::optional<double> height) {
  cursor_ = cursor;
  cursorHeight_ = height;
  refresh();
}

QString MeasurePanel::describe(const Measurement& m) const {
  const auto u = unit();
  const auto length = [&](double metres) { return QString::fromStdString(lengthText(metres, u)); };
  if (m.kind == MeasureKind::Area) {
    if (crossesItself(m)) return "Outline crosses itself";
    return QString::fromStdString(areaText(areaOf(m), u)) + "\nAround it " + length(lengthOf(m));
  }
  QString text = length(lengthOf(m));
  const bool path = m.kind == MeasureKind::Path && m.at.size() > 2;
  if (path) text += QString("\nin %1 legs").arg(m.at.size() - 1);
  if (!m.height.empty() && m.at.size() > 1) {
    const double rise = riseOf(m);
    text += "\nHorizontal " + length(horizontalOf(m)) + "\nHeight " + (rise < 0 ? "" : "+") + length(rise);
  }
  if (path || !origin_ || m.at.size() < 2) return text;
  const Eigen::Vector2d way = (m.at.back() - m.at.front()) / u.metres;
  return text + QString("\nAzimuth %1°\nE %2, N %3")
                    .arg(azimuth(m.at.front(), m.at.back()), 0, 'f', 2)
                    .arg(way.x(), 0, 'f', 2)
                    .arg(way.y(), 0, 'f', 2);
}

void MeasurePanel::refresh() {
  const bool open = measuring();
  const char* hints[] = {"Click two places in the map. Drag moves the view, the wheel zooms.",
                         "Click along the path. Click its last place again, or press Enter, to end it.",
                         "Click the corners. Click the first or last one again, or press Enter, to close it."};
  hint_->setText(solid_ && kind() == MeasureKind::Distance ? "Click two places. Drag turns the view, the wheel zooms."
                                                           : hints[int(kind())]);
  Measurement now = open ? all_.back() : Measurement{};
  if (open && cursor_) {
    now.at.push_back(*cursor_);
    if (!now.height.empty()) now.height.push_back(cursorHeight_.value_or(now.height.back()));
  }
  now_->setVisible(open && now.at.size() > 1);
  if (open) now_->setText("<b>" + describe(now).replace("\n", "<br>") + "</b>");
  const int done = int(all_.size()) - open;
  list_->setRowCount(done);
  for (int i = 0; i < done; ++i) {
    const char* names[] = {"Distance", "Path", "Area"};
    const QString name = QString(names[int(all_[i].kind)]) + (all_[i].height.empty() ? "" : " 3D");
    list_->setItem(i, 0, new QTableWidgetItem(QString("%1  %2").arg(i + 1).arg(name)));
    list_->setItem(i, 1, new QTableWidgetItem(describe(all_[i])));
    list_->resizeRowToContents(i);
  }
  finish_->setEnabled(open && kind() != MeasureKind::Distance);
  remove_->setEnabled(!all_.empty());
  clear_->setEnabled(!all_.empty());
  copy_->setEnabled(done > 0);
  emit changed();
}

}  // namespace lio_sam_offline
