#include "system_picker.hpp"

#include <QAbstractItemView>
#include <QCheckBox>
#include <QComboBox>
#include <QCompleter>
#include <QLabel>
#include <QLineEdit>
#include <QSignalBlocker>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>

namespace lio_sam_offline {

UnitsBox::UnitsBox(QWidget* parent) : QWidget(parent), box_(new QComboBox) {
  auto* row = new QVBoxLayout(this);
  row->setContentsMargins(0, 0, 0, 0);
  row->addWidget(box_);
  box_->addItem("Those of the coordinate system", int(Units::System));
  box_->addItem("Metres", int(Units::Metres));
  box_->addItem("US survey feet", int(Units::UsSurveyFeet));
  box_->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
  box_->setMinimumContentsLength(14);
  connect(box_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this] { emit changed(units()); });
}

Units UnitsBox::units() const { return static_cast<Units>(box_->currentData().toInt()); }

void UnitsBox::setUnits(Units units) {
  const QSignalBlocker quiet(box_);
  box_->setCurrentIndex(box_->findData(int(units)));
}

SystemPicker::SystemPicker(int epsg, const std::optional<Place>& place, const QString& none, QWidget* parent)
    : QWidget(parent), place_(place), none_(none), start_(epsg), list_(new QComboBox), near_(new QCheckBox), about_(new QLabel) {
  auto* column = new QVBoxLayout(this);
  column->setContentsMargins(0, 0, 0, 0);
  list_->setObjectName("system");
  list_->setEditable(true);
  list_->setInsertPolicy(QComboBox::NoInsert);
  list_->setMaxVisibleItems(20);
  list_->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
  list_->setMinimumContentsLength(54);
  list_->setToolTip("Choose from the list, or type part of a name or an EPSG code");
  list_->completer()->setCompletionMode(QCompleter::PopupCompletion);
  list_->completer()->setFilterMode(Qt::MatchContains);
  list_->completer()->setCaseSensitivity(Qt::CaseInsensitive);
  near_->setObjectName("near");
  near_->setText("Only systems made for this place");
  near_->setToolTip("The place comes from the recording's GPS");
  about_->setObjectName("aboutSystem");
  about_->setWordWrap(true);
  about_->setFixedHeight(3 * about_->fontMetrics().lineSpacing() + 4);
  about_->setAlignment(Qt::AlignTop);
  column->addWidget(list_);
  column->addWidget(near_);
  column->addWidget(about_);
  near_->setVisible(place_.has_value());
  near_->setChecked(place_.has_value());
  fill();
  connect(near_, &QCheckBox::toggled, this, [this] {
    start_ = this->epsg().value_or(0);
    fill();
    emit changed();
  });
  connect(list_, QOverload<int>::of(&QComboBox::activated), this, [this] { list_->lineEdit()->setCursorPosition(0); });
  connect(list_, &QComboBox::currentTextChanged, this, [this] {
    describe();
    emit changed();
  });
  connect(list_->completer(), QOverload<const QString&>::of(&QCompleter::activated), this,
          [this](const QString& text) { list_->setCurrentIndex(list_->findText(text)); });
}

void SystemPicker::fill() {
  std::vector<const CoordinateSystem*> shown;
  bool listed = start_ == 0;
  for (const auto& s : coordinateSystems()) {
    if (near_->isChecked() && place_ && !s.covers(place_->latitude, place_->longitude) && s.epsg != start_) continue;
    shown.push_back(&s);
    listed = listed || s.epsg == start_;
  }
  if (near_->isChecked()) {  // those made for a small area first: a state's or country's own
    const auto size = [](const CoordinateSystem* s) {
      return (s->north - s->south) * (s->east - s->west + (s->east < s->west ? 360 : 0));
    };
    std::stable_sort(shown.begin(), shown.end(), [&](const auto* a, const auto* b) { return size(a) < size(b); });
  }
  const QSignalBlocker quiet(list_);
  list_->clear();
  list_->addItem(none_, 0);
  if (!listed) list_->addItem(QString("%1  ·  EPSG:%2").arg(QString::fromStdString(crsName(start_))).arg(start_), start_);
  for (const auto* s : shown)
    list_->addItem(
        QString("%1  ·  %2  ·  EPSG:%3").arg(QString::fromStdString(s->name), s->feet ? "US survey feet" : "metres").arg(s->epsg),
        s->epsg);
  list_->setCurrentIndex(std::max(0, list_->findData(start_)));
  list_->view()->setMinimumWidth(list_->view()->sizeHintForColumn(0) + 30);
  list_->lineEdit()->setCursorPosition(0);
  describe();
}

std::optional<int> SystemPicker::epsg() const {
  const QString text = list_->currentText().trimmed();
  if (text.isEmpty()) return 0;
  if (const int at = list_->findText(text, Qt::MatchFixedString); at >= 0) return list_->itemData(at).toInt();
  // A code typed in full counts too, whether listed or not.
  bool ok = false;
  const int code = QString(text).remove("EPSG:", Qt::CaseInsensitive).toInt(&ok);
  if (!ok || code <= 0) return std::nullopt;
  try {
    crsName(code);
    return code;
  } catch (const std::exception&) {
    return std::nullopt;
  }
}

void SystemPicker::describe() {
  const auto chosen = epsg();
  if (!chosen) {
    const QString text = list_->currentText().trimmed().remove("EPSG:", Qt::CaseInsensitive);
    QString why = "Choose one from the list.";
    bool ok = false;
    if (const int code = text.toInt(&ok); ok && text.size() >= 4) try {
        crsName(code);
      } catch (const std::exception& e) {
        why = e.what();
      }
    return about_->setText(why);
  }
  about_->clear();
  for (const auto& s : coordinateSystems())
    if (s.epsg == *chosen)
      about_->setText(
          QString("In %1. For: %2").arg(s.feet ? "US survey feet" : "metres", QString::fromStdString(s.area).left(110)));
}

}  // namespace lio_sam_offline
