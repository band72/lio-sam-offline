#include "trajectory_dialogs.hpp"
#include "map_unit.hpp"

#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLocale>
#include <QRadioButton>

namespace lio_sam_offline {
namespace {

QString aboutTrack(const QString& name, const Track& t) {
  const QLocale l;
  QString text = QString("<b>%1</b>: %2 positions").arg(name.toHtmlEscaped(), l.toString(qulonglong(t.points.size())));
  if (t.points.size() > 1) {
    const double span = t.points.back().time - t.points.front().time;
    if (span > 0)
      text += QString(" over %1 s, %2 per second").arg(span, 0, 'f', 0).arg(double(t.points.size() - 1) / span, 0, 'g', 3);
  }
  text += t.attitude ? ", with roll, pitch and heading" : ", without roll, pitch and heading";
  text += t.points.front().sigma.any() ? ", with their accuracy." : ", without their accuracy.";
  for (const auto& n : t.notes) text += "<br>" + QString::fromStdString(n).toHtmlEscaped();
  return text;
}

QDialogButtonBox* addButtons(QDialog* dialog, QFormLayout* form) {
  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
  form->addRow(buttons);
  QObject::connect(buttons, &QDialogButtonBox::accepted, dialog, &QDialog::accept);
  QObject::connect(buttons, &QDialogButtonBox::rejected, dialog, &QDialog::reject);
  return buttons;
}

}  // namespace

ReferenceDialog::ReferenceDialog(const QString& name, const Track& track, const Map& map, const ReferenceSettings& last,
                                 QWidget* parent)
    : SystemDialog("Reference trajectory", aboutTrack(name, track), track.frame == Track::Places ? 0 : map.epsg, last.file.units,
                   std::nullopt, "Unknown: compare the shape only", parent),
      places_(track.frame == Track::Places) {
  if (places_ || track.frame == Track::Grid) {  // the file says where it is
    for (QWidget* w : {static_cast<QWidget*>(picker_), static_cast<QWidget*>(units_)}) {
      form_->labelForField(w)->hide();
      w->hide();
    }
  }
  const auto add = [&](const QString& label, QWidget* w) { form_->insertRow(form_->rowCount() - 1, label, w); };
  clock_ = new QComboBox;
  clock_->setObjectName("clock");
  clock_->addItem("Unix time, UTC", int(Clock::Unix));
  clock_->addItem("GPS seconds of the week", int(Clock::GpsWeek));
  clock_->addItem("UTC seconds of the week", int(Clock::UtcWeek));
  clock_->addItem("GPS seconds since 1980", int(Clock::GpsEpoch));
  clock_->setCurrentIndex(clock_->findData(int(track.clock)));
  clock_->setToolTip("What the times in the file count. The program converts them to the recording's.");
  clock_->setEnabled(!track.clockKnown);
  add("Times are", clock_);

  offset_ = new QDoubleSpinBox;
  offset_->setObjectName("timeOffset");
  offset_->setRange(-1e9, 1e9);
  offset_->setDecimals(3);
  offset_->setSuffix(" s");
  offset_->setValue(last.timeOffset);
  offset_->setToolTip("Added to the times in the file, if the recording's clock was off");
  find_ = new QCheckBox("Find it by comparing the shapes, up to 40 s");
  find_->setObjectName("findOffset");
  find_->setChecked(last.findOffset);
  offset_->setEnabled(!last.findOffset);
  connect(find_, &QCheckBox::toggled, offset_, &QWidget::setDisabled);
  add("Time offset", offset_);
  add("", find_);

  const LengthUnit shown = unitOf(map.units, map.epsg);
  meters_ = shown.meters;
  const char* labels[] = {"Its point: x from lidar", "Its point: y from lidar", "Its point: z from lidar"};
  for (int i = 0; i < 3; ++i) {
    at_[i] = new QDoubleSpinBox;
    at_[i]->setObjectName(QString("lever%1").arg(i));
    at_[i]->setRange(-100 / meters_, 100 / meters_);
    at_[i]->setDecimals(3);
    at_[i]->setSuffix(QString(" ") + shown.label);
    at_[i]->setValue(last.lever[i] / meters_);
    lever_[i] = last.lever[i];
    at_[i]->setToolTip(
        "Which point on the vehicle the file gives the positions of, such as the GNSS antenna or the IMU, along the lidar's axes "
        "(x forward, y left, z up)");
    add(labels[i], at_[i]);
  }
}

ReferenceSettings ReferenceDialog::settings() const {
  ReferenceSettings s;
  if (!places_) s.file.epsg = epsg(), s.file.units = units();
  s.file.clock = Clock(clock_->currentData().toInt());
  for (int i = 0; i < 3; ++i) s.lever[i] = fromBox(at_[i]->value(), lever_[i], meters_, at_[i]->decimals());
  s.findOffset = find_->isChecked();
  s.timeOffset = s.findOffset ? 0 : offset_->value();
  return s;
}

CorrectDialog::CorrectDialog(const Track& reference, const Comparison* comparison, bool placed, const LengthUnit& unit,
                             QWidget* parent)
    : QDialog(parent), unit_(unit.meters) {
  setWindowTitle("Correct the path");
  auto* form = new QFormLayout(this);
  QString text =
      "Bends the path to the reference, as far as its accuracy asks for. In between, and where it has gaps, the scans keep the shape. "
      "Positions that contradict the rest are left out, and surveyed control points count as well.";
  if (!placed) text += "<br><br>The map has no coordinates yet, so it is georeferenced with the reference first.";
  if (comparison)
    text += QString("<br><br>Now the path is %1 %3 from it horizontally and %2 %3 in height (RMSE).")
                .arg(comparison->horizontal.rmse / unit.meters, 0, 'f', 3)
                .arg(comparison->height.rmse / unit.meters, 0, 'f', 3)
                .arg(unit.label);
  auto* about = new QLabel(text);
  about->setWordWrap(true);
  about->setMinimumWidth(420);
  form->addRow(about);
  const bool known = !reference.points.empty() && reference.points.front().sigma.any();
  const bool graded = !reference.points.empty() && reference.points.front().quality != 0;
  own_ = new QRadioButton(known    ? "As the file says"
                          : graded ? "Usual for each position's kind of solution"
                                   : "Usual for GPS without corrections: " +
                                         QString::fromStdString(lengthText(2, unit, unit.meters == 1 ? 0 : 1)));
  own_->setObjectName("sigmaOwn");
  typed_ = new QRadioButton("One standard deviation is");
  typed_->setObjectName("sigmaTyped");
  (known || graded ? own_ : typed_)->setChecked(true);
  sigma_ = new QDoubleSpinBox;
  sigma_->setObjectName("sigma");
  sigma_->setDecimals(3);
  sigma_->setRange(0.005 / unit_, 100 / unit_);
  sigma_->setSingleStep(0.01);
  sigma_->setValue(0.05 / unit_);
  sigma_->setSuffix(QString(" ") + unit.label);
  sigma_->setEnabled(typed_->isChecked());
  connect(typed_, &QRadioButton::toggled, sigma_, &QWidget::setEnabled);
  auto* row = new QHBoxLayout;
  row->addWidget(typed_);
  row->addWidget(sigma_);
  form->addRow("Its accuracy", own_);
  form->addRow("", row);
  addButtons(this, form);
}
double CorrectDialog::sigma() const { return typed_->isChecked() ? sigma_->value() * unit_ : 0; }

PathExportDialog::PathExportDialog(const Map& map, const QString& path, QWidget* parent) : QDialog(parent) {
  setWindowTitle("Export trajectory");
  auto* form = new QFormLayout(this);
  const QLocale l;
  keyframes_ =
      new QRadioButton(QString("Keyframes: the %1 the map is made of").arg(l.toString(qulonglong(map.trajectory.size()))));
  keyframes_->setObjectName("keyframes");
  scans_ = new QRadioButton(map.scans.empty() ? QString("Every scan: this map did not record them; process the bag again")
                                              : QString("Every scan: %1").arg(l.toString(qulonglong(map.scans.size() + 1))));
  scans_->setObjectName("scans");
  scans_->setEnabled(!map.scans.empty());
  fixed_ = new QRadioButton("Per second:");
  fixed_->setObjectName("fixed");
  fixed_->setToolTip("At even times, interpolated between " + QString(map.scans.empty() ? "keyframes" : "scans") +
                     ", for programs that ask for it");
  (map.scans.empty() ? keyframes_ : scans_)->setChecked(true);
  rate_ = new QDoubleSpinBox;
  rate_->setObjectName("rate");
  rate_->setRange(0.1, 1000);
  rate_->setDecimals(1);
  rate_->setValue(100);
  rate_->setEnabled(false);
  connect(fixed_, &QRadioButton::toggled, rate_, &QWidget::setEnabled);
  form->addRow("Positions", keyframes_);
  form->addRow("", scans_);
  auto* row = new QHBoxLayout;
  row->addWidget(fixed_);
  row->addWidget(rate_, 1);
  form->addRow("", row);
  const bool line = drawsLine(path.toStdString());
  const LengthUnit unit = unitOf(map.units, map.epsg);
  const double apart =
      map.trajectory.empty() ? 0 : (map.trajectory.back().position - map.trajectory.front().position).norm() / unit.meters;
  closed_ = new QCheckBox(
      line ? QString("Close it: draw a line of %1 %2 from the end back to the start").arg(apart, 0, 'f', 2).arg(unit.label)
           : QString("Close it: only for DXF, KML and GeoJSON"));
  closed_->setObjectName("closed");
  closed_->setEnabled(line);
  closed_->setToolTip("Only in this drawing. The map and the measured path stay as they are.");
  form->addRow("Outline", closed_);
  addButtons(this, form);
}
bool PathExportDialog::closed() const { return closed_->isChecked(); }
Sampling PathExportDialog::sampling() const {
  if (scans_->isChecked()) return {Sampling::EveryScan, 0};
  if (fixed_->isChecked()) return {Sampling::FixedRate, rate_->value()};
  return {};
}

}  // namespace lio_sam_offline
