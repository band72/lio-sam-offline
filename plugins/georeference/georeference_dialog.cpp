#include "georeference_dialog.hpp"

#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QLabel>
#include <QPushButton>

namespace lio_sam_offline {

SystemDialog::SystemDialog(const QString& title, const QString& about, int epsg, Units units, const std::optional<Place>& place,
                           const QString& none, QWidget* parent)
    : QDialog(parent), form_(new QFormLayout(this)), picker_(new SystemPicker(epsg, place, none)), units_(new UnitsBox) {
  setWindowTitle(title);
  auto* text = new QLabel(about);
  text->setWordWrap(true);
  form_->addRow(text);
  form_->addRow("Coordinate system", picker_);
  units_->setObjectName("units");
  units_->setUnits(units);
  form_->addRow("Units", units_);
  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
  form_->addRow(buttons);
  connect(buttons, &QDialogButtonBox::accepted, this, &QDialog::accept);
  connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
  connect(picker_, &SystemPicker::changed, this,
          [this, ok = buttons->button(QDialogButtonBox::Ok)] { ok->setEnabled(picker_->epsg().has_value()); });
}

void SystemDialog::unitsFollowSystem(int epsg, Units units) {
  units_->setUnits(units);
  connect(picker_, &SystemPicker::changed, this, [this, epsg, units] {
    if (const auto chosen = picker_->epsg()) units_->setUnits(*chosen == epsg ? units : Units::System);
  });
}

void SystemDialog::hideUnits() {
  units_->hide();
  form_->labelForField(units_)->hide();
}

GeoreferenceDialog::GeoreferenceDialog(int epsg, Units units, const std::optional<Place>& place, const Eigen::Vector3d& antenna,
                                       QWidget* parent)
    : SystemDialog("Georeference with GPS",
                   "Turns and shifts the whole map to fit the recording's GPS. It is as accurate as the GPS: for better results, "
                   "use control points. Heights are above the WGS 84 ellipsoid, not sea level.",
                   epsg, units, place,
                   place
                       ? QString("Automatic: %1").arg(QString::fromStdString(crsName(utmZone(place->latitude, place->longitude))))
                       : "Automatic: UTM",
                   parent) {
  hideUnits();  // the system chosen says the unit
  const LengthUnit unit = unitOf(units, epsg);
  meters_ = unit.meters;
  const char* labels[] = {"Antenna x from lidar", "Antenna y from lidar", "Antenna z from lidar"};
  for (int i = 0; i < 3; ++i) {
    at_[i] = new QDoubleSpinBox;
    at_[i]->setRange(-100 / meters_, 100 / meters_);
    at_[i]->setDecimals(3);
    at_[i]->setSuffix(QString(" ") + unit.label);
    at_[i]->setValue(antenna[i] / meters_);
    start_[i] = antenna[i];
    at_[i]->setToolTip("Along the lidar's axes. Without it, heights are off by the antenna's height above the lidar.");
    form_->insertRow(form_->rowCount() - 1, labels[i], at_[i]);
  }
}

Eigen::Vector3d GeoreferenceDialog::antenna() const {
  Eigen::Vector3d out;
  for (int i = 0; i < 3; ++i) out[i] = fromBox(at_[i]->value(), start_[i], meters_, at_[i]->decimals());
  return out;
}

}  // namespace lio_sam_offline
