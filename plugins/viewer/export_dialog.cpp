#include "export_dialog.hpp"

#include "coordinates.hpp"

#include <QCheckBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QGridLayout>
#include <QLabel>
#include <QLocale>
#include <QPushButton>
#include <cmath>

namespace lio_sam_offline {

ExportDialog::ExportDialog(const Map& map, QWidget* parent) : QDialog(parent) {
  setWindowTitle("Elevations to export");
  const ElevationRange all = elevationsOf(map);
  const LengthUnit unit = unitOf(map.units, map.epsg);
  auto* grid = new QGridLayout(this);
  auto* about = new QLabel(QString("The map's elevations run from %1 to %2 %4. %3\nThe map itself stays as it is.")
                               .arg(all.low, 0, 'f', 2)
                               .arg(all.high, 0, 'f', 2)
                               .arg(map.origin ? "" : "0 is where the recording began.", unit.name));
  about->setWordWrap(true);
  grid->addWidget(about, 0, 0, 1, 4);
  const auto row = [&](int at, const QString& name, const QString& label, const QString& tip) {
    Row r{new QCheckBox(label), new QDoubleSpinBox, new QDoubleSpinBox};
    r.on->setObjectName(name);
    r.on->setToolTip(tip);
    grid->addWidget(r.on, at, 0);
    grid->addWidget(new QLabel("to"), at, 2);
    for (auto* box : {r.low, r.high}) {
      box->setObjectName(name + (box == r.low ? "Low" : "High"));
      box->setRange(-1e6, 1e6);
      box->setDecimals(2);
      box->setSuffix(QString(" ") + unit.label);
      box->setValue(box == r.low ? std::floor(all.low) : std::ceil(all.high));
      box->setEnabled(false);
      connect(r.on, &QCheckBox::toggled, box, &QWidget::setEnabled);
      grid->addWidget(box, at, box == r.low ? 1 : 3);
    }
    return r;
  };
  only_ = row(1, "onlyZ", "Keep only from", "Clips the map: everything above and below is left out.");
  without_ = row(2, "withoutZ", "Leave out from", "Cuts a layer out of the map, such as a ceiling.");
  auto* count = new QLabel;
  count->setObjectName("count");
  grid->addWidget(count, 3, 0, 1, 4);
  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
  grid->addWidget(buttons, 4, 0, 1, 4);
  connect(buttons, &QDialogButtonBox::accepted, this, &QDialog::accept);
  connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);

  const auto update = [this, &map, count, ok = buttons->button(QDialogButtonBox::Ok)] {
    const ElevationFilter f = filter();
    bool good = true;
    for (const auto& r : {f.only, f.without}) good = good && !(r && r->low > r->high);
    const std::size_t left = good ? pointsLeft(map, f) : 0;
    const QLocale l;
    count->setText(!good ? "The first elevation must not be above the second."
                         : l.toString(qulonglong(left)) + " of " + l.toString(qulonglong(map.cloud->size())) + " points");
    ok->setEnabled(left > 0);
  };
  for (const auto& r : {only_, without_}) {
    connect(r.on, &QCheckBox::toggled, this, update);
    for (auto* box : {r.low, r.high}) connect(box, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, update);
  }
  update();
}

std::optional<ElevationRange> ExportDialog::range(const Row& r) const {
  if (!r.on->isChecked()) return std::nullopt;
  return ElevationRange{r.low->value(), r.high->value()};
}

ElevationFilter ExportDialog::filter() const { return {range(only_), range(without_)}; }

}  // namespace lio_sam_offline
