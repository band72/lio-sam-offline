#include "rebuild_dialog.hpp"

#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLocale>
#include <QPushButton>
#include <QRadioButton>
#include <QSignalBlocker>
#include <QVBoxLayout>
#include <cmath>

namespace lio_sam_offline {

RebuildDialog::RebuildDialog(const Map& map, const QString& recording, const BagSummary& bag, QWidget* parent)
    : QDialog(parent), unit_(unitOf(map.units, map.epsg)), recorded_(bag.points) {
  setWindowTitle("Rebuild from recording");
  const QLocale l(QLocale::English);
  auto* column = new QVBoxLayout(this);
  auto* intro = new QLabel(
      QString("Reads %1 again and puts its points where the path is now, with all your corrections. The path, "
              "landmarks and adjustment stay as they are. The result is a new project; this one stays.\n\n"
              "This map has %2 points, the recording %3.")
          .arg(recording, l.toString(qulonglong(map.cloud ? map.cloud->size() : 0)), l.toString(qulonglong(bag.points))));
  intro->setWordWrap(true);
  column->addWidget(intro);

  auto* form = new QFormLayout;
  usual_ = new QComboBox;
  usual_->setObjectName("thinning");
  const bool feet = unit_.meters != 1;
  usual_->addItem("None: keep every point", 0.0);
  const std::pair<double, const char*> steps[] = {{feet ? 0.05 : 0.01, "very dense"},
                                                  {feet ? 0.1 : 0.02, "dense"},
                                                  {feet ? 0.2 : 0.05, "usual"},
                                                  {feet ? 0.5 : 0.1, "light"},
                                                  {feet ? 1.0 : 0.2, "very light"}};
  for (const auto& [step, name] : steps)
    usual_->addItem(QString("One point every %1 %2: %3").arg(step, 0, 'f', 2).arg(unit_.label, name), step);
  usual_->addItem("Another spacing", -1.0);
  spacing_ = new QDoubleSpinBox;
  spacing_->setObjectName("spacing");
  spacing_->setDecimals(3);
  spacing_->setRange(std::ceil(kFinestSpacing / unit_.meters * 1000) / 1000, std::floor(100 / unit_.meters));
  spacing_->setSingleStep(0.01);
  spacing_->setSuffix(QString(" ") + unit_.label);
  spacing_->setToolTip(
      "The space is divided into cubes with sides this long. In each, the point that was measured from closest by stays.");
  auto* row = new QHBoxLayout;
  row->addWidget(usual_, 1);
  row->addWidget(spacing_);
  form->addRow("Thinning:", row);
  every_ = new QRadioButton("Every scan that has a place on the path");
  every_->setObjectName("everyScan");
  keyframes_ = new QRadioButton(QString("Keyframes only: %1 scans. Quicker, with fewer points").arg(map.trajectory.size()));
  keyframes_->setObjectName("keyframesOnly");
  every_->setChecked(true);
  form->addRow("Scans:", every_);
  form->addRow("", keyframes_);
  column->addLayout(form);
  about_ = new QLabel;
  about_->setObjectName("rebuildAbout");
  about_->setWordWrap(true);
  column->addWidget(about_);
  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
  buttons->button(QDialogButtonBox::Ok)->setText("Choose folder…");
  column->addWidget(buttons);
  connect(buttons, &QDialogButtonBox::accepted, this, &QDialog::accept);
  connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);

  connect(usual_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this] {
    if (const double step = usual_->currentData().toDouble(); step > 0) {
      const QSignalBlocker quiet(spacing_);
      spacing_->setValue(step);
    }
    update();
  });
  connect(spacing_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this](double v) {
    int same = usual_->count() - 1;
    for (int i = 1; i < usual_->count() - 1; ++i)
      if (std::abs(usual_->itemData(i).toDouble() - v) < 1e-9) same = i;
    const QSignalBlocker quiet(usual_);
    usual_->setCurrentIndex(same);
    update();
  });
  connect(every_, &QRadioButton::toggled, this, [this] { update(); });
  usual_->setCurrentIndex(3);
  update();
}

void RebuildDialog::update() {
  const bool all = usual_->currentIndex() == 0;
  spacing_->setEnabled(!all);
  const double gigabytes = double(recorded_) * 160 / 1e9;
  about_->setText(!all ? "Smaller spacings show more detail and make larger files. Rebuild again at any time to try another."
                  : every_->isChecked()
                      ? QString("Up to %1 points. That can take %2 GB of memory, and make the viewer and other programs slow.")
                            .arg(QLocale(QLocale::English).toString(qulonglong(recorded_)))
                            .arg(std::max(1.0, std::ceil(gigabytes)), 0, 'f', 0)
                      : "Every point of the keyframes' scans.");
  // Wrapped texts do not tell the window how high they are.
  setFixedWidth(620);
  setMinimumHeight(layout()->heightForWidth(620));
}

RebuildOptions RebuildDialog::options() const {
  RebuildOptions o;
  o.spacing = usual_->currentIndex() == 0 ? 0 : std::max(spacing_->value() * unit_.meters, kFinestSpacing);
  o.everyScan = every_->isChecked();
  return o;
}

}  // namespace lio_sam_offline
