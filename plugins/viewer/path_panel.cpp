#include "path_panel.hpp"

#include <QDoubleSpinBox>
#include <QGridLayout>
#include <QLabel>
#include <QPushButton>
#include <QVBoxLayout>
#include <cmath>

namespace lio_sam_offline {

PathPanel::PathPanel(QWidget* parent) : QWidget(parent) {
  auto* column = new QVBoxLayout(this);
  const auto button = [this](const char* name, const QString& text, const QString& tip) {
    auto* b = new QPushButton(text);
    b->setObjectName(name);
    b->setToolTip(tip);
    return b;
  };
  select_ = button("selectStretch", "Select stretch", "Then click the path at both ends of the part to edit");
  select_->setCheckable(true);
  clear_ = button("clearSelection", "Clear", "Select nothing");
  move_ = button("moveStretch", "Move", "Move and turn the stretch by these amounts");
  delete_ = button("deleteStretch", "Delete stretch", "Remove this part of the path and its map points");
  smooth_ = button("smoothStretch", "Smooth", "Take jitter out of the stretch. Bends that are longer than this stay.");
  info_ = new QLabel;
  info_->setObjectName("pathInfo");
  info_->setWordWrap(true);

  auto* grid = new QGridLayout;
  grid->addWidget(select_, 0, 0, 1, 2);
  grid->addWidget(clear_, 0, 2, 1, 2);
  grid->addWidget(info_, 1, 0, 1, 4);
  const auto number = [&](const char* name, const QString& label, int row, int col, double limit, int decimals, double step) {
    auto* box = new QDoubleSpinBox;
    box->setObjectName(name);
    box->setRange(-limit, limit);
    box->setDecimals(decimals);
    box->setSingleStep(step);
    auto* named = new QLabel(label);
    named->setObjectName(QString(name) + "Label");
    grid->addWidget(named, row, col);
    grid->addWidget(box, row, col + 1);
    return box;
  };
  const char* shifts[] = {"shiftX", "shiftY", "shiftZ"};
  const char* turns[] = {"turnX", "turnY", "turnZ"};
  const char* shiftLabels[] = {"X (m)", "Y (m)", "Z (m)"};
  const char* turnLabels[] = {"Tilt X (°)", "Tilt Y (°)", "Heading (°)"};
  for (int i = 0; i < 3; ++i) {
    shift_[i] = number(shifts[i], shiftLabels[i], 2 + i, 0, 10000, 3, 0.05);
    turn_[i] = number(turns[i], turnLabels[i], 2 + i, 2, 180, 3, 0.1);
  }
  fade_ = number("fade", "Blend (m)", 5, 0, 1000, 1, 1);
  fade_->setMinimum(0);
  fade_->setValue(10);
  fade_->setToolTip("The change fades out over this much path on each side, so there is no jump");
  grid->addWidget(move_, 6, 0, 1, 2);
  grid->addWidget(delete_, 6, 2, 1, 2);
  smoothOver_ = number("smoothOver", "Over (m)", 7, 0, 1000, 1, 1);
  smoothOver_->setMinimum(0.5);
  smoothOver_->setValue(5);
  grid->addWidget(smooth_, 7, 2, 1, 2);
  column->addLayout(grid);
  const char* lengths[] = {"shiftXLabel", "shiftYLabel", "shiftZLabel", "fadeLabel", "smoothOverLabel"};
  for (int i = 0; i < 5; ++i) lengths_[i] = findChild<QLabel*>(lengths[i]);

  connect(select_, &QPushButton::toggled, this, &PathPanel::selectingToggled);
  connect(clear_, &QPushButton::clicked, this, &PathPanel::clearRequested);
  connect(move_, &QPushButton::clicked, this, &PathPanel::moveRequested);
  connect(delete_, &QPushButton::clicked, this, &PathPanel::deleteRequested);
  connect(smooth_, &QPushButton::clicked, this, &PathPanel::smoothRequested);
}

bool PathPanel::selecting() const { return select_->isEnabled() && select_->isChecked(); }
void PathPanel::stopSelecting() { select_->setChecked(false); }

void PathPanel::setState(bool usable, bool selected, bool flat, const QString& info) {
  select_->setEnabled(usable);
  for (auto* w : {clear_, move_, delete_}) w->setEnabled(usable && selected);
  // Smoothing changes heights and tilt too, which 2D leaves alone.
  for (auto* w : std::initializer_list<QWidget*>{smooth_, smoothOver_}) w->setEnabled(usable && selected && !flat);
  for (int i = 0; i < 3; ++i) {
    const bool seen = !flat || i < 2, turns = !flat || i == 2;
    shift_[i]->setEnabled(usable && selected && seen);
    turn_[i]->setEnabled(usable && selected && turns);
    if (!seen) shift_[i]->setValue(0);
    if (!turns) turn_[i]->setValue(0);
  }
  fade_->setEnabled(usable && selected);
  info_->setText(info);
}

void PathPanel::setUnit(const LengthUnit& unit) {
  if (unit.meters == unit_.meters) return;
  const double by = unit_.meters / unit.meters;
  fadeMeters_ = fade(), overMeters_ = smoothOver();  // what an untouched box gives back
  for (auto* box : {shift_[0], shift_[1], shift_[2], fade_, smoothOver_}) {
    const double value = box->value() * by, least = box->minimum() * by, most = box->maximum() * by;
    box->setRange(least, most);
    box->setValue(value);
  }
  fade_->setValue(fadeMeters_ / unit.meters);
  smoothOver_->setValue(overMeters_ / unit.meters);
  const char* names[] = {"X", "Y", "Z", "Blend", "Over"};
  for (int i = 0; i < 5; ++i) lengths_[i]->setText(QString("%1 (%2)").arg(names[i], unit.label));
  unit_ = unit;
}

void PathPanel::showChange(const PathChange& c) {
  for (int i = 0; i < 3; ++i) {
    shift_[i]->setValue(c.shift[i] / unit_.meters);
    turn_[i]->setValue(c.turn[i] * 180 / M_PI);
  }
}

PathChange PathPanel::change() const {
  PathChange c;
  for (int i = 0; i < 3; ++i) {
    c.shift[i] = shift_[i]->value() * unit_.meters;
    c.turn[i] = turn_[i]->value() * M_PI / 180;
  }
  return c;
}

double PathPanel::fade() const { return fromBox(fade_->value(), fadeMeters_, unit_.meters, fade_->decimals()); }
double PathPanel::smoothOver() const { return fromBox(smoothOver_->value(), overMeters_, unit_.meters, smoothOver_->decimals()); }

}  // namespace lio_sam_offline
