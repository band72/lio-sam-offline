#include "node_panel.hpp"

#include <QCheckBox>
#include <QDoubleSpinBox>
#include <QGridLayout>
#include <QLabel>
#include <QPushButton>
#include <QSignalBlocker>
#include <QVBoxLayout>

namespace lio_sam_offline {

NodePanel::NodePanel(QWidget* parent) : QWidget(parent) {
  auto* column = new QVBoxLayout(this);
  auto* hint = new QLabel(
      "Drag a node to move it, or click it and type its coordinates. Drag beside the path to move the view; the "
      "wheel zooms.");
  hint->setWordWrap(true);
  column->addWidget(hint);
  auto* grid = new QGridLayout;
  grid->setColumnStretch(1, 1);
  node_ = new QSpinBox;
  node_->setObjectName("node");
  node_->setKeyboardTracking(false);
  of_ = new QLabel;
  grid->addWidget(new QLabel("Node"), 0, 0);
  grid->addWidget(node_, 0, 1);
  grid->addWidget(of_, 0, 2);
  const char* names[] = {"nodeX", "nodeY", "nodeZ"};
  for (int i = 0; i < 3; ++i) {
    at_[i] = new QDoubleSpinBox;
    at_[i]->setObjectName(names[i]);
    at_[i]->setRange(-1e9, 1e9);
    at_[i]->setDecimals(3);
    at_[i]->setSingleStep(0.05);
    labels_[i] = new QLabel;
    grid->addWidget(labels_[i], i + 1, 0);
    grid->addWidget(at_[i], i + 1, 1, 1, 2);
  }
  fade_ = new QDoubleSpinBox;
  fade_->setObjectName("nodeFade");
  fade_->setRange(0, 1000);
  fade_->setDecimals(1);
  fade_->setValue(10);
  fade_->setToolTip(
      "The nodes within this much path on each side follow, less and less, so that there is no jump.\n0 moves only the "
      "node itself.");
  blend_ = new QLabel("Blend (m)");
  grid->addWidget(blend_, 4, 0);
  grid->addWidget(fade_, 4, 1, 1, 2);
  column->addLayout(grid);
  tied_ = new QLabel;
  tied_->setObjectName("tied");
  tied_->setTextFormat(Qt::PlainText);
  tied_->setWordWrap(true);
  column->addWidget(tied_);
  const auto button = [&](const char* name, const QString& text, const QString& tip) {
    auto* b = new QPushButton(text);
    b->setObjectName(name);
    b->setToolTip(tip);
    return b;
  };
  move_ = button("moveNode", "Move node", "Move the node to the coordinates above");
  delete_ = button("deleteNode", "Delete node", "Remove the node and the map points of its scan");
  auto* close = button("closeEditor", "Close editor", "Back to the map");
  auto* row = new QHBoxLayout;
  row->addWidget(move_);
  row->addWidget(delete_);
  column->addLayout(row);
  scan_ = new QLabel;
  scan_->setObjectName("scan");
  scan_->setWordWrap(true);
  insert_ = button("insertNode", "Insert node", "Make the chosen scan a node");
  insert_->setEnabled(false);
  column->addWidget(scan_);
  column->addWidget(insert_);
  scan_->setText("Click a tick between two nodes to insert a node there.");
  auto* lines = new QCheckBox("Grid lines");
  lines->setObjectName("gridLines");
  lines->setChecked(true);
  column->addWidget(lines);
  auto* legend = new QLabel(
      "<span style='color:#d9a800'>■</span> lead lines &nbsp; <span style='color:#e03030'>■</span> differences "
      "&nbsp; <span style='color:#20a040'>■</span> control &nbsp; <span style='color:#9050e0'>■</span> check only");
  legend->setWordWrap(true);
  column->addWidget(legend);
  column->addWidget(close);
  column->addStretch();

  connect(node_, QOverload<int>::of(&QSpinBox::valueChanged), this, &NodePanel::nodeChosen);
  connect(move_, &QPushButton::clicked, this, [this] {
    Eigen::Vector3d to = place_;
    // Untouched numbers keep what their rounding hides.
    for (int i = 0; i < 3; ++i)
      if (at_[i]->value() != shown_[i]) to[i] = at_[i]->value() * unit_;
    emit moveRequested(to);
  });
  connect(delete_, &QPushButton::clicked, this, &NodePanel::deleteRequested);
  connect(insert_, &QPushButton::clicked, this, &NodePanel::insertRequested);
  connect(lines, &QCheckBox::toggled, this, &NodePanel::gridToggled);
  connect(close, &QPushButton::clicked, this, &NodePanel::closeRequested);
}

void NodePanel::show(int node, int nodes, const Eigen::Vector3d& place, const LengthUnit& unit) {
  const QSignalBlocker quiet(node_);
  node_->setRange(0, std::max(0, nodes - 1));
  node_->setValue(node);
  of_->setText(QString("0 to %1").arg(std::max(0, nodes - 1)));
  place_ = place;
  setUnit(unit);
  for (int i = 0; i < 3; ++i) {
    labels_[i]->setText(QString("%1 (%2)").arg(QChar("XYZ"[i])).arg(unit.label));
    at_[i]->setValue(place[i] / unit_);
    shown_[i] = at_[i]->value();
  }
}

void NodePanel::setUnit(const LengthUnit& unit) {
  blend_->setText(QString("Blend (%1)").arg(unit.label));
  if (unit.meters == unit_) return;
  fadeMeters_ = fade();  // what an untouched box gives back
  fade_->setRange(0, fade_->maximum() * unit_ / unit.meters);
  fade_->setValue(fadeMeters_ / unit.meters);
  for (int i = 0; i < 3; ++i) {  // until show() says where the node is
    labels_[i]->setText(QString("%1 (%2)").arg(QChar("XYZ"[i])).arg(unit.label));
    at_[i]->setValue(place_[i] / unit.meters);
    shown_[i] = at_[i]->value();
  }
  unit_ = unit.meters;
}

void NodePanel::setTied(const QString& about) { tied_->setText(about); }

void NodePanel::setScan(const QString& about, bool recorded) {
  const QString none = recorded ? "Click a tick between two nodes to insert a node there."
                                : "This map did not record its scans. Process the recording again to insert nodes.";
  scan_->setText(about.isEmpty() ? none : about);
  scan_->setProperty("chosen", !about.isEmpty());
  insert_->setEnabled(usable_ && !about.isEmpty());
}

void NodePanel::setUsable(bool usable) {
  usable_ = usable;
  insert_->setEnabled(usable && scan_->property("chosen").toBool());
  for (auto* w : std::initializer_list<QWidget*>{move_, delete_, at_[0], at_[1], at_[2], fade_}) w->setEnabled(usable);
}

double NodePanel::fade() const { return fromBox(fade_->value(), fadeMeters_, unit_, fade_->decimals()); }

}  // namespace lio_sam_offline
