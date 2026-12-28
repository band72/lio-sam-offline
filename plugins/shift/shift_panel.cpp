#include "shift_panel.hpp"

#include <QCheckBox>
#include <QComboBox>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSlider>
#include <QStandardItemModel>
#include <QTimer>
#include <QToolButton>
#include <algorithm>
#include <cmath>

#include "track_graph.hpp"

namespace lio_sam_offline {

namespace {
constexpr int kSteps = 1000;      // of the slider
constexpr double kSeconds = 2.5;  // that the whole movement takes
}  // namespace

ShiftPanel::ShiftPanel(QWidget* parent) : QWidget(parent) {
  auto* controls = new QGridLayout;
  int line = 0;
  const auto box = [&](const char* name, const QString& label, const QString& tip) {
    auto* b = new QComboBox;
    b->setObjectName(name);
    b->setToolTip(tip);
    controls->addWidget(new QLabel(label), line, 0);
    controls->addWidget(b, line++, 1);
    return b;
  };
  since_ = box("shiftSince", "Compare with", "Where the path was then is drawn in grey");
  since_->addItem("Before Adjust", int(ShiftSince::Adjust));
  since_->addItem("Before the last change", int(ShiftSince::LastChange));
  since_->addItem("The map as opened", int(ShiftSince::Opened));
  part_ = box("shiftPart", "Colour by", "What the colours, the lines and the graph show");
  part_->addItems({"All movement", "Horizontal", "Height, up and down"});
  lines_ = box(
      "shiftLines", "Lines",
      "Beside the path they can be seen from every side. The way it moved shows the direction, but from above no change of height.");
  lines_->addItems({"Beside the path", "The way it moved"});
  enlarge_ =
      box("shiftEnlarge", "Enlarge",
          "Centimetres cannot be seen on a map of hundreds of metres, so the movement is drawn larger. The figures stay true.");
  enlarge_->addItem("Automatic", 0);
  for (int k : {1, 2, 5, 10, 20, 50, 100, 200, 500, 1000}) enlarge_->addItem(k == 1 ? "True to scale" : QString("%1×").arg(k), k);
  figures_ = new QLabel;
  figures_->setObjectName("shiftFigures");
  figures_->setTextInteractionFlags(Qt::TextSelectableByMouse);
  controls->addWidget(figures_, line++, 0, 1, 2);
  controls->setRowStretch(line, 1);

  graph_ = new TrackGraph;
  graph_->setObjectName("shiftGraph");
  auto* run = new QHBoxLayout;
  play_ = new QToolButton;
  play_->setObjectName("shiftPlay");
  play_->setText("▶ Play");
  play_->setToolTip("Show the path moving from where it was to where it is");
  slider_ = new QSlider(Qt::Horizontal);
  slider_->setObjectName("shiftSlider");
  slider_->setRange(0, kSteps);
  slider_->setValue(kSteps);
  slider_->setMinimumWidth(80);
  largest_ = new QPushButton("Go to largest");
  largest_->setObjectName("shiftLargest");
  auto* picture = new QPushButton("Save picture…");
  picture->setObjectName("shiftPicture");
  picture->setToolTip("The view of the map as it is now, with the colour scale, as a PNG for a report");
  auto* close = new QPushButton("Close");
  close->setObjectName("shiftClose");
  run->addWidget(play_);
  run->addWidget(new QLabel("Before"));
  run->addWidget(slider_, 1);
  run->addWidget(new QLabel("Now"));
  run->addWidget(largest_);
  run->addWidget(picture);
  run->addWidget(close);
  auto_ = new QCheckBox("Open this after each correction");
  auto_->setObjectName("shiftAuto");
  auto_->setChecked(true);
  auto_->setToolTip("After Adjust map, the last step, Georeference and correcting the path to a reference");
  controls->addWidget(auto_, line + 1, 0, 1, 2);

  auto* right = new QVBoxLayout;
  right->addLayout(run);  // on top, where a low window still shows it
  right->addWidget(graph_, 1);
  auto* all = new QHBoxLayout(this);
  all->addLayout(controls);
  all->addLayout(right, 1);

  timer_ = new QTimer(this);
  timer_->setInterval(33);
  connect(timer_, &QTimer::timeout, this, [this] {
    const double t = std::min(1.0, double(clock_.elapsed()) * 1e-3 / kSeconds);
    if (t >= 1) timer_->stop();
    slider_->setValue(int(std::lround(kSteps * t * t * (3 - 2 * t))));  // starts and ends gently
  });
  connect(play_, &QToolButton::clicked, this, &ShiftPanel::play);
  connect(slider_, &QSlider::sliderPressed, timer_, &QTimer::stop);
  connect(slider_, &QSlider::valueChanged, this, &ShiftPanel::changed);
  connect(since_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &ShiftPanel::sinceChanged);
  for (auto* b : {part_, lines_, enlarge_})
    connect(b, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this] {
      refresh();
      emit changed();
    });
  connect(largest_, &QPushButton::clicked, this, [this] {
    if (shift_) emit picked(int(shift_->keyframe[summarize(*shift_, part()).largestAt]));
  });
  connect(picture, &QPushButton::clicked, this, &ShiftPanel::pictureRequested);
  connect(close, &QPushButton::clicked, this, &ShiftPanel::closeRequested);
  const auto keyframe = [this](int i) {
    return shift_ && i >= 0 && std::size_t(i) < shift_->keyframe.size() ? int(shift_->keyframe[std::size_t(i)]) : -1;
  };
  connect(graph_, &TrackGraph::hovered, this, [this, keyframe](int i) { emit hovered(keyframe(i)); });
  connect(graph_, &TrackGraph::clicked, this, [this, keyframe](int i) {
    if (keyframe(i) >= 0) emit picked(keyframe(i));
  });
}

void ShiftPanel::setChoices(bool adjust, bool lastChange, bool opened) {
  auto* items = qobject_cast<QStandardItemModel*>(since_->model());
  int i = 0;
  for (bool on : {adjust, lastChange, opened}) items->item(i++)->setEnabled(on);
}

void ShiftPanel::setSince(ShiftSince since) {
  const QSignalBlocker quiet(since_);
  since_->setCurrentIndex(since_->findData(int(since)));
}

ShiftSince ShiftPanel::since() const { return ShiftSince(since_->currentData().toInt()); }
ShiftLines ShiftPanel::lines() const { return ShiftLines(lines_->currentIndex()); }
ShiftPart ShiftPanel::part() const { return ShiftPart(part_->currentIndex()); }
double ShiftPanel::progress() const { return double(slider_->value()) / kSteps; }
bool ShiftPanel::opensByItself() const { return auto_->isChecked(); }

int ShiftPanel::enlarged() const {
  const int chosen = enlarge_->currentData().toInt();
  return chosen > 0 ? chosen : shift_ ? enlargementFor(*shift_) : 1;
}

void ShiftPanel::play() {
  slider_->setValue(0);
  clock_.start();
  timer_->start();
}

void ShiftPanel::stop() {
  timer_->stop();
  slider_->setValue(kSteps);
}

void ShiftPanel::show(const PathShift& shift, const LengthUnit& unit) {
  shift_ = shift;
  unit_ = unit;
  refresh();
}

void ShiftPanel::refresh() {
  if (!shift_) return;
  enlarge_->setItemText(0, QString("Automatic (%1×)").arg(enlargementFor(*shift_)));
  const auto s = summarize(*shift_, part());
  const bool height = part() == ShiftPart::Height;
  const auto text = [&](double metres) {
    return (height && metres > 0 ? "+" : "") + QString::number(metres / unit_.metres, 'f', 3);
  };
  figures_->setText(QString("<b>Largest %1 %2</b> at keyframe %3<br>Mean %4 %2, RMS %5 %2<br>Heading by up to %6°")
                        .arg(text(s.largest), unit_.label)
                        .arg(shift_->keyframe[s.largestAt])
                        .arg(text(s.mean))
                        .arg(s.rms / unit_.metres, 0, 'f', 3)
                        .arg(std::abs(s.turned), 0, 'f', 3));
  std::vector<double> along, values;
  for (std::size_t i = 0; i < shift_->after.size(); ++i) {
    along.push_back(shift_->along[i] / unit_.metres);
    values.push_back(shift_->moved(i, part()) / unit_.metres);
  }
  graph_->setData(std::move(along), QString("Along the path (%1)").arg(unit_.label), {{part_->currentText(), std::move(values)}},
                  unit_.label, 3, {});
}

}  // namespace lio_sam_offline
