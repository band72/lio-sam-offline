#include "imu_visual_dialog.hpp"

#include <QApplication>
#include <QCheckBox>
#include <QClipboard>
#include <QComboBox>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QRadioButton>
#include <QSlider>
#include <QTimer>
#include <QVBoxLayout>
#include <cmath>
#include <functional>

#include "imu_view.hpp"

namespace lio_sam_offline {

namespace {

constexpr double kDegree = 180 / M_PI;
const QColor kLines[] = {{0xff, 0x5c, 0x5c}, {0x5f, 0xd3, 0x6a}, {0x5b, 0xa8, 0xff}};

QString number(double v, int decimals) {
  return QString::number(std::abs(v) < 0.5 * std::pow(10, -decimals) ? 0.0 : v, 'f', decimals);
}

// As the settings file writes a matrix, row by row, without -0.
QString cells(const Eigen::Matrix3d& m, bool exact) {
  QStringList out;
  for (int i = 0; i < 9; ++i) {
    const double v = m(i / 3, i % 3) + 0.0;
    out << (exact ? QString::number(v) : number(v, 4));
  }
  return out.join(", ");
}

// Turning in the lidar's axes, in words: "turning left 17°/s, pitching down 3°/s", or "not turning".
QString turningInWords(const Eigen::Vector3d& w) {
  QStringList out;
  const auto say = [&](double v, const char* plus, const char* minus) {
    if (std::abs(v) * kDegree >= 2) out << QString("%1 %2°/s").arg(v > 0 ? plus : minus).arg(std::abs(v) * kDegree, 0, 'f', 0);
  };
  say(w.z(), "turning left", "turning right");
  say(w.y(), "pitching down", "pitching up");
  say(w.x(), "rolling right", "rolling left");
  return out.isEmpty() ? "not turning" : out.join(", ");
}

}  // namespace

// Acceleration and turning over time, one line per axis of the IMU, with the two stretches shaded.
class ImuPlot : public QWidget {
 public:
  ImuPlot(const ImuTrace& trace, QWidget* parent) : QWidget(parent), trace_(trace) {
    setObjectName("imuPlot");
    setMinimumSize(520, 300);
    setCursor(Qt::CrossCursor);
    setToolTip("Click to go to a moment. Drag to mark the stretch chosen below.");
  }
  std::function<void(std::size_t)> onPicked;
  std::function<void(ImuStretch)> onMarked;
  void set(std::size_t now, ImuStretch still, ImuStretch away) {
    now_ = now, still_ = still, away_ = away;
    update();
  }

 protected:
  void paintEvent(QPaintEvent*) override {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    p.fillRect(rect(), QColor(0x1a, 0x1d, 0x21));
    if (trace_.seconds.empty()) return;
    const QRectF top(40, 22, width() - 46, height() / 2.0 - 30),
        bottom(40, height() / 2.0 + 20, width() - 46, height() / 2.0 - 28);
    const auto shade = [&](const ImuStretch& s, const QColor& c) {
      if (s.empty()) return;
      const double a = xOf(s.from), b = xOf(s.to - 1);
      p.fillRect(QRectF(a, 0, std::max(2.0, b - a), height()), c);
    };
    shade(still_, QColor(0x5b, 0xa8, 0xff, 50));
    shade(away_, QColor(0x5f, 0xd3, 0x6a, 60));
    const auto panel = [&](const QRectF& box, const std::vector<Eigen::Vector3d>& values, double scale, const QString& name) {
      double biggest = 1e-9;
      for (const auto& v : values) biggest = std::max(biggest, v.cwiseAbs().maxCoeff() * scale);
      p.setPen(QColor(0x4a, 0x52, 0x5c));
      p.drawLine(QPointF(box.left(), box.center().y()), QPointF(box.right(), box.center().y()));
      p.setPen(QColor(0x9a, 0xa4, 0xb0));
      p.drawText(QRectF(0, box.top() - 8, 36, 16), Qt::AlignRight | Qt::AlignVCenter, number(biggest, 1));
      p.drawText(QRectF(box.left(), box.top() - 20, box.width(), 16), Qt::AlignLeft | Qt::AlignVCenter, name);
      const std::size_t step = std::max<std::size_t>(1, values.size() / std::size_t(std::max(1.0, box.width())));
      for (int axis = 0; axis < 3; ++axis) {
        QPainterPath path;
        for (std::size_t i = 0; i < values.size(); i += step) {
          const QPointF at(xOf(i), box.center().y() - values[i](axis) * scale / biggest * box.height() / 2);
          i == 0 ? path.moveTo(at) : path.lineTo(at);
        }
        p.setPen(QPen(kLines[axis], 1.3));
        p.setBrush(Qt::NoBrush);
        p.drawPath(path);
      }
    };
    panel(top, trace_.acceleration, 1, "acceleration, m/s² (IMU x red, y green, z blue)");
    panel(bottom, trace_.angularVelocity, kDegree, "turning, °/s");
    p.setPen(QPen(QColor(0xf4, 0xf6, 0xf8), 1.5));
    p.drawLine(QPointF(xOf(now_), 0), QPointF(xOf(now_), height()));
  }
  void mousePressEvent(QMouseEvent* e) override { from_ = e->pos(); }
  void mouseReleaseEvent(QMouseEvent* e) override {
    if (trace_.seconds.empty()) return;
    const std::size_t a = sampleAt(from_.x()), b = sampleAt(e->pos().x());
    if (std::abs(e->pos().x() - from_.x()) < 4) {
      if (onPicked) onPicked(a);
    } else if (onMarked) {
      onMarked({std::min(a, b), std::max(a, b) + 1});
    }
  }

 private:
  double xOf(std::size_t i) const {
    const double last = trace_.seconds.back() > 0 ? trace_.seconds.back() : 1;
    return 40 + (width() - 46) * trace_.seconds[std::min(i, trace_.seconds.size() - 1)] / last;
  }
  std::size_t sampleAt(int x) const {
    const double t = std::clamp((x - 40.0) / std::max(1, width() - 46), 0.0, 1.0) * trace_.seconds.back();
    const auto it = std::lower_bound(trace_.seconds.begin(), trace_.seconds.end(), t);
    return std::min<std::size_t>(std::size_t(it - trace_.seconds.begin()), trace_.seconds.size() - 1);
  }

  const ImuTrace& trace_;
  std::size_t now_ = 0;
  ImuStretch still_, away_;
  QPoint from_;
};

ImuVisualDialog::ImuVisualDialog(ImuTrace trace, const Mounting& page, QWidget* parent)
    : QDialog(parent), trace_(std::move(trace)), page_(page) {
  setObjectName("imuVisual");
  setWindowTitle("IMU visual");
  resize(1240, 800);
  auto* layout = new QGridLayout(this);

  picture_ = new MountingPicture;
  picture_->setMinimumSize(460, 380);
  layout->addWidget(picture_, 0, 0, 3, 1);

  auto* right = new QVBoxLayout;
  plot_ = new ImuPlot(trace_, this);
  right->addWidget(plot_, 1);
  auto* timeRow = new QHBoxLayout;
  playButton_ = new QPushButton("Play");
  playButton_->setObjectName("imuPlay");
  playButton_->setAutoDefault(false);
  time_ = new QSlider(Qt::Horizontal);
  time_->setObjectName("imuTime");
  time_->setRange(0, int(trace_.seconds.size()) - 1);
  timeRow->addWidget(playButton_);
  timeRow->addWidget(time_, 1);
  right->addLayout(timeRow);
  now_ = new QLabel;
  now_->setObjectName("imuNow");
  now_->setWordWrap(true);
  right->addWidget(now_);

  auto* marks = new QHBoxLayout;
  marks->addWidget(new QLabel("Drag on the plot to mark:"));
  markStill_ = new QRadioButton("still");
  markStill_->setObjectName("markStill");
  markPull_ = new QRadioButton("pulling away");
  markPull_->setObjectName("markPull");
  markStill_->setChecked(true);
  marks->addWidget(markStill_);
  marks->addWidget(markPull_);
  marks->addStretch();
  right->addLayout(marks);
  layout->addLayout(right, 0, 1);
  layout->setColumnStretch(0, 1);
  layout->setColumnStretch(1, 1);
  layout->setRowStretch(0, 1);

  auto* result = new QVBoxLayout;
  words_ = new QLabel;
  words_->setObjectName("imuVisualWords");
  words_->setWordWrap(true);
  matrices_ = new QLabel;
  matrices_->setObjectName("imuMatrices");
  matrices_->setTextInteractionFlags(Qt::TextSelectableByMouse);
  round_ = new QCheckBox("Round to right angles");
  round_->setObjectName("imuRound");
  round_->setToolTip("An IMU is usually mounted square to the vehicle: the nearest rotation by right angles");
  auto* usingRow = new QHBoxLayout;
  usingRow->addWidget(new QLabel("Arrows in the lidar's axes by"));
  using_ = new QComboBox;
  using_->setObjectName("imuUsing");
  using_->addItems({"the solved rotation", "the rotation on the IMU page"});
  usingRow->addWidget(using_);
  usingRow->addStretch();
  result->addWidget(words_);
  result->addWidget(matrices_);
  result->addWidget(round_);
  result->addLayout(usingRow);
  auto* note = new QLabel(
      "This is the IMU against the vehicle: it is the IMU against the lidar if the lidar's x faces "
      "forward and z up.");
  note->setWordWrap(true);
  note->setStyleSheet("color: gray");
  result->addWidget(note);
  layout->addLayout(result, 1, 1);

  auto* buttons = new QHBoxLayout;
  copy_ = new QPushButton("Copy");
  copy_->setObjectName("imuCopy");
  copy_->setToolTip("Both rotations, as the settings file writes them");
  use_ = new QPushButton("Use these");
  use_->setObjectName("imuUse");
  use_->setToolTip("Puts both rotations on the IMU page");
  auto* close = new QPushButton("Close");
  for (auto* b : {copy_, use_, close}) b->setAutoDefault(false);
  buttons->addStretch();
  buttons->addWidget(copy_);
  buttons->addWidget(use_);
  buttons->addWidget(close);
  layout->addLayout(buttons, 2, 1);

  play_ = new QTimer(this);
  play_->setInterval(50);
  connect(play_, &QTimer::timeout, this, [this] {
    const std::size_t now = std::size_t(time_->value());
    if (now + 1 >= trace_.seconds.size()) {
      play_->stop();
      playButton_->setText("Play");
      return;
    }
    const auto it = std::lower_bound(trace_.seconds.begin(), trace_.seconds.end(), trace_.seconds[now] + 0.05);
    time_->setValue(int(std::max<std::size_t>(now + 1, std::size_t(it - trace_.seconds.begin()))));  // always on
  });
  connect(playButton_, &QPushButton::clicked, this, [this] {
    if (play_->isActive()) {
      play_->stop();
      playButton_->setText("Play");
    } else {
      if (time_->value() == time_->maximum()) time_->setValue(0);
      play_->start();
      playButton_->setText("Pause");
    }
  });
  connect(time_, &QSlider::valueChanged, this, &ImuVisualDialog::showTime);
  connect(round_, &QCheckBox::clicked, this, [this](bool on) {
    roundWanted_ = on;
    solve();
  });
  connect(using_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &ImuVisualDialog::showTime);
  plot_->onPicked = [this](std::size_t i) { time_->setValue(int(i)); };
  plot_->onMarked = [this](ImuStretch s) {
    if (markStill_->isChecked()) {
      still_ = s;
      away_ = findPullingAway(trace_, still_);  // after the new still stretch
      markPull_->setChecked(true);              // the next to mark, if that is wrong too
    } else {
      away_ = s;
    }
    solve();
  };
  connect(close, &QPushButton::clicked, this, &QDialog::reject);
  connect(copy_, &QPushButton::clicked, this, [this] {
    const Eigen::Matrix3d r = chosenRot();
    const bool rounded = round_->isChecked();
    QApplication::clipboard()->setText("extrinsicRot: [" + cells(r, rounded) + "]\nextrinsicRPY: [" +
                                       cells(attitudeFor(r), rounded) + "]\n");
  });
  connect(use_, &QPushButton::clicked, this, [this] {
    Eigen::Matrix3d r = chosenRot();
    if (!round_->isChecked()) r = ((r * 1e6).array().round() / 1e6).matrix();
    r = r.array() + 0.0;
    Eigen::Matrix3d a = attitudeFor(r);
    if (!round_->isChecked()) a = ((a * 1e6).array().round() / 1e6).matrix();
    emit chosen(r, a.array() + 0.0);
    accept();
  });

  still_ = findStill(trace_);
  away_ = findPullingAway(trace_, still_);
  solved_ = solveMounting(trace_, still_, away_);
  solve();
  time_->setValue(away_.empty() ? int(still_.from) : int(away_.from));
  showTime();
}

Eigen::Matrix3d ImuVisualDialog::chosenRot() const {
  return round_->isChecked() && solved_.canRound ? solved_.roundedRot : solved_.rot;
}

bool ImuVisualDialog::keepsAttitude() const {
  return page_.hasOrientation && rotationProblem(page_.rot).empty() && rotationProblem(page_.rpy).empty() &&
         attitudeDisagreement(page_) > 1;
}

Eigen::Matrix3d ImuVisualDialog::attitudeFor(const Eigen::Matrix3d& rot) const {
  // The IMU's own offset between its attitude and its acceleration axes stays as on the page; if the rows agreed there,
  // that is the transpose.
  return keepsAttitude() ? Eigen::Matrix3d(page_.rpy * page_.rot * rot.transpose()) : Eigen::Matrix3d(rot.transpose());
}

Eigen::Matrix3d ImuVisualDialog::shownRot() const {
  return using_->currentIndex() == 1 || !solved_.problem.empty() ? page_.rot : chosenRot();
}

void ImuVisualDialog::solve() {
  solved_ = solveMounting(trace_, still_, away_);
  round_->setEnabled(solved_.canRound);
  round_->setChecked(solved_.canRound && roundWanted_);  // back on once it can be, unless it was turned off
  const bool ok = solved_.problem.empty();
  use_->setEnabled(ok);
  copy_->setEnabled(ok);
  if (!ok) {
    words_->setText(QString::fromStdString(solved_.problem));
    matrices_->clear();
  } else {
    const Eigen::Matrix3d r = chosenRot();
    QString text = "The IMU's axes point: " + QString::fromStdString(axesInWords(r)) + ".";
    text +=
        QString(" Up is steady to ±%1°, forward to ±%2°.").arg(solved_.spreadUp, 0, 'f', 1).arg(solved_.spreadForward, 0, 'f', 1);
    if (round_->isChecked()) text += QString(" Rounded by %1°.").arg(solved_.roundingOff, 0, 'f', 1);
    if (keepsAttitude())
      text +=
          " The attitude rotation on the IMU page differs from its rotation, as for IMUs that report orientation "
          "in other axes: it cannot be measured here, so it is kept. Check it in Angles and directions.";
    words_->setText(text);
    matrices_->setText("IMU rotation to lidar (extrinsicRot): " + cells(r, round_->isChecked()) +
                       "\nIMU attitude rotation (extrinsicRPY): " + cells(attitudeFor(r), round_->isChecked()) +
                       (keepsAttitude() ? " (the IMU's offset kept)" : ""));
  }
  showTime();
}

void ImuVisualDialog::showTime() {
  if (trace_.seconds.empty()) return;
  const std::size_t i = std::size_t(time_->value());
  const Eigen::Matrix3d r = shownRot();
  Mounting shown = page_;
  shown.rot = r, shown.rpy = r.transpose();
  picture_->setMounting(shown, false);
  const Eigen::Vector3d a = trace_.acceleration[i], w = trace_.angularVelocity[i], al = r * a, wl = r * w;
  picture_->setMotion(al, wl);
  plot_->set(i, still_, away_);
  now_->setText(QString("At %1 s. In the lidar's axes: forward %2, left %3, up %4 m/s²; %5.\nIn the IMU's axes: x %6, y %7, "
                        "z %8 m/s²; turning x %9, y %10, z %11°/s.")
                    .arg(trace_.seconds[i], 0, 'f', 2)
                    .arg(number(al.x(), 2), number(al.y(), 2), number(al.z(), 2), turningInWords(wl), number(a.x(), 2),
                         number(a.y(), 2), number(a.z(), 2), number(w.x() * kDegree, 0))
                    .arg(number(w.y() * kDegree, 0), number(w.z() * kDegree, 0)));
}

}  // namespace lio_sam_offline
