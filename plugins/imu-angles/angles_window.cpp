#include "angles_window.hpp"

#include <QHBoxLayout>
#include <QLabel>
#include <QMouseEvent>
#include <QPainter>
#include <QPushButton>
#include <QVBoxLayout>
#include <algorithm>
#include <array>
#include <cmath>

#include "angles.hpp"

namespace lio_sam_offline {

namespace {

using Eigen::Matrix3d;
using Eigen::Vector3d;

constexpr double kDegree = M_PI / 180;
constexpr double kAround = -128, kAbove = 24;  // as the IMU page's picture
const QColor kLidarAxes(0xff, 0x5c, 0x5c), kLidarTurns(0x5b, 0x8d, 0xff), kImuAxes(0x5f, 0xd3, 0x6a), kImuTurns(0xff, 0xe0, 0x3a),
    kBack(0x1a, 0x1d, 0x21);

}  // namespace

// Two views from the same eye: the lidar at the left, the IMU at the right.
class AnglesPicture : public QWidget {
 public:
  explicit AnglesPicture(QWidget* parent) : QWidget(parent), around_(kAround), above_(kAbove) {
    setObjectName("anglesPicture");
    setMinimumSize(860, 440);
    setCursor(Qt::OpenHandCursor);
    setToolTip("Drag to look from another side. Double-click to go back.");
  }
  void set(const Mounting& m, bool drawImu, bool drawTurns) {
    mounting_ = m, drawImu_ = drawImu, drawTurns_ = drawImu && drawTurns;
    update();
  }
  bool showsImu() const { return drawImu_; }
  bool showsTurns() const { return drawTurns_; }

 protected:
  void paintEvent(QPaintEvent*) override {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    p.fillRect(rect(), kBack);
    const double half = width() / 2.0;
    p.setPen(QColor(0x3a, 0x3f, 0x46));
    p.drawLine(QPointF(half, 10), QPointF(half, height() - 10));
    const QPointF left(half / 2, height() * 0.55), right(half * 1.5, height() * 0.55);
    const double size = std::min(half, double(height())) * 0.36;

    lidarBody(p, left, size);
    frame(p, left, size, Matrix3d::Identity(), kLidarAxes, "Lidar-");
    turns(p, left, size, Matrix3d::Identity(), kLidarTurns);
    title(p, left, "Lidar");
    if (!drawImu_) {
      p.setPen(QColor(0x9a, 0xa4, 0xb0));
      p.drawText(QRectF(half, 0, half, height()), Qt::AlignCenter, "The IMU's rotation cannot be drawn");
      return;
    }
    imuBody(p, right, size, mounting_.rot);
    frame(p, right, size, mounting_.rot, kImuAxes, "IMU-");
    if (drawTurns_) {
      turns(p, right, size, mounting_.rpy.transpose(), kImuTurns);
    } else if (mounting_.hasOrientation) {
      p.setPen(QColor(0x9a, 0xa4, 0xb0));
      p.drawText(QRectF(half, height() - 34, half, 24), Qt::AlignCenter, "The attitude rotation cannot be drawn");
    }
    title(p, right, mounting_.hasOrientation ? "IMU" : "IMU (roll and pitch from gravity)");
  }
  void mousePressEvent(QMouseEvent* e) override { dragged_ = e->pos(); }
  void mouseMoveEvent(QMouseEvent* e) override {
    if (!(e->buttons() & Qt::LeftButton)) return;
    const QPoint d = e->pos() - dragged_;
    dragged_ = e->pos();
    around_ = std::remainder(around_ - 0.5 * d.x(), 360);
    above_ = std::clamp(above_ + 0.5 * d.y(), -89.0, 89.0);
    update();
  }
  void mouseDoubleClickEvent(QMouseEvent*) override {
    around_ = kAround, above_ = kAbove;
    update();
  }

 private:
  Vector3d towardEye() const {
    const double a = around_ * kDegree, e = above_ * kDegree;
    return {std::cos(e) * std::cos(a), std::cos(e) * std::sin(a), std::sin(e)};
  }
  QPointF project(const QPointF& center, double size, const Vector3d& v) const {
    const Vector3d eye = towardEye(), right(-std::sin(around_ * kDegree), std::cos(around_ * kDegree), 0), up = eye.cross(right);
    return center + QPointF(size * right.dot(v), -size * up.dot(v));
  }
  void arrowHead(QPainter& p, const QPointF& tip, const QPointF& from, const QColor& c, double s) {
    const QPointF d = tip - from;
    const double n = std::hypot(d.x(), d.y());
    p.setPen(Qt::NoPen);
    p.setBrush(c);
    if (n < 1e-6) return;
    const QPointF f = d / n, side(-f.y(), f.x());
    p.drawPolygon(QPolygonF({tip + f * s, tip + side * s * 0.5, tip - side * s * 0.5}));
  }
  void title(QPainter& p, const QPointF& center, const QString& text) {
    p.setPen(QColor(0xc9, 0xd1, 0xd9));
    QFont f = font();
    f.setPointSizeF(f.pointSizeF() * 1.2), f.setBold(true);
    p.setFont(f);
    p.drawText(QRectF(center.x() - 200, 8, 400, 24), Qt::AlignCenter, text);
    p.setFont(font());
  }
  // The axes, with their names at the tips.
  void frame(QPainter& p, const QPointF& c, double size, const Matrix3d& axes, const QColor& color, const QString& prefix) {
    QFont f = font();
    f.setBold(true);
    f.setPointSizeF(f.pointSizeF() * 1.15);
    for (int i = 0; i < 3; ++i) {
      const QPointF tip = project(c, size, axes.col(i));
      p.setPen(QPen(color, 3.5, Qt::SolidLine, Qt::FlatCap));
      p.drawLine(c, tip);
      arrowHead(p, tip, c, color, 14);
      const QPointF d = tip - c;
      const double n = std::max(1.0, std::hypot(d.x(), d.y()));
      p.setFont(f);
      p.setPen(color);
      p.drawText(QRectF(tip + d / n * 30 - QPointF(50, 11), QSizeF(100, 22)), Qt::AlignCenter, prefix + "xyz"[i]);
      p.setFont(font());
    }
  }
  // Roll+, Pitch+ and Yaw+: counter-clockwise about each axis as seen from its tip.
  void turns(QPainter& p, const QPointF& c, double size, const Matrix3d& axes, const QColor& color) {
    static const char* const kNames[] = {"Roll+", "Pitch+", "Yaw+"};
    for (int i = 0; i < 3; ++i) {
      const Vector3d a = axes.col(i).normalized();
      const Vector3d u = (std::abs(a.z()) < 0.9 ? a.cross(Vector3d::UnitZ()) : a.cross(Vector3d::UnitX())).normalized(),
                     w = a.cross(u), middle = 0.62 * a;
      const double radius = 0.2;
      QPolygonF ring;
      for (int k = 0; k <= 32; ++k) {
        const double t = 0.25 * M_PI + k / 32.0 * 1.5 * M_PI;
        ring << project(c, size, middle + radius * (std::cos(t) * u + std::sin(t) * w));
      }
      p.setPen(QPen(color, 3, Qt::SolidLine, Qt::RoundCap));
      p.setBrush(Qt::NoBrush);
      p.drawPolyline(ring);
      arrowHead(p, ring.back(), ring[ring.size() - 2], color, 13);
      p.setPen(color);
      const QPointF at = project(c, size, middle + 1.8 * radius * u);
      p.drawText(QRectF(at - QPointF(40, 10), QSizeF(80, 20)), Qt::AlignCenter, kNames[i]);
    }
  }
  void lidarBody(QPainter& p, const QPointF& c, double size) {
    QPolygonF top, bottom;
    for (int k = 0; k < 36; ++k) {
      const double t = k * 10 * kDegree;
      top << project(c, size, {0.28 * std::cos(t), 0.28 * std::sin(t), 0.12});
      bottom << project(c, size, {0.28 * std::cos(t), 0.28 * std::sin(t), -0.22});
    }
    // The side: the outline around both rims.
    QPolygonF all = top + bottom;
    std::sort(all.begin(), all.end(),
              [](const QPointF& a, const QPointF& b) { return a.x() < b.x() || (a.x() == b.x() && a.y() < b.y()); });
    const auto turn = [](const QPointF& o, const QPointF& a, const QPointF& b) {
      return (a.x() - o.x()) * (b.y() - o.y()) - (a.y() - o.y()) * (b.x() - o.x());
    };
    QPolygonF hull;
    for (int pass = 0; pass < 2; ++pass) {
      const int start = hull.size();
      for (int k = 0; k < all.size(); ++k) {
        const QPointF q = pass == 0 ? all[k] : all[all.size() - 1 - k];
        while (hull.size() >= start + 2 && turn(hull[hull.size() - 2], hull.back(), q) <= 0) hull.pop_back();
        hull << q;
      }
      hull.pop_back();
    }
    p.setPen(QPen(QColor(0x8a, 0x93, 0x9c), 1));
    p.setBrush(QColor(0x6b, 0x73, 0x7c));
    p.drawPolygon(hull);
    p.setBrush(QColor(0xc9, 0xd1, 0xd9));
    p.drawPolygon(top);
  }
  void imuBody(QPainter& p, const QPointF& c, double size, const Matrix3d& rot) {
    const Vector3d half(0.26, 0.2, 0.09);
    std::array<Vector3d, 8> corner;
    for (int k = 0; k < 8; ++k)
      corner[std::size_t(k)] =
          rot * Vector3d(k & 1 ? half.x() : -half.x(), k & 2 ? half.y() : -half.y(), k & 4 ? half.z() : -half.z());
    const int faces[6][4] = {{0, 2, 6, 4}, {1, 5, 7, 3}, {0, 4, 5, 1}, {2, 3, 7, 6}, {0, 1, 3, 2}, {4, 6, 7, 5}};
    const Vector3d eye = towardEye();
    std::vector<std::pair<double, int>> order;
    for (int f = 0; f < 6; ++f) {
      Vector3d mid = Vector3d::Zero();
      for (int k : faces[f]) mid += corner[std::size_t(k)];
      order.emplace_back(mid.dot(eye), f);
    }
    std::sort(order.begin(), order.end());
    for (const auto& [depth, f] : order) {
      QPolygonF face;
      for (int k : faces[f]) face << project(c, size, corner[std::size_t(k)]);
      p.setPen(QPen(QColor(0x8a, 0x55, 0x1a), 1));
      p.setBrush(QColor(0xf0, 0x9a, 0x37).darker(f == 5 ? 100 : 118));
      p.drawPolygon(face);
    }
  }

  Mounting mounting_;
  bool drawImu_ = true, drawTurns_ = true;
  double around_, above_;
  QPoint dragged_;
};

AnglesWindow::AnglesWindow(QWidget* parent) : QDialog(parent) {
  setObjectName("imuAngles");
  setWindowTitle("Angles and directions");
  resize(1000, 760);
  auto* layout = new QVBoxLayout(this);
  picture_ = new AnglesPicture(this);
  layout->addWidget(picture_, 1);
  words_ = new QLabel;
  words_->setObjectName("anglesWords");
  words_->setWordWrap(true);
  words_->setTextInteractionFlags(Qt::TextSelectableByMouse);
  QFont bigger = words_->font();
  bigger.setPointSizeF(bigger.pointSizeF() * 1.1);
  words_->setFont(bigger);
  layout->addWidget(words_);
  auto* note = new QLabel(
      "The IMU's axes (green) are where it measures acceleration and turning: IMU rotation to lidar, extrinsicRot. Its "
      "Roll+, Pitch+ and Yaw+ (yellow) turn about the axes of the orientation it reports: IMU attitude rotation, "
      "extrinsicRPY. Compare both with the labels on the IMU. They differ for IMUs that report orientation in other axes, "
      "such as the MicroStrain 3DM-GX5 in LIO-SAM's example. There, with the x axes the same way, extrinsicRot still "
      "says x back and z down: that IMU's acceleration has the other sign, and the words describe the numbers.");
  note->setWordWrap(true);
  note->setStyleSheet("color: gray");
  layout->addWidget(note);
  auto* buttons = new QHBoxLayout;
  auto* check = new QPushButton("Check with the recording…");
  check->setObjectName("checkImu");
  check->setToolTip("IMU visual: what the IMU measured in the recording, and its rotation solved from it");
  auto* close = new QPushButton("Close");
  for (auto* b : {check, close}) b->setAutoDefault(false);
  buttons->addWidget(check);
  buttons->addStretch();
  buttons->addWidget(close);
  layout->addLayout(buttons);
  connect(check, &QPushButton::clicked, this, &AnglesWindow::checkAsked);
  connect(close, &QPushButton::clicked, this, &QDialog::close);
}

void AnglesWindow::setMounting(const Mounting& m) {
  const std::string rot = rotationProblem(m.rot), rpy = m.hasOrientation ? rotationProblem(m.rpy) : "";
  picture_->set(m, rot.empty(), m.hasOrientation && rpy.empty());
  QString text;
  if (!rot.empty()) {
    text = "IMU rotation to lidar: " + QString::fromStdString(rot);
  } else {
    text = QString::fromStdString(measuredInWords(m.rot)) + ".\n";
    if (!m.hasOrientation)
      text +=
          "The IMU measures no orientation: its roll and pitch come from gravity and its turning, so the attitude "
          "rotation is not used.";
    else if (!rpy.empty())
      text += "IMU attitude rotation: " + QString::fromStdString(rpy);
    else
      text += QString::fromStdString(anglesInWords(m.rpy)) + ".";
  }
  words_->setText(text);
}

void AnglesWindow::setProblem(const QString& text) {
  words_->setText(text);
  picture_->set(Mounting{}, false, false);  // the last good values would look current
}

bool AnglesWindow::showsImu() const { return picture_->showsImu(); }
bool AnglesWindow::showsTurns() const { return picture_->showsTurns(); }

}  // namespace lio_sam_offline
