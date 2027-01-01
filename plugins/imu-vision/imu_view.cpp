#include "imu_view.hpp"

#include <QApplication>
#include <QComboBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QMouseEvent>
#include <QPainter>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>
#include <vector>

namespace lio_sam_offline {
namespace {

using Eigen::Matrix3d;
using Eigen::Vector3d;
using Corners = std::vector<Vector3d>;

constexpr double kDegree = M_PI / 180;
constexpr double kAround = -128, kAbove = 28;  // from behind, on the right
const QColor kAxes[] = {{0xff, 0x5c, 0x5c}, {0x5f, 0xd3, 0x6a}, {0x5b, 0xa8, 0xff}};
const QColor kPaint(0x7d, 0x8a, 0x99), kGlass(0x35, 0x48, 0x5c), kDark(0x3a, 0x3f, 0x46), kLidar(0xc9, 0xd1, 0xd9),
    kImu(0xf0, 0x9a, 0x37), kPack(0x4d, 0x7c, 0x5a), kSkin(0xb9, 0xa0, 0x8c);

struct Face {
  Corners corners;  // counter-clockwise as seen from outside
  QColor color;
};
struct Body {  // convex
  std::vector<Face> faces;
  bool imu = false;
  Vector3d low() const { return corner(true); }
  Vector3d high() const { return corner(false); }

 private:
  Vector3d corner(bool lowest) const {
    Vector3d out = faces[0].corners[0];
    for (const auto& f : faces)
      for (const auto& c : f.corners) out = lowest ? Vector3d(out.cwiseMin(c)) : Vector3d(out.cwiseMax(c));
    return out;
  }
};

// Between two outlines with the same number of corners, counter-clockwise as seen from the second.
Body between(const Corners& a, const Corners& b, const QColor& sides, const QColor& ends) {
  Body out;
  const std::size_t n = a.size();
  for (std::size_t i = 0; i < n; ++i) out.faces.push_back({{a[i], a[(i + 1) % n], b[(i + 1) % n], b[i]}, sides});
  out.faces.push_back({b, ends});
  out.faces.push_back({Corners(a.rbegin(), a.rend()), ends});
  return out;
}
Corners level(double x0, double x1, double y, double z) { return {{x0, -y, z}, {x1, -y, z}, {x1, y, z}, {x0, y, z}}; }
Body box(const Vector3d& low, const Vector3d& high, const QColor& color) {
  const auto at = [&](double z) {
    return Corners{{low.x(), low.y(), z}, {high.x(), low.y(), z}, {high.x(), high.y(), z}, {low.x(), high.y(), z}};
  };
  return between(at(low.z()), at(high.z()), color, color);
}
Body cylinder(const Vector3d& from, const Vector3d& to, double radius, const QColor& sides, const QColor& ends) {
  constexpr int kSides = 20;
  const Vector3d along = (to - from).normalized(), u = along.unitOrthogonal(), v = along.cross(u);
  Corners a, b;
  for (int i = 0; i < kSides; ++i) {
    const double t = 2 * M_PI * i / kSides;
    const Vector3d r = radius * (std::cos(t) * u + std::sin(t) * v);
    a.push_back(from + r), b.push_back(to + r);
  }
  return between(a, b, sides, ends);
}

struct Model {
  std::vector<Body> bodies;
  Vector3d lidar, imu, middle;
  double across, front, imuSize;  // meters; `front`: where the arrow on the ground starts
};

Model car() {
  Model m;
  m.lidar = {0.3, 0, 2.05}, m.imu = {-1.1, 0, 1.85}, m.middle = {0.5, 0, 1.25}, m.across = 6.8, m.front = 2.5, m.imuSize = 0.62;
  m.bodies = {box({-2.1, -0.85, 0.35}, {2.1, 0.85, 0.95}, kPaint),
              between(level(-1.8, 1.1, 0.8, 0.95), level(-1.4, 0.4, 0.65, 1.5), kGlass, kPaint),
              box({2.1, 0.5, 0.65}, {2.14, 0.8, 0.82}, QColor(0xff, 0xf3, 0xc0)),
              box({2.1, -0.8, 0.65}, {2.14, -0.5, 0.82}, QColor(0xff, 0xf3, 0xc0)),
              box({-2.14, 0.5, 0.65}, {-2.1, 0.8, 0.82}, QColor(0xd0, 0x40, 0x40)),
              box({-2.14, -0.8, 0.65}, {-2.1, -0.5, 0.82}, QColor(0xd0, 0x40, 0x40)),
              cylinder({0.3, 0, 1.5}, {0.3, 0, 1.85}, 0.06, kDark, kDark)};
  for (const double x : {-1.3, 1.3})
    for (const double side : {-1.0, 1.0})
      m.bodies.push_back(cylinder({x, side * 0.85, 0.35}, {x, side * 1.0, 0.35}, 0.35, kDark, QColor(0x55, 0x5c, 0x66)));
  return m;
}
Model backpack() {
  Model m;
  m.lidar = {-0.33, 0, 2.2}, m.imu = {-0.85, 0, 1.25}, m.middle = {-0.1, 0, 1.25}, m.across = 3.7, m.front = 0.45,
  m.imuSize = 0.34;
  const QColor shirt(0x7d, 0x8a, 0x99), trousers(0x4b, 0x55, 0x63);
  m.bodies = {
      box({-0.1, 0.04, 0}, {0.1, 0.2, 0.85}, trousers),     box({-0.1, -0.2, 0}, {0.1, -0.04, 0.85}, trousers),
      box({-0.12, -0.22, 0.85}, {0.12, 0.22, 1.45}, shirt), box({-0.07, 0.22, 0.8}, {0.07, 0.34, 1.42}, shirt),
      box({-0.07, -0.34, 0.8}, {0.07, -0.22, 1.42}, shirt), cylinder({0, 0, 1.5}, {0, 0, 1.78}, 0.11, kSkin, kSkin),
      box({0.1, -0.05, 1.6}, {0.14, 0.05, 1.68}, kSkin),  // a nose: which way is front
      box({-0.45, -0.2, 0.9}, {-0.12, 0.2, 1.5}, kPack),    cylinder({-0.33, 0, 1.5}, {-0.33, 0, 2.08}, 0.025, kDark, kDark),
      box({-0.62, -0.05, 1.2}, {-0.45, 0.05, 1.3}, kDark)};
  return m;
}
const Model& modelOf(MountingPicture::Vehicle v) {
  static const Model kCar = car(), kBackpack = backpack();
  return v == MountingPicture::Vehicle::Car ? kCar : kBackpack;
}

// Whether `a` must be drawn before `b`: a plane separates them, with `b` on the side of the eye.
bool isBehind(const Body& a, const Body& b, const Vector3d& eye) {
  bool behind = false, before = false;
  for (int i = 0; i < 3; ++i) {
    if (a.high()[i] <= b.low()[i] + 1e-9) (eye[i] > 0 ? behind : before) = true;
    if (b.high()[i] <= a.low()[i] + 1e-9) (eye[i] < 0 ? behind : before) = true;
  }
  return behind && !before;
}
std::vector<Body> fromTheBack(std::vector<Body> bodies, const Vector3d& eye) {
  std::vector<Body> out;
  while (!bodies.empty()) {
    auto next = std::find_if(bodies.begin(), bodies.end(), [&](const Body& b) {
      return std::none_of(bodies.begin(), bodies.end(),
                          [&](const Body& other) { return &other != &b && isBehind(other, b, eye); });
    });
    if (next == bodies.end()) next = bodies.begin();
    out.push_back(std::move(*next));
    bodies.erase(next);
  }
  return out;
}

QPushButton* button(const char* name, const QString& text, const QString& tip) {
  auto* b = new QPushButton(text);
  b->setObjectName(name);
  b->setToolTip(tip);
  b->setAutoDefault(false);
  return b;
}

}  // namespace

MountingPicture::MountingPicture(QWidget* parent) : QWidget(parent), around_(kAround), above_(kAbove) {
  setMinimumSize(400, 290);
  setCursor(Qt::OpenHandCursor);
  setToolTip("Drag to look from another side. Double-click to go back.");
  click_ = new QTimer(this);
  click_->setSingleShot(true);
  connect(click_, &QTimer::timeout, this, &MountingPicture::clicked);
}

void MountingPicture::setMotion(const std::optional<Vector3d>& acceleration, const std::optional<Vector3d>& turning) {
  acceleration_ = acceleration, turning_ = turning;
  update();
}

void MountingPicture::setVehicle(Vehicle vehicle) {
  vehicle_ = vehicle;
  update();
}
void MountingPicture::setMounting(const Mounting& mounting, bool attitude) {
  mounting_ = mounting;
  attitude_ = attitude;
  update();
}
void MountingPicture::setFaded(bool faded) {
  faded_ = faded;
  update();
}

Vector3d MountingPicture::towardEye() const {
  const double a = around_ * kDegree, e = above_ * kDegree;
  return {std::cos(e) * std::cos(a), std::cos(e) * std::sin(a), std::sin(e)};
}
QPointF MountingPicture::project(const Vector3d& p) const {
  const Model& m = modelOf(vehicle_);
  const Vector3d eye = towardEye(), right(-std::sin(around_ * kDegree), std::cos(around_ * kDegree), 0), up = eye.cross(right);
  const Vector3d q = p - m.middle;
  const double scale = std::min(width() / m.across, height() / (m.across * 0.85));
  return {width() / 2.0 + scale * right.dot(q), height() / 2.0 - scale * up.dot(q)};
}
QPointF MountingPicture::arrow(int axis) const {
  const Model& m = modelOf(vehicle_);
  return project(m.imu + 2 * m.imuSize * mounting_.rot.col(axis)) - project(m.imu);
}

void MountingPicture::paintEvent(QPaintEvent*) {
  QPainter paint(this);
  paint.setRenderHint(QPainter::Antialiasing);
  paint.fillRect(rect(), QColor(0x1a, 0x1d, 0x21));
  if (faded_) paint.setOpacity(0.35);
  const Model& m = modelOf(vehicle_);
  const Vector3d eye = towardEye(), light = Vector3d(-0.3, -0.5, 1).normalized();
  const auto polygon = [&](const Corners& corners) {
    QPolygonF out;
    for (const auto& c : corners) out << project(c);
    return out;
  };

  // The way ahead, on the ground.
  const double tail = m.front, tip = tail + m.across * 0.14, neck = tail + m.across * 0.08, wide = m.across * 0.05;
  paint.setPen(Qt::NoPen);
  paint.setBrush(QColor(0x4a, 0x52, 0x5c));
  paint.drawPolygon(polygon({{tail, -wide / 2, 0},
                             {neck, -wide / 2, 0},
                             {neck, -wide, 0},
                             {tip, 0, 0},
                             {neck, wide, 0},
                             {neck, wide / 2, 0},
                             {tail, wide / 2, 0}}));
  paint.setPen(QColor(0x9a, 0xa4, 0xb0));
  paint.drawText(QRectF(project({tip + m.across * 0.05, 0, 0}) - QPointF(40, 10), QSizeF(80, 20)), Qt::AlignCenter, "Front");

  auto bodies = m.bodies;
  const double r = m.imuSize * 0.36;
  bodies.push_back(cylinder(m.lidar - Vector3d(0, 0, r), m.lidar + Vector3d(0, 0, r), r, kLidar, kLidar));
  // The box is drawn with a proper rotation even if the numbers are not quite one; the arrows show the numbers as they are.
  Matrix3d turn = mounting_.rot;
  if (!rotationProblem(turn).empty()) turn.setIdentity();
  Body imu = box({-0.5, -0.36, -0.16}, {0.5, 0.36, 0.16}, kImu);
  for (auto& f : imu.faces)
    for (auto& c : f.corners) c = m.imu + turn * c * m.imuSize;
  imu.imu = true;
  bodies.push_back(imu);
  for (const auto& body : fromTheBack(std::move(bodies), eye))
    for (std::size_t i = 0; i < body.faces.size(); ++i) {
      const auto& c = body.faces[i].corners;
      const Vector3d normal = (c[1] - c[0]).cross(c[2] - c[1]).normalized();
      if (normal.dot(eye) <= 0) continue;
      const double bright = 0.62 + 0.38 * std::max(0.0, normal.dot(light));
      const QColor& k = body.faces[i].color;
      const QColor shade = QColor::fromRgbF(k.redF() * bright, k.greenF() * bright, k.blueF() * bright);
      paint.setPen(QPen(shade.darker(125), 1));
      paint.setBrush(shade);
      const QPolygonF shape = polygon(c);
      paint.drawPolygon(shape);
      if (!body.imu || i != 4) continue;  // the top, whose writing shows which side is up
      QTransform onFace;
      const QPolygonF page({QPointF(0, 72), QPointF(100, 72), QPointF(100, 0), QPointF(0, 0)});
      if (!QTransform::quadToQuad(page, shape, onFace)) continue;
      paint.save();
      paint.setTransform(onFace, true);
      QFont big = font();
      big.setPixelSize(38), big.setBold(true);
      paint.setFont(big);
      paint.setPen(QColor(0x40, 0x25, 0x05));
      paint.drawText(QRectF(0, 0, 100, 72), Qt::AlignCenter, "IMU");
      paint.restore();
    }

  // The arrows come last, so that nothing hides them.
  const auto axes = [&](const Vector3d& foot, const Matrix3d& directions, double length, double thick, bool dashed) {
    for (int i = 0; i < 3; ++i) {
      const QPointF a = project(foot), b = project(foot + length * directions.col(i)), d = b - a;
      const double size = std::hypot(d.x(), d.y());
      paint.setPen(QPen(kAxes[i], thick, dashed ? Qt::DashLine : Qt::SolidLine, Qt::FlatCap));
      paint.setBrush(kAxes[i]);
      paint.drawLine(a, b);
      const QPointF along = size > 0 ? d / size : QPointF(0, 0), side(-along.y(), along.x());
      paint.setPen(Qt::NoPen);
      if (size < 6)
        paint.drawEllipse(b, 2 * thick, 2 * thick);  // points at the eye, or away from it
      else
        paint.drawPolygon(QPolygonF({b + along * 4 * thick, b + side * 2 * thick, b - side * 2 * thick}));
      if (dashed) continue;
      paint.setPen(kAxes[i]);
      const QPointF at = b + along * (4 * thick + 9);
      paint.drawText(QRectF(at - QPointF(10, 10), QSizeF(20, 20)), Qt::AlignCenter, QString("xyz"[i]));
    }
  };
  axes(m.lidar, Matrix3d::Identity(), m.imuSize * 1.1, 1.5, false);
  axes(m.imu, mounting_.rot, m.imuSize * 2, 3, false);
  if (attitude_) axes(m.imu, mounting_.rpy.transpose(), m.imuSize * 1.6, 2, true);

  // What the IMU measures: white for acceleration (9.81 m/s² as long as its axes), yellow for turning (1 rad/s so).
  const auto measured = [&](const Vector3d& v, double full, const QColor& color, const QString& text, bool arc) {
    const Vector3d end = m.imu + v / full * m.imuSize * 2.4;
    const QPointF a = project(m.imu), b = project(end), d = b - a;
    const double size = std::hypot(d.x(), d.y());
    paint.setPen(QPen(color, 3.5, Qt::SolidLine, Qt::RoundCap));
    paint.drawLine(a, b);
    const QPointF along = size > 0 ? d / size : QPointF(0, 0), side(-along.y(), along.x());
    paint.setPen(Qt::NoPen);
    paint.setBrush(color);
    if (size < 6)
      paint.drawEllipse(b, 6, 6);
    else
      paint.drawPolygon(QPolygonF({b + along * 13, b + side * 6.5, b - side * 6.5}));
    if (arc && v.norm() > 1e-9) {  // the way it turns, around the arrow near its tip
      const Vector3d axis = v.normalized();
      const Vector3d u = (std::abs(axis.z()) < 0.9 ? axis.cross(Vector3d::UnitZ()) : axis.cross(Vector3d::UnitX())).normalized();
      const Vector3d w = axis.cross(u), middle = m.imu + 0.7 * (end - m.imu);
      const double radius = m.imuSize * 0.45;
      QPolygonF ring;
      for (int i = 0; i <= 24; ++i) {
        const double t = i / 24.0 * 1.6 * M_PI;
        ring << project(middle + radius * (std::cos(t) * u + std::sin(t) * w));
      }
      paint.setPen(QPen(color, 2));
      paint.setBrush(Qt::NoBrush);
      paint.drawPolyline(ring);
      const QPointF last = ring.back(), dir = ring.back() - ring[ring.size() - 2];
      const double n = std::hypot(dir.x(), dir.y());
      if (n > 0) {
        const QPointF f = dir / n, s(-f.y(), f.x());
        paint.setPen(Qt::NoPen);
        paint.setBrush(color);
        paint.drawPolygon(QPolygonF({last + f * 9, last + s * 4.5, last - s * 4.5}));
      }
    }
    paint.setPen(color);
    const QPointF at = b + along * 24 + (arc ? side * 44 : QPointF());  // clear of the ring
    paint.drawText(QRectF(at - QPointF(50, 10), QSizeF(100, 20)), Qt::AlignCenter, text);
  };
  if (acceleration_)
    measured(*acceleration_, 9.81, QColor(0xf4, 0xf6, 0xf8), QString("%1 m/s²").arg(acceleration_->norm(), 0, 'f', 2), false);
  if (turning_)
    measured(*turning_, 1.0, QColor(0xff, 0xd6, 0x3a), QString("%1°/s").arg(turning_->norm() / kDegree, 0, 'f', 0), true);

  paint.setPen(QColor(0xc9, 0xd1, 0xd9));
  const QPointF top = project(m.lidar + Vector3d(0, 0, m.imuSize * 1.1));
  paint.drawText(QRectF(top - QPointF(40, 40), QSizeF(80, 18)), Qt::AlignCenter, "Lidar");
}

void MountingPicture::mousePressEvent(QMouseEvent* e) {
  dragged_ = pressed_ = e->pos();
  moved_ = false;
}
void MountingPicture::mouseReleaseEvent(QMouseEvent* e) {
  if (e->button() != Qt::LeftButton) return;
  if (doubled_) {  // the end of a double-click
    doubled_ = false;
    return;
  }
  if (!moved_) click_->start(QApplication::doubleClickInterval());
}
void MountingPicture::mouseMoveEvent(QMouseEvent* e) {
  if (!(e->buttons() & Qt::LeftButton)) return;
  if ((e->pos() - pressed_).manhattanLength() >= 4) moved_ = true;
  if (!moved_) return;  // a shaky click is still a click
  const QPoint d = e->pos() - dragged_;
  dragged_ = e->pos();
  around_ = std::remainder(around_ - 0.5 * d.x(), 360);
  above_ = std::clamp(above_ + 0.5 * d.y(), 0.0, 89.0);  // not from under the ground
  update();
}
void MountingPicture::mouseDoubleClickEvent(QMouseEvent*) {
  click_->stop();
  doubled_ = true;
  around_ = kAround, above_ = kAbove;
  update();
}

ImuView::ImuView(QWidget* parent) : QWidget(parent) {
  setObjectName("imuView");
  auto* column = new QVBoxLayout(this);
  column->setContentsMargins(0, 0, 0, 0);
  auto* vehicle = new QComboBox;
  vehicle->setObjectName("vehicle");
  vehicle->addItems({"Car", "Backpack"});
  vehicle->setToolTip("Only for the picture. Its front is the lidar's x axis.");
  auto* top = new QHBoxLayout;
  top->addWidget(new QLabel("Show on a"));
  top->addWidget(vehicle);
  top->addStretch();
  column->addLayout(top);
  picture_ = new MountingPicture;
  connect(picture_, &MountingPicture::clicked, this, &ImuView::pictureClicked);
  column->addWidget(picture_, 1);
  words_ = new QLabel;
  words_->setObjectName("imuWords");
  problem_ = new QLabel;
  problem_->setObjectName("imuProblem");
  problem_->setStyleSheet("color: #c0392b; font-weight: 600");
  for (auto* l : {words_, problem_}) {
    l->setWordWrap(true);
    l->setAlignment(Qt::AlignLeft | Qt::AlignTop);
    l->setMinimumSize(400, 3 * l->fontMetrics().lineSpacing());  // room for the longest, so that the picture keeps its size
    column->addWidget(l);
  }
  auto* turns = new QHBoxLayout;
  turns->addWidget(new QLabel("Turn 90° about the IMU's"));
  for (int i = 0; i < 3; ++i) {
    const char* names[] = {"turnImuX", "turnImuY", "turnImuZ"};
    turn_[i] = button(names[i], QString("xyz"[i]), "Changes IMU rotation to lidar and IMU attitude rotation together");
    turns->addWidget(turn_[i]);
    connect(turn_[i], &QPushButton::clicked, this, [this, i] { emit edited(turned(mounting_, i)); });
  }
  column->addLayout(turns);
  match_ =
      button("matchAttitude", "Match the attitude to the rotation",
             "Sets IMU attitude rotation to IMU rotation to lidar with rows and columns swapped, which is right for most IMUs");
  column->addWidget(match_);
  connect(match_, &QPushButton::clicked, this, [this] {
    Mounting m = mounting_;
    m.rpy = m.rot.transpose();
    emit edited(m);
  });
  connect(vehicle, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
          [this](int i) { picture_->setVehicle(MountingPicture::Vehicle(i)); });
  setMounting({});
}

void ImuView::setMounting(const Mounting& m) {
  mounting_ = m;
  const std::string rot = rotationProblem(m.rot), rpy = m.hasOrientation ? rotationProblem(m.rpy) : "";
  const double off = rot.empty() && rpy.empty() && m.hasOrientation ? attitudeDisagreement(m) : 0;
  QString problem;
  if (!rot.empty())
    problem = "IMU rotation to lidar: " + QString::fromStdString(rot);
  else if (!rpy.empty())
    problem = "IMU attitude rotation: " + QString::fromStdString(rpy);
  else if (off > 1)
    problem = QString(
                  "The attitude (dashed) is turned %1° from the rotation. That is right only for IMUs that report "
                  "their orientation in other axes than their acceleration, such as the 3DM-GX5-25 in LIO-SAM's example. Click "
                  "the car to check.")
                  .arg(off, 0, 'f', 0);
  problem_->setText(problem);
  words_->setText("The IMU's axes point: " + QString::fromStdString(axesInWords(m.rot)) +
                  ".\nPosition: " + QString::fromStdString(positionInWords(m.position, unit_.meters, unit_.label)) +
                  ". The picture is not to scale.");
  for (auto* b : turn_) b->setEnabled(rot.empty() && rpy.empty());
  match_->setEnabled(rot.empty() && m.hasOrientation && (!rpy.empty() || off > 0.01));
  picture_->setFaded(false);
  picture_->setMounting(m, m.hasOrientation && rpy.empty() && off > 1);
}

void ImuView::setProblem(const QString& text) {
  problem_->setText(text);
  words_->clear();
  for (auto* b : {turn_[0], turn_[1], turn_[2], match_}) b->setEnabled(false);
  picture_->setFaded(true);
}

}  // namespace lio_sam_offline
