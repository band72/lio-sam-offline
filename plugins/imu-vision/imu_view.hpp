#pragma once
#include <QWidget>

#include "coordinates.hpp"
#include "mounting.hpp"

class QLabel;
class QPushButton;

namespace lio_sam_offline {

// The drawing: a vehicle with the lidar and the IMU on it, as seen from any side. Sizes are not to scale.
class MountingPicture : public QWidget {
  Q_OBJECT
 public:
  enum class Vehicle { Car, Backpack };
  explicit MountingPicture(QWidget* parent = nullptr);

  void setVehicle(Vehicle vehicle);
  void setMounting(const Mounting& mounting, bool attitude);  // `attitude`: also draw the axes of `rpy`
  void setFaded(bool faded);                                  // while the numbers cannot be read
  // Where the tip of an axis of the IMU is drawn, relative to the axis's foot.
  QPointF arrow(int axis) const;
  QSize sizeHint() const override { return {420, 380}; }

 protected:
  void paintEvent(QPaintEvent*) override;
  void mousePressEvent(QMouseEvent*) override;
  void mouseMoveEvent(QMouseEvent*) override;
  void mouseDoubleClickEvent(QMouseEvent*) override;

 private:
  Eigen::Vector3d towardEye() const;
  QPointF project(const Eigen::Vector3d& p) const;

  Vehicle vehicle_ = Vehicle::Car;
  Mounting mounting_;
  bool attitude_ = false, faded_ = false;
  double around_, above_;  // the eye, in degrees
  QPoint dragged_;
};

// The picture with what it means in words, and buttons that turn the IMU.
class ImuView : public QWidget {
  Q_OBJECT
 public:
  explicit ImuView(QWidget* parent = nullptr);
  void setMounting(const Mounting& mounting);
  void setUnit(const LengthUnit& unit) { unit_ = unit; }  // of the position in words; set before setMounting()
  void setProblem(const QString& text);                   // the numbers cannot be read; keeps the last picture, faded

 signals:
  void edited(const Mounting& mounting);

 private:
  Mounting mounting_;
  LengthUnit unit_{1, "m", "meters"};
  MountingPicture* picture_;
  QLabel *words_, *problem_;
  QPushButton *turn_[3], *match_;
};

}  // namespace lio_sam_offline
