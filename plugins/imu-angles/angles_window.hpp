#pragma once
// Angles and directions: the lidar's axes with Roll+, Pitch+ and Yaw+, beside the IMU's axes from extrinsicRot with its
// own Roll+, Pitch+ and Yaw+ from extrinsicRPY, as LIO-SAM's README draws them to check the mounting.
#include <QDialog>

#include "mounting.hpp"

class QLabel;

namespace lio_sam_offline {

class AnglesPicture;

class AnglesWindow : public QDialog {
  Q_OBJECT
 public:
  explicit AnglesWindow(QWidget* parent = nullptr);
  void setMounting(const Mounting& m);
  void setProblem(const QString& text);  // the rows cannot be read: nothing of the IMU is drawn
  bool showsImu() const;                 // its axes are drawn
  bool showsTurns() const;               // its Roll+, Pitch+ and Yaw+ are drawn

 signals:
  void checkAsked();  // Check with the recording

 private:
  AnglesPicture* picture_;
  QLabel* words_;
};

}  // namespace lio_sam_offline
