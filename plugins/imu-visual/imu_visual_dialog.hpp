#pragma once
// IMU visual: what the IMU measured in the recording, shown on the vehicle in the lidar's axes, and its rotation solved
// from standing still and pulling away.
#include <QDialog>

#include "imu_solve.hpp"
#include "mounting.hpp"

class QCheckBox;
class QComboBox;
class QLabel;
class QPushButton;
class QRadioButton;
class QSlider;
class QTimer;

namespace lio_sam_offline {

class MountingPicture;
class ImuPlot;

class ImuVisualDialog : public QDialog {
  Q_OBJECT
 public:
  // `page`: the rotation on the IMU page now, which the arrows can also follow.
  ImuVisualDialog(ImuTrace trace, const Mounting& page, QWidget* parent = nullptr);
  const SolvedMounting& solved() const { return solved_; }
  Eigen::Matrix3d chosenRot() const;  // rounded to right angles if that is checked

 signals:
  void chosen(const Eigen::Matrix3d& rot, const Eigen::Matrix3d& rpy);

 private:
  void solve();
  void showTime();
  Eigen::Matrix3d shownRot() const;  // what the arrows follow
  bool keepsAttitude() const;        // the page's attitude differs from its rotation on purpose, so that offset is kept
  Eigen::Matrix3d attitudeFor(const Eigen::Matrix3d& rot) const;  // extrinsicRPY to go with `rot`

  ImuTrace trace_;
  Mounting page_;
  ImuStretch still_, away_;
  SolvedMounting solved_;
  MountingPicture* picture_;
  ImuPlot* plot_;
  QSlider* time_;
  QTimer* play_;
  QPushButton *playButton_, *use_, *copy_;
  QRadioButton *markStill_, *markPull_;
  QCheckBox* round_;
  bool roundWanted_ = true;
  QComboBox* using_;
  QLabel *now_, *words_, *matrices_;
};

}  // namespace lio_sam_offline
