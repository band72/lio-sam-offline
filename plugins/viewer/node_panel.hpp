#pragma once
#include <Eigen/Core>
#include <QWidget>

#include "coordinates.hpp"

class QCheckBox;
class QDoubleSpinBox;
class QLabel;
class QPushButton;
class QSpinBox;

namespace lio_sam_offline {

// The controls of the trajectory editor: which node, where it is, and what can be done with it.
class NodePanel : public QWidget {
  Q_OBJECT
 public:
  explicit NodePanel(QWidget* parent = nullptr);
  // `place`: full coordinates in metres.
  void show(int node, int nodes, const Eigen::Vector3d& place, const LengthUnit& unit);
  void setUsable(bool usable);
  double fade() const;  // metres

 signals:
  void nodeChosen(int node);
  void moveRequested(const Eigen::Vector3d& place);  // full coordinates in metres
  void deleteRequested();
  void gridToggled(bool on);
  void closeRequested();

 private:
  QSpinBox* node_;
  QDoubleSpinBox *at_[3], *fade_;
  QLabel *labels_[3], *of_;
  QPushButton *move_, *delete_;
  Eigen::Vector3d place_{0, 0, 0};
  double shown_[3] = {0, 0, 0};
  double unit_ = 1;
};

}  // namespace lio_sam_offline
