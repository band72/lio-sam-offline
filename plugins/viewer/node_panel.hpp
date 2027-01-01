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
  // `place`: full coordinates in meters.
  void show(int node, int nodes, const Eigen::Vector3d& place, const LengthUnit& unit);
  void setUsable(bool usable);
  void setUnit(const LengthUnit& unit);  // of the lengths shown; they stay the same lengths
  void setTied(const QString& about);    // the control and check points that the shown node is tied to
  // The chosen scan, which Insert node makes a node; empty: none. `recorded`: the map has scans to choose.
  void setScan(const QString& about, bool recorded = true);
  double fade() const;  // meters

 signals:
  void nodeChosen(int node);
  void moveRequested(const Eigen::Vector3d& place);  // full coordinates in meters
  void deleteRequested();
  void insertRequested();
  void gridToggled(bool on);
  void closeRequested();

 private:
  QSpinBox* node_;
  QDoubleSpinBox *at_[3], *fade_;
  QLabel *labels_[3], *of_, *scan_, *tied_;
  QPushButton *move_, *delete_, *insert_;
  bool usable_ = true;
  Eigen::Vector3d place_{0, 0, 0};
  double shown_[3] = {0, 0, 0};
  QLabel* blend_;
  double unit_ = 1;
  double fadeMeters_ = 10;
};

}  // namespace lio_sam_offline
