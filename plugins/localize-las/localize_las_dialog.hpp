#pragma once
// Localizing the LAS or LAZ file that is open: its points are picked by clicking in the map, and the coordinates that they
// must have come from a CSV file. Not modal, so that the map can be clicked while it is open.
#include <QDialog>
#include <string>
#include <vector>

#include "las_read.hpp"
#include "localize_las.hpp"

class QCheckBox;
class QGroupBox;
class QLineEdit;
class QPlainTextEdit;
class QPushButton;
class QTableWidget;

namespace lio_sam_offline {

class LasLocalizeDialog : public QDialog {
  Q_OBJECT
 public:
  LasLocalizeDialog(const QString& las, const LasFrame& frame, QWidget* parent);

  void loadTargets(const QString& path);     // name,x,y,z[,use] in the file's units; a wrong file is told in the report
  bool waiting() const;                      // for a click in the map, for the point whose row is current
  void picked(const Eigen::Vector3d& full);  // where that click was, in full coordinates and meters

  const QString& file() const { return las_; }
  const QString& targets() const { return targetsPath_; }
  bool scale() const;
  std::string picks() const;  // the picked points as a CSV file, in the file's units

 signals:
  void loadAsked();
  void saveAsked();
  void lookAsked(Eigen::Vector3d full);
  void pickAsked();  // the next clicks in the map are for points: other tools stand aside

 private:
  void refresh();
  void setSource(int row, const Eigen::Vector3d& full);
  void typed();       // a source point by hand
  void showSource();  // of the current row, in the panel

  QString las_, targetsPath_;
  LasFrame frame_;
  std::vector<Landmark> targets_, picked_;  // in meters
  QTableWidget* table_;
  QCheckBox* scale_;
  QGroupBox* source_;
  QPushButton* pick_;
  QLineEdit* at_[3];
  QPlainTextEdit* report_;
  QPushButton* save_;
};

}  // namespace lio_sam_offline
