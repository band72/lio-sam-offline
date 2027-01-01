#pragma once
#include <QDialog>

#include "georeference_dialog.hpp"
#include "track_check.hpp"
#include "track_file.hpp"

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QRadioButton;

namespace lio_sam_offline {

// How a reference is to be read and compared.
struct ReferenceSettings {
  TrackFileOptions file;
  Eigen::Vector3d lever = Eigen::Vector3d::Zero();  // the point it is of, in the lidar's axes, meters
  double timeOffset = 0;                            // seconds to add to its times
  bool findOffset = false;                          // find timeOffset from the shapes instead
};

// Asks what a trajectory file does not say itself. `track` is what it holds as far as is known, to say what was found.
class ReferenceDialog : public SystemDialog {
  Q_OBJECT
 public:
  ReferenceDialog(const QString& name, const Track& track, const Map& map, const ReferenceSettings& last,
                  QWidget* parent = nullptr);
  ReferenceSettings settings() const;

 private:
  bool places_;
  QComboBox* clock_;
  QDoubleSpinBox *offset_, *at_[3];
  double meters_ = 1;  // in one of the lever numbers
  Eigen::Vector3d lever_{0, 0, 0};
  QCheckBox* find_;
};

// Asks how far to trust the reference.
class CorrectDialog : public QDialog {
  Q_OBJECT
 public:
  CorrectDialog(const Track& reference, const Comparison* comparison, bool placed, const LengthUnit& unit,
                QWidget* parent = nullptr);
  double sigma() const;  // meters; 0: as the file says

 private:
  double unit_;
  QRadioButton *own_, *typed_;
  QDoubleSpinBox* sigma_;
};

// Asks which positions of the path to export.
class PathExportDialog : public QDialog {
  Q_OBJECT
 public:
  // `path`: the file to write. Its format decides whether the outline can be closed.
  explicit PathExportDialog(const Map& map, const QString& path, QWidget* parent = nullptr);
  Sampling sampling() const;
  bool closed() const;

 private:
  QRadioButton *keyframes_, *scans_, *fixed_;
  QDoubleSpinBox* rate_;
  QCheckBox* closed_;
};

}  // namespace lio_sam_offline
