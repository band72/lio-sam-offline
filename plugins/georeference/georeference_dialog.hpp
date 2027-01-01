#pragma once
#include <QDialog>

#include "system_picker.hpp"

class QDialogButtonBox;
class QDoubleSpinBox;
class QFormLayout;

namespace lio_sam_offline {

// Asks for a coordinate system and units.
class SystemDialog : public QDialog {
  Q_OBJECT
 public:
  SystemDialog(const QString& title, const QString& about, int epsg, Units units, const std::optional<Place>& place,
               const QString& none, QWidget* parent = nullptr);
  int epsg() const { return picker_->epsg().value_or(0); }
  Units units() const { return units_->units(); }
  void hideUnits();  // where no file is read, there is nothing to state
  // `units` for the system `epsg`; with another system chosen, that system's own.
  void unitsFollowSystem(int epsg, Units units);

 protected:
  QFormLayout* form_;  // the buttons are its last row
  SystemPicker* picker_;
  UnitsBox* units_;
};

// Asks how to georeference with GPS.
class GeoreferenceDialog : public SystemDialog {
  Q_OBJECT
 public:
  GeoreferenceDialog(int epsg, Units units, const std::optional<Place>& place, const Eigen::Vector3d& antenna,
                     QWidget* parent = nullptr);
  Eigen::Vector3d antenna() const;  // meters

 private:
  QDoubleSpinBox* at_[3];
  double meters_ = 1;  // in one of the numbers shown
  Eigen::Vector3d start_{0, 0, 0};
};

}  // namespace lio_sam_offline
