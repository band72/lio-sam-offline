#pragma once
#include <QWidget>

#include "coordinates.hpp"
#include "lio_sam_offline/path_edit.hpp"

class QDoubleSpinBox;
class QLabel;
class QPushButton;

namespace lio_sam_offline {

// Buttons and numbers for editing a stretch of the path. Shows what it is given and reports what was asked for.
class PathPanel : public QWidget {
  Q_OBJECT
 public:
  explicit PathPanel(QWidget* parent = nullptr);

  bool selecting() const;  // clicking the path should choose the ends of a stretch
  void stopSelecting();
  void setState(bool usable, bool selected, bool flat, const QString& info);
  void setUnit(const LengthUnit& unit);  // of the lengths shown; they stay the same lengths
  void showChange(const PathChange& change);
  PathChange change() const;
  double fade() const;        // meters
  double smoothOver() const;  // meters

 signals:
  void selectingToggled(bool on);
  void moveRequested();
  void deleteRequested();
  void smoothRequested();
  void clearRequested();

 private:
  QPushButton *select_, *clear_, *move_, *delete_, *smooth_;
  QDoubleSpinBox *shift_[3], *turn_[3], *fade_, *smoothOver_;
  QLabel* info_;
  QLabel* lengths_[5];  // the names of the shifts, the blend and the smoothing length
  LengthUnit unit_{1, "m", "meters"};
  double fadeMeters_ = -1, overMeters_ = -1;  // before the unit was last changed; -1: never
};

}  // namespace lio_sam_offline
