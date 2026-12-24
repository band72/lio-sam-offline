#pragma once
#include <QWidget>
#include <optional>

#include "lio_sam_offline/adjustment.hpp"

class QLabel;
class QPushButton;
class QTableWidget;

namespace lio_sam_offline {

// The landmark list and its buttons. Shows what it is given and reports what was asked for.
class LandmarkPanel : public QWidget {
  Q_OBJECT
 public:
  explicit LandmarkPanel(QWidget* parent = nullptr);

  void show(const Map& map, const std::vector<LandmarkError>& errors);
  void setState(bool usable, bool canAdjust, bool canReset, const QString& hint);
  bool placing() const;  // clicking the map should place a landmark
  void stopPlacing();

 signals:
  void importRequested();
  void editRequested(int landmark);
  void removeRequested(int landmark);
  void adjustRequested();
  void resetRequested();

 private:
  int selected() const;
  QTableWidget* table_;
  QPushButton *place_, *import_, *edit_, *remove_, *adjust_, *reset_;
  QLabel* hint_;
  bool usable_ = false;
};

struct LandmarkEntry {
  QString name;
  std::optional<Eigen::Vector3d> surveyed;
};
// Asks for a name and optional surveyed coordinates. Nothing if cancelled. With `fixedName`, only
// the coordinates can be changed.
std::optional<LandmarkEntry> askLandmark(QWidget* parent, const std::vector<Landmark>& existing, const Landmark* fixedName);

}  // namespace lio_sam_offline
