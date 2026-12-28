#pragma once
#include "coordinates.hpp"
#include <QWidget>
#include <optional>

#include "lio_sam_offline/adjustment.hpp"

class QLabel;
class QListWidget;
class QPushButton;
class QTableWidget;

namespace lio_sam_offline {

// The landmark list and its buttons. Shows what it is given and reports what was asked for.
class LandmarkPanel : public QWidget {
  Q_OBJECT
 public:
  explicit LandmarkPanel(QWidget* parent = nullptr);

  void show(const Map& map, const std::vector<LandmarkError>& errors);
  void showAdvice(const std::vector<Advice>& advice);
  void setState(bool usable, bool canAdjust, bool canReset, const QString& hint);
  bool placing() const;  // clicking the map should place a landmark
  void stopPlacing();

 signals:
  void placingToggled(bool on);
  void placeRequested(int keyframe);  // look at this part of the path
  void importRequested();
  void editRequested(int landmark);
  void removeRequested(int landmark);
  void checkToggled(int landmark, bool check);
  void correctionsChanged(int landmark, bool horizontal, bool height);  // what Adjust is to correct there
  void adjustRequested();
  void moveWholeRequested();
  void resetRequested();

 private:
  int selected() const;
  void selectionChanged();
  void enableBoxes();
  QTableWidget* table_;
  QPushButton *place_, *import_, *edit_, *remove_, *check_, *adjust_, *reset_, *whole_;
  QLabel* hint_;
  QListWidget* advice_;
  bool usable_ = false;
  std::vector<bool> checks_;  // one per row
};

struct LandmarkEntry {
  QString name;
  std::optional<Eigen::Vector3d> surveyed;
  bool hasHeight = true;
};
// Asks for a name and optional surveyed coordinates. Nothing if cancelled. With `fixedName`, only
// the coordinates can be changed. People see `unit`; the entry is in metres.
std::optional<LandmarkEntry> askLandmark(QWidget* parent, const std::vector<Landmark>& existing, const Landmark* fixedName,
                                         const LengthUnit& unit);

}  // namespace lio_sam_offline
