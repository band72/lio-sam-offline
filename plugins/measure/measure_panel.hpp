#pragma once
#include <QWidget>

#include <optional>

#include "measure.hpp"

class QCheckBox;
class QComboBox;
class QLabel;
class QPushButton;
class QTableWidget;

namespace lio_sam_offline {

// The controls of the measuring tool, and the measurements made with it. Knows nothing about the view: the window passes on
// where was clicked, and draws what all() returns.
class MeasurePanel : public QWidget {
  Q_OBJECT
 public:
  explicit MeasurePanel(QWidget* parent = nullptr);

  // The next place: of the unfinished measurement, or of a new one. With a height in 3D.
  void add(const Eigen::Vector2d& at, std::optional<double> height = {});
  void setSolid(bool on);  // 3D: no areas. Finishes the unfinished one
  void finish();           // the unfinished one; dropped if it has too few places
  void removeLast();       // the last place, or without an unfinished measurement the last of those
  void clear();
  bool measuring() const { return !all_.empty() && !all_.back().done; }
  const std::vector<Measurement>& all() const { return all_; }
  // Shows the length up to there.
  void point(const std::optional<Eigen::Vector2d>& cursor, std::optional<double> height = {});

  void setSnaps(bool on);  // only what the switch shows
  LengthUnit unit() const { return unit_; }
  void setUnit(const LengthUnit& unit);  // the map's
  // What to add for full coordinates; nothing if the map is not in survey coordinates, so that it has no north.
  void setOrigin(const std::optional<Eigen::Vector3d>& origin);
  QString table() const;  // see measurementTable()

 signals:
  void changed();
  void closeRequested();
  void snapsToggled(bool on);

 private:
  MeasureKind kind() const;
  void refresh();
  QString describe(const Measurement& m) const;

  std::vector<Measurement> all_;
  std::optional<Eigen::Vector2d> cursor_;
  std::optional<Eigen::Vector3d> origin_;
  std::optional<double> cursorHeight_;
  bool solid_ = false;
  QComboBox* kind_;
  LengthUnit unit_{1, "m", "meters"};
  QCheckBox* snap_;
  QLabel *now_, *hint_;
  QTableWidget* list_;
  QPushButton *finish_, *remove_, *clear_, *copy_;
};

}  // namespace lio_sam_offline
