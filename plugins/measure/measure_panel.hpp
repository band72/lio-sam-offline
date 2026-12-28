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

  void add(const Eigen::Vector2d& at);  // the next place: of the unfinished measurement, or of a new one
  void finish();                        // the unfinished one; dropped if it has too few places
  void removeLast();                    // the last place, or without an unfinished measurement the last of those
  void clear();
  bool measuring() const { return !all_.empty() && !all_.back().done; }
  const std::vector<Measurement>& all() const { return all_; }
  void point(const std::optional<Eigen::Vector2d>& cursor);  // shows the length up to there

  void setSnaps(bool on);  // only what the switch shows
  LengthUnit unit() const;
  void setFeet(bool feet);
  // What to add for full coordinates; nothing if the map is not in survey coordinates, so that it has no north.
  void setOrigin(const std::optional<Eigen::Vector2d>& origin);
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
  std::optional<Eigen::Vector2d> cursor_, origin_;
  QComboBox *kind_, *unit_;
  QCheckBox* snap_;
  QLabel *now_, *hint_;
  QTableWidget* list_;
  QPushButton *finish_, *remove_, *clear_, *copy_;
};

}  // namespace lio_sam_offline
