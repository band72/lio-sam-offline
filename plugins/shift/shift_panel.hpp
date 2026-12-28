#pragma once
#include <QElapsedTimer>
#include <QWidget>

#include <optional>

#include "coordinates.hpp"
#include "shift.hpp"

class QCheckBox;
class QComboBox;
class QLabel;
class QPushButton;
class QSlider;
class QTimer;
class QToolButton;

namespace lio_sam_offline {

class TrackGraph;

// What the path is compared with: before Adjust bent it, before whatever changed it last, or as the map was opened.
enum class ShiftSince { Adjust, LastChange, Opened };

// The controls of the path shift view, with a graph and the figures. Draws nothing in the map itself.
class ShiftPanel : public QWidget {
  Q_OBJECT
 public:
  explicit ShiftPanel(QWidget* parent = nullptr);

  void setChoices(bool adjust, bool lastChange, bool opened);  // which can be compared with
  void setSince(ShiftSince since);
  ShiftSince since() const;
  void show(const PathShift& shift, const LengthUnit& unit);
  ShiftPart part() const;
  ShiftLines lines() const;
  int enlarged() const;
  double progress() const;  // 0 to 1
  void play();              // from the start
  void stop();              // at the end
  bool opensByItself() const;

 signals:
  void sinceChanged();
  void changed();              // how it should be drawn
  void hovered(int keyframe);  // -1: none
  void picked(int keyframe);
  void pictureRequested();
  void closeRequested();

 private:
  void refresh();

  std::optional<PathShift> shift_;
  LengthUnit unit_{1, "m", "m"};
  QComboBox *since_, *part_, *lines_, *enlarge_;
  QToolButton* play_;
  QSlider* slider_;
  QLabel* figures_;
  QPushButton* largest_;
  QCheckBox* auto_;
  TrackGraph* graph_;
  QTimer* timer_;
  QElapsedTimer clock_;
};

}  // namespace lio_sam_offline
