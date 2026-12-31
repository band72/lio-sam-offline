#pragma once
#include <vtkActor2D.h>
#include <vtkNew.h>
#include <vtkRenderer.h>
#include <vtkSmartPointer.h>

#include <QWidget>
#include <optional>

#include "area.hpp"
#include "coordinates.hpp"

class QLabel;
class QPushButton;

namespace lio_sam_offline {

// The panel for the approved area, and its dotted outline over the map.
class AreaTool : public QWidget {
  Q_OBJECT
 public:
  explicit AreaTool(vtkRenderer* renderer);
  ~AreaTool() override;
  // `origin`: full coordinates of the map's zero. `floor`: the height the outline is drawn at.
  void setMap(const std::optional<Eigen::Vector3d>& origin, const LengthUnit& unit, double floor);
  const Outline& corners() const { return corners_; }  // metres, in the map's own frame
  void add(const Eigen::Vector2d& corner);
  void removeLast();
  void clear();
  // Errors are told by failed().
  void save(const QString& path);
  void open(const QString& path);
  int dots() const { return dots_; }  // drawn the last time

 signals:
  void openAsked();
  void saveAsked();
  void changed();
  void failed(const QString& why);

 private:
  void refresh();
  void draw();  // the dots are spaced on the screen, so again for each picture

  vtkSmartPointer<vtkRenderer> renderer_;
  unsigned long watching_ = 0;
  vtkNew<vtkActor2D> actor_;
  Outline corners_;
  Eigen::Vector3d origin_ = Eigen::Vector3d::Zero();
  LengthUnit unit_{1, "m", "metres"};
  double floor_ = 0;
  int dots_ = 0;
  QLabel* size_;
  QPushButton *save_, *remove_, *clear_;
};

}  // namespace lio_sam_offline
