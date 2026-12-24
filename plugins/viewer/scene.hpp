#pragma once
#include <vtkActor.h>
#include <vtkGenericOpenGLRenderWindow.h>
#include <vtkNew.h>
#include <vtkOrientationMarkerWidget.h>
#include <vtkRenderWindowInteractor.h>
#include <vtkRenderer.h>

#include "lio_sam_offline/map_io.hpp"

namespace lio_sam_offline {

enum class Layer { Map, Path, Gps };
enum class ColorBy { Height, Intensity };

// What the 3D view shows. Knows nothing about files or buttons.
class Scene {
 public:
  Scene();
  vtkGenericOpenGLRenderWindow* window() { return window_; }
  void attach(vtkRenderWindowInteractor* interactor);  // mouse control and the axes marker

  void setMap(const MapCloud::Ptr& cloud);
  void setLine(Layer layer, const std::vector<TrajectoryPoint>& points);  // Path or Gps; empty clears it
  void setVisible(Layer layer, bool visible);
  bool isVisible(Layer layer) { return actor(layer)->GetVisibility(); }
  vtkIdType pointCount(Layer layer);
  void setColorBy(ColorBy mode);
  void setPointSize(int pixels);
  void frameAll();  // point the camera at everything visible, from above at an angle

 private:
  vtkActor* actor(Layer layer) { return actors_[static_cast<int>(layer)]; }
  void colorMap();

  vtkNew<vtkGenericOpenGLRenderWindow> window_;
  vtkNew<vtkRenderer> renderer_;
  vtkNew<vtkActor> actors_[3];
  vtkNew<vtkOrientationMarkerWidget> axes_;
  MapCloud::Ptr cloud_;
  ColorBy colorBy_ = ColorBy::Height;
};

}  // namespace lio_sam_offline
