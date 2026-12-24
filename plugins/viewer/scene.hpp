#pragma once
#include <vtkActor.h>
#include <vtkBillboardTextActor3D.h>
#include <vtkGenericOpenGLRenderWindow.h>
#include <vtkNew.h>
#include <vtkOrientationMarkerWidget.h>
#include <vtkRenderWindowInteractor.h>
#include <vtkRenderer.h>
#include <vtkSmartPointer.h>

#include <functional>
#include <optional>
#include <string>
#include <utility>

#include "lio_sam_offline/map_io.hpp"

namespace lio_sam_offline {

enum class Layer { Map, Path, Gps, Landmarks };
constexpr int kLayers = 4;
enum class ColorBy { Height, Intensity };

// What the 3D view shows. Knows nothing about files or buttons.
class Scene {
 public:
  Scene();
  vtkGenericOpenGLRenderWindow* window() { return window_; }
  void attach(vtkRenderWindowInteractor* interactor);  // mouse control and the axes marker

  void watchClicks(vtkRenderWindowInteractor* interactor);  // part of attach()

  void setMap(const MapCloud::Ptr& cloud);
  void setLine(Layer layer, const std::vector<TrajectoryPoint>& points);  // Path or Gps; empty clears it
  void setLandmarks(const std::vector<std::pair<std::string, Eigen::Vector3d>>& landmarks);
  void setVisible(Layer layer, bool visible);
  bool isVisible(Layer layer) { return actor(layer)->GetVisibility(); }
  vtkIdType pointCount(Layer layer);
  void setColorBy(ColorBy mode);
  void setPointSize(int pixels);
  // Number of the visible map point nearest the camera at this pixel (from the bottom left), if any.
  std::optional<std::size_t> pick(int x, int y);
  // Called with the pixel when the left button is pressed and released in one place, not dragged.
  void onClick(std::function<void(int, int)> callback) { onClick_ = std::move(callback); }
  bool viewTouched() const { return touched_; }  // the user moved the camera since frameAll()
  void frameAll();                               // point the camera at everything visible, from above at an angle

 private:
  vtkActor* actor(Layer layer) { return actors_[static_cast<int>(layer)]; }
  void colorMap();

  vtkNew<vtkGenericOpenGLRenderWindow> window_;
  vtkNew<vtkRenderer> renderer_;
  vtkNew<vtkActor> actors_[kLayers];
  std::vector<vtkSmartPointer<vtkBillboardTextActor3D>> names_;
  std::function<void(int, int)> onClick_;
  bool touched_ = false;
  vtkNew<vtkOrientationMarkerWidget> axes_;
  MapCloud::Ptr cloud_;
  ColorBy colorBy_ = ColorBy::Height;
};

}  // namespace lio_sam_offline
