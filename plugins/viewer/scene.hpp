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
#include <vector>

#include "lio_sam_offline/path_edit.hpp"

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

  // `heights`: one per point, for the height slice. Without them the slice uses z.
  void setMap(const MapCloud::Ptr& cloud, std::vector<float> heights = {});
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
  // Number of the path position nearest this pixel, if the path passes close to it.
  std::optional<std::size_t> pickPath(int x, int y);

  // Straight down with y up and no perspective, or a free view. Keeps what is in the middle of the picture.
  void setFlat(bool flat);
  bool isFlat() const { return flat_; }
  // Shows and picks only points between these heights. Nothing: all points.
  void setSlice(std::optional<std::pair<float, float>> slice);
  std::size_t shownPoints() const { return shown_; }
  void lookAt(const Eigen::Vector3d& place);  // moves the view without turning it

  // Highlights part of the path, drawn over everything else. Empty clears it.
  void setSelection(const std::vector<TrajectoryPoint>& points);
  // Handles to move and turn the selection: x, y and heading in the flat view, every axis otherwise.
  void setHandles(std::optional<Eigen::Vector3d> centre);
  // Called while a handle is dragged, and once more with `done` when it is let go.
  void onDrag(std::function<void(const PathChange&, bool done)> callback) { onDrag_ = std::move(callback); }
  Eigen::Vector2d toPixels(const Eigen::Vector3d& place);
  double handleSize();  // metres; the arrows are this long, the rings 0.7 times this in radius

  bool viewTouched() const { return touched_; }  // the user moved the camera since frameAll()
  void frameAll();                               // point the camera at everything visible, from above at an angle

 private:
  vtkActor* actor(Layer layer) { return actors_[static_cast<int>(layer)]; }
  void colorMap();
  void showPoints();  // those within the slice
  bool within(std::size_t point) const;
  struct Handle {
    enum Kind { Shift, Turn, Plane } kind;
    int axis;                              // the one moved along or turned about; for Plane, the one that stays
    std::vector<Eigen::Vector3d> outline;  // for a centre at 0 and a size of 1
  };
  std::vector<Handle> handles() const;
  void drawHandles();
  bool grab(int x, int y);
  PathChange dragged(int x, int y);
  Eigen::Matrix<double, 4, 4, Eigen::RowMajor> projection();

  vtkNew<vtkGenericOpenGLRenderWindow> window_;
  vtkNew<vtkRenderer> renderer_;
  vtkNew<vtkActor> actors_[kLayers], selection_, handlesActor_;
  std::vector<vtkSmartPointer<vtkBillboardTextActor3D>> names_;
  std::function<void(int, int)> onClick_;
  std::function<void(const PathChange&, bool)> onDrag_;
  bool touched_ = false, flat_ = false;
  std::vector<float> heights_;
  std::optional<std::pair<float, float>> slice_;
  std::size_t shown_ = 0;
  std::optional<Eigen::Vector3d> centre_;
  std::optional<Handle> held_;
  Eigen::Vector2d heldAt_{0, 0}, last_{0, 0};
  double turned_ = 0;
  vtkNew<vtkOrientationMarkerWidget> axes_;
  MapCloud::Ptr cloud_;
  ColorBy colorBy_ = ColorBy::Height;
};

}  // namespace lio_sam_offline
