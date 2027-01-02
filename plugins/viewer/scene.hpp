#pragma once
#include <vtkActor.h>
#include <vtkActor2D.h>
#include <vtkBillboardTextActor3D.h>
#include <vtkGenericOpenGLRenderWindow.h>
#include <vtkNew.h>
#include <vtkOrientationMarkerWidget.h>
#include <vtkRenderWindowInteractor.h>
#include <vtkRenderer.h>
#include <vtkSmartPointer.h>
#include <vtkTextActor.h>

#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "control_lines.hpp"
#include "las_read.hpp"
#include "lio_sam_offline/path_edit.hpp"

namespace lio_sam_offline {

enum class Layer { Map, Path, Gps, Landmarks, Reference };
constexpr int kLayers = 5;
enum class ColorBy { Height, Intensity, Class, File, Theme1, Theme2, Theme3 };  // Class and File need setLooks()
enum class View { Perspective, Top, Side, Fpv };

// What the 3D view shows. Knows nothing about files or buttons.
class Scene {
 public:
  Scene();
  vtkGenericOpenGLRenderWindow* window() { return window_; }
  void attach(vtkRenderWindowInteractor* interactor);  // mouse control and the axes marker

  void watchClicks(vtkRenderWindowInteractor* interactor);  // part of attach()

  // `heights`: one per point, for the height slice. Without them the slice uses z.
  void setMap(const MapCloud::Ptr& cloud, std::vector<float> heights = {});
  void setLine(Layer layer, const std::vector<TrajectoryPoint>& points);  // Path, Gps or Reference; empty clears it
  void setLandmarks(const std::vector<std::pair<std::string, Eigen::Vector3d>>& landmarks);
  void setVisible(Layer layer, bool visible);
  bool isVisible(Layer layer) const { return actor(layer)->GetVisibility(); }

  // The trajectory editor: only the path with all its nodes, the landmarks and their ties, over a grid. Seen from above; the
  // window leaves it before it chooses another view.
  void setEditor(bool on);
  bool isEditor() const { return editor_; }
  void setGrid(bool on) { grid_ = on; }
  bool hasGrid() const { return grid_; }
  double gridStep() const { return gridStep_; }  // between its lines, in the unit of the coordinates. 0: none drawn
  void setCoordinates(const Eigen::Vector3d& origin, double meters);  // of the grid: what to add, and one unit in meters
  struct Tie {
    Eigen::Vector3d scanner, shown;          // the lead line
    std::optional<Eigen::Vector3d> control;  // and from `shown` on to here, the difference
    bool check;
    TieRole role;  // colors the node at `scanner`, and the surveyed point
  };
  void setTies(const std::vector<Tie>& ties);
  std::size_t tiedNodes(TieRole role) const;  // how many nodes are drawn in its color
  // A node of the path is dragged this far, in meters; with `done` when it is let go. No distance: it was only clicked.
  void onNode(std::function<void(std::size_t, const Eigen::Vector2d&, bool done)> callback) { onNode_ = std::move(callback); }
  // Places of the editor's scans: ticks on the path that can be clicked, to choose one.
  void setScans(const std::vector<Eigen::Vector3d>& places);
  // One of those was clicked: its number in that list. A node within reach comes first.
  void onScan(std::function<void(std::size_t)> callback) { onScan_ = std::move(callback); }
  vtkIdType pointCount(Layer layer);
  void setColorBy(ColorBy mode);
  // The classes and colors of a LAS file's points, for the map that is shown next. Null: none.
  void setLooks(std::shared_ptr<const LasInfo> looks) { looks_ = std::move(looks); }
  // For something drawn in colors of its own: the map turns dark gray, and the path is left out.
  void setBackdrop(bool on);
  bool isBackdrop() const { return backdrop_; }
  void setPointSize(int pixels);
  // Number of the visible map point nearest the camera at this pixel (from the bottom left), if any.
  std::optional<std::size_t> pick(int x, int y) const;
  // Called with the pixel when the left button is pressed and released in one place, not dragged.
  void onClick(std::function<void(int, int)> callback) { onClick_ = std::move(callback); }
  // Called with the pixel when the mouse moves without a button.
  void onHover(std::function<void(int, int)> callback) { onHover_ = std::move(callback); }
  Eigen::Vector2d fromAbove(int x, int y) const;                 // x and y of the map at this pixel, in the top view
  bool shows(std::size_t point) const { return within(point); }  // of the map: not hidden by the slice
  vtkRenderer* renderer() const { return renderer_; }            // for plugins that draw something of their own
  // Number of the path position nearest this pixel, if the path passes close to it.
  std::optional<std::size_t> pickPath(int x, int y);

  // Top looks straight down with y up, and Side looks level with z up; neither has perspective or can be turned.
  // Choosing Side again goes on to the next side. Keeps what is in the middle of the picture.
  // Fpv is what the scanner saw: from the path, looking the way it went. Needs a path; without one nothing changes.
  void setView(View view);
  View view() const { return view_; }
  void setFlat(bool flat) { setView(flat ? View::Top : View::Perspective); }
  bool isFlat() const { return view_ == View::Top; }
  // Shows and picks only points between these heights. Nothing: all points.
  void setSlice(std::optional<std::pair<float, float>> slice);
  std::size_t shownPoints() const { return shown_; }
  // Where on the path the first person view is: a position number, or between two. Kept while in other views.
  void setAlong(double position);
  double along() const { return along_; }
  std::size_t pathSize() const { return track_.size(); }
  void ride(double meters);           // along the path, backward if negative
  void look(double left, double up);  // turns the first person view by these angles in radians
  // Called when the mouse wheel has moved the first person view.
  void onRide(std::function<void()> callback) { onRide_ = std::move(callback); }
  void zoomTo(const Eigen::Vector3d& place);  // the same from close by, or as close as it is already
  void lookAt(const Eigen::Vector3d& place);  // moves the view without turning it

  // Highlights part of the path, drawn over everything else. Empty clears it.
  void setSelection(const std::vector<TrajectoryPoint>& points);
  // Marks one place, such as the path position pointed at in a graph.
  void setMarker(std::optional<Eigen::Vector3d> place);
  // Handles to move and turn the selection: what can be seen in the top or side view, every axis otherwise.
  void setHandles(std::optional<Eigen::Vector3d> center);
  // Called while a handle is dragged, and once more with `done` when it is let go.
  void onDrag(std::function<void(const PathChange&, bool done)> callback) { onDrag_ = std::move(callback); }
  Eigen::Vector2d toPixels(const Eigen::Vector3d& place) const;
  double handleSize();  // meters; the arrows are this long, the rings 0.7 times this in radius

  bool viewTouched() const { return touched_; }  // the user moved the camera since frameAll()
  void frameAll();                               // point the camera at everything visible, from above at an angle

 private:
  Eigen::Vector3d eyeDirection() const;  // from what is looked at to the camera
  int facing() const;                    // the axis that points at the viewer, or -1 in perspective
  vtkActor* actor(Layer layer) const { return actors_[static_cast<int>(layer)]; }
  void showLayers();
  void showNodes();
  void drawGrid();
  Eigen::Vector3d placeAt(double position) const;
  void placeEye();
  void colorMap();
  void showPoints();  // those within the slice
  bool within(std::size_t point) const;
  struct Handle {
    enum Kind { Shift, Turn, Plane } kind;
    int axis;                              // the one moved along or turned about; for Plane, the one that stays
    std::vector<Eigen::Vector3d> outline;  // for a center at 0 and a size of 1
  };
  std::vector<Handle> handles() const;
  void drawHandles();
  bool grab(int x, int y);
  std::optional<std::size_t> pickScan(int x, int y);  // the editor's tick at this pixel
  PathChange dragged(int x, int y);
  Eigen::Matrix<double, 4, 4, Eigen::RowMajor> projection() const;

  vtkNew<vtkGenericOpenGLRenderWindow> window_;
  vtkNew<vtkRenderer> renderer_;
  vtkNew<vtkActor> actors_[kLayers], selection_, handlesActor_, marker_;
  std::vector<vtkSmartPointer<vtkBillboardTextActor3D>> names_;
  bool wanted_[kLayers] = {true, true, true, true, true};  // by the user; the editor hides some all the same
  bool editor_ = false, grid_ = true, backdrop_ = false;
  vtkNew<vtkActor> scans_, nodes_, tiedChecks_, tiedControls_, leads_, differences_, controls_, checks_;
  vtkNew<vtkActor2D> gridLines_;
  std::vector<vtkSmartPointer<vtkTextActor>> gridTexts_;
  double gridStep_ = 0, meters_ = 1;
  Eigen::Vector3d origin_{0, 0, 0};
  std::vector<Eigen::Vector3d> scanPlaces_;
  std::optional<std::size_t> heldNode_;
  std::function<void(std::size_t)> onScan_;
  std::function<void(std::size_t, const Eigen::Vector2d&, bool)> onNode_;
  std::function<void(int, int)> onClick_, onHover_;
  std::function<void(const PathChange&, bool)> onDrag_;
  std::function<void()> onRide_;
  bool touched_ = false;
  View view_ = View::Perspective;
  int side_ = 0;  // quarter turns from looking along y
  std::vector<Eigen::Vector3d> track_;
  double along_ = 0, lookLeft_ = 0, lookUp_ = 0;  // for Fpv; radians from the way the path goes
  double outsideAngle_ = 30;                      // the other views' lens, in degrees
  std::vector<float> heights_;
  std::optional<std::pair<float, float>> slice_;
  std::size_t shown_ = 0;
  std::optional<Eigen::Vector3d> center_;
  std::optional<Handle> held_;
  Eigen::Vector2d heldAt_{0, 0}, last_{0, 0};
  double turned_ = 0;
  vtkNew<vtkOrientationMarkerWidget> axes_;
  MapCloud::Ptr cloud_;
  ColorBy colorBy_ = ColorBy::Height;
  std::shared_ptr<const LasInfo> looks_;
};

}  // namespace lio_sam_offline
