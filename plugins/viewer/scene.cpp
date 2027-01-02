#include "scene.hpp"

#include "color_themes.hpp"

#include <limits>
#include <vtkAxesActor.h>
#include <vtkCallbackCommand.h>
#include <vtkCamera.h>
#include <vtkCellArray.h>
#include <vtkCellData.h>
#include <vtkColorTransferFunction.h>
#include <vtkFloatArray.h>
#include <vtkIdTypeArray.h>
#include <vtkInteractorStyleTrackballCamera.h>
#include <vtkMatrix4x4.h>
#include <vtkObjectFactory.h>
#include <vtkPointData.h>
#include <vtkPoints.h>
#include <vtkPolyData.h>
#include <vtkPolyDataMapper.h>
#include <vtkPolyDataMapper2D.h>
#include <vtkProperty2D.h>
#include <vtkProperty.h>
#include <vtkTextProperty.h>
#include <vtkUnsignedCharArray.h>

#include <algorithm>
#include <cmath>

namespace lio_sam_offline {
namespace {

vtkPolyDataMapper* mapperOf(vtkActor* actor) { return vtkPolyDataMapper::SafeDownCast(actor->GetMapper()); }

// Turns the view like the standard style, and also reports clicks. While the button is down the
// standard style keeps all events to itself, so an outside listener would miss the release.
class ClickableStyle : public vtkInteractorStyleTrackballCamera {
 public:
  static ClickableStyle* New();
  vtkTypeMacro(ClickableStyle, vtkInteractorStyleTrackballCamera);
  std::function<void(int, int)> clicked, hovered;
  std::function<void()> touched;
  std::function<bool()> flat;                        // the view may be moved but not turned
  std::function<bool(int, int)> grab;                // true: something was taken hold of
  std::function<void(int, int, bool done)> dragged;  // that thing, not the view
  std::function<bool()> riding;                      // first person: the mouse looks around and the wheel moves
  std::function<void(int, int)> look;                // pixels right and up
  std::function<void(int)> ride;                     // steps forward

  void OnLeftButtonDown() override {
    this->Interactor->GetEventPosition(pressed_);
    if ((holding_ = grab(pressed_[0], pressed_[1]))) return;
    touched();
    if ((looking_ = riding())) return;
    if (!flat()) return Superclass::OnLeftButtonDown();
    this->FindPokedRenderer(pressed_[0], pressed_[1]);
    if (!this->CurrentRenderer) return;
    this->GrabFocus(this->EventCallbackCommand);
    this->StartPan();
  }
  void OnMouseMove() override {
    const int* at = this->Interactor->GetEventPosition();
    if (looking_) {
      const int* before = this->Interactor->GetLastEventPosition();
      look(at[0] - before[0], at[1] - before[1]);
      return this->Interactor->Render();
    }
    if (!holding_ && this->State == VTKIS_NONE) return hovered(at[0], at[1]);
    if (!holding_) return Superclass::OnMouseMove();
    dragged(at[0], at[1], false);
  }
  void OnLeftButtonUp() override {
    int at[2];
    this->Interactor->GetEventPosition(at);
    if (holding_) {
      holding_ = false;
      dragged(at[0], at[1], true);
      return;
    }
    looking_ ? void(looking_ = false) : Superclass::OnLeftButtonUp();
    if (std::abs(at[0] - pressed_[0]) <= 3 && std::abs(at[1] - pressed_[1]) <= 3) clicked(at[0], at[1]);
  }
  void OnMiddleButtonDown() override {
    touched();
    if (!riding()) Superclass::OnMiddleButtonDown();
  }
  void OnRightButtonDown() override {
    touched();
    if (!riding()) Superclass::OnRightButtonDown();
  }
  void OnMouseWheelForward() override {
    touched();
    riding() ? step(1) : Superclass::OnMouseWheelForward();
  }
  void OnMouseWheelBackward() override {
    touched();
    riding() ? step(-1) : Superclass::OnMouseWheelBackward();
  }

 private:
  void step(int forward) {
    ride(forward);
    this->Interactor->Render();
  }
  int pressed_[2] = {-100, -100};
  bool holding_ = false, looking_ = false;
};
vtkStandardNewMacro(ClickableStyle);

// Distance in pixels from `p` to the line from `a` to `b`.
double distanceTo(const Eigen::Vector2d& p, const Eigen::Vector2d& a, const Eigen::Vector2d& b) {
  const Eigen::Vector2d along = b - a;
  const double length = along.squaredNorm();
  const double t = length > 0 ? std::clamp((p - a).dot(along) / length, 0.0, 1.0) : 0;
  return (p - a - t * along).norm();
}
constexpr double kHandlePixels = 90;

// Draws lines and points as if they were nearer, so that the map does not hide them. A second layer of the
// window would do the same, but some graphics drivers draw nothing in it.
void bringForward(vtkActor* actor) {
  constexpr double kNearer = -1e6;
  auto* mapper = mapperOf(actor);
  mapper->SetResolveCoincidentTopologyToPolygonOffset();
  mapper->SetRelativeCoincidentTopologyLineOffsetParameters(0, kNearer);
  mapper->SetRelativeCoincidentTopologyPointOffsetParameter(kNearer);
}

}  // namespace

Scene::Scene() {
  renderer_->SetBackground(0.10, 0.11, 0.13);
  window_->AddRenderer(renderer_);
  for (auto& a : actors_) {
    vtkNew<vtkPolyDataMapper> mapper;
    vtkNew<vtkPolyData> empty;
    mapper->SetInputData(empty);
    mapper->ScalarVisibilityOff();
    a->SetMapper(mapper);
    a->GetProperty()->LightingOff();
    renderer_->AddActor(a);
  }
  actor(Layer::Map)->GetProperty()->SetPointSize(2);
  actor(Layer::Path)->GetProperty()->SetColor(1.0, 0.45, 0.2);
  actor(Layer::Path)->GetProperty()->SetLineWidth(3);
  actor(Layer::Gps)->GetProperty()->SetColor(1.0, 1.0, 1.0);
  actor(Layer::Gps)->GetProperty()->SetLineWidth(2);
  actor(Layer::Reference)->GetProperty()->SetColor(0.3, 0.8, 1.0);
  actor(Layer::Reference)->GetProperty()->SetLineWidth(2);
  actor(Layer::Landmarks)->GetProperty()->SetColor(1.0, 0.25, 0.6);
  actor(Layer::Landmarks)->GetProperty()->SetPointSize(12);
  bringForward(actor(Layer::Landmarks));

  for (auto* a : {selection_.Get(), handlesActor_.Get(), marker_.Get()}) {
    vtkNew<vtkPolyDataMapper> mapper;
    vtkNew<vtkPolyData> empty;
    mapper->SetInputData(empty);
    a->SetMapper(mapper);
    a->GetProperty()->LightingOff();
    renderer_->AddActor(a);
    bringForward(a);
  }
  mapperOf(selection_)->ScalarVisibilityOff();
  mapperOf(marker_)->ScalarVisibilityOff();
  marker_->GetProperty()->SetColor(1.0, 1.0, 1.0);
  marker_->GetProperty()->SetPointSize(14);
  marker_->VisibilityOff();
  selection_->GetProperty()->SetColor(1.0, 0.95, 0.3);
  selection_->GetProperty()->SetLineWidth(6);
  handlesActor_->GetProperty()->SetLineWidth(4);
  handlesActor_->VisibilityOff();
  const auto extra = [&](vtkActor* a, double r, double g, double b, float width, float size) {
    vtkNew<vtkPolyDataMapper> mapper;
    vtkNew<vtkPolyData> empty;
    mapper->SetInputData(empty);
    mapper->ScalarVisibilityOff();
    a->SetMapper(mapper);
    a->GetProperty()->LightingOff();
    a->GetProperty()->SetColor(r, g, b);
    a->GetProperty()->SetLineWidth(width);
    a->GetProperty()->SetPointSize(size);
    a->VisibilityOff();
    renderer_->AddActor(a);
    bringForward(a);
  };
  extra(leads_, 1.0, 0.8, 0.1, 2, 1);
  extra(differences_, 1.0, 0.25, 0.25, 3, 1);
  extra(controls_, 0.25, 0.9, 0.4, 1, 13);
  extra(checks_, 0.7, 0.45, 1.0, 1, 13);
  extra(scans_, 0.75, 0.75, 0.75, 1, 4);
  extra(nodes_, 0.55, 0.8, 1.0, 1, 7);
  extra(tiedChecks_, 0.7, 0.45, 1.0, 1, 11);
  extra(tiedControls_, 0.25, 0.9, 0.4, 1, 11);  // last: a node tied to both is a control node
  vtkNew<vtkPolyDataMapper2D> flat;
  vtkNew<vtkPolyData> none;
  flat->SetInputData(none);
  gridLines_->SetMapper(flat);
  gridLines_->GetProperty()->SetColor(0.27, 0.30, 0.34);
  gridLines_->GetProperty()->SetDisplayLocationToBackground();
  gridLines_->VisibilityOff();
  renderer_->AddViewProp(gridLines_);
  // Handles keep their size on screen while the view zooms.
  vtkNew<vtkCallbackCommand> resize;
  resize->SetClientData(this);
  resize->SetCallback([](vtkObject*, unsigned long, void* scene, void*) {
    auto* s = static_cast<Scene*>(scene);
    if (s->center_) s->handlesActor_->SetScale(s->handleSize());
    s->drawGrid();
  });
  renderer_->AddObserver(vtkCommand::StartEvent, resize);
}

void Scene::watchClicks(vtkRenderWindowInteractor* interactor) {
  vtkNew<ClickableStyle> style;
  style->clicked = [this](int x, int y) {
    // A tick is not taken hold of, so that dragging from one moves the view.
    if (const auto scan = pickScan(x, y); scan && onScan_) return onScan_(*scan);
    if (onClick_) onClick_(x, y);
  };
  style->hovered = [this](int x, int y) {
    if (onHover_) onHover_(x, y);
  };
  style->touched = [this] { touched_ = true; };
  style->flat = [this] { return view_ == View::Top || view_ == View::Side; };
  style->riding = [this] { return view_ == View::Fpv; };
  style->look = [this](int right, int up) {
    // As if holding the picture: it follows the mouse.
    const double angle = renderer_->GetActiveCamera()->GetViewAngle() * M_PI / 180 / std::max(1, window_->GetSize()[1]);
    look(right * angle, -up * angle);
  };
  style->ride = [this](int steps) {
    ride(steps);
    if (onRide_) onRide_();
  };
  style->grab = [this](int x, int y) { return grab(x, y); };
  style->dragged = [this](int x, int y, bool done) {
    if (heldNode_) {
      const std::size_t node = *heldNode_;
      Eigen::Vector2d moved = Eigen::Vector2d(x, y) - heldAt_;
      if (moved.norm() <= 3) moved.setZero();  // a click; a hand is never quite still
      if (done) heldNode_.reset();
      const double meter = (toPixels({1, 0, 0}) - toPixels({0, 0, 0})).norm();
      if (onNode_) onNode_(node, moved / meter, done);
      return;
    }
    const PathChange change = dragged(x, y);
    if (done) held_.reset();
    if (onDrag_) onDrag_(change, done);
  };
  interactor->SetInteractorStyle(style);
}

void Scene::attach(vtkRenderWindowInteractor* interactor) {
  watchClicks(interactor);
  vtkNew<vtkAxesActor> axes;
  axes_->SetOrientationMarker(axes);
  axes_->SetInteractor(interactor);
  axes_->SetViewport(0, 0, 0.15, 0.2);
  axes_->EnabledOn();
  axes_->InteractiveOff();
}

void Scene::setMap(const MapCloud::Ptr& cloud, std::vector<float> heights) {
  cloud_ = cloud;
  heights_ = std::move(heights);
  const auto n = static_cast<vtkIdType>(cloud->size());
  vtkNew<vtkFloatArray> xyz;
  xyz->SetNumberOfComponents(3);
  xyz->SetNumberOfTuples(n);
  for (vtkIdType i = 0; i < n; ++i) {
    const auto& p = (*cloud)[i];
    xyz->SetTuple3(i, p.x, p.y, p.z);
  }
  vtkNew<vtkPoints> points;
  points->SetData(xyz);

  vtkNew<vtkPolyData> data;
  data->SetPoints(points);
  mapperOf(actor(Layer::Map))->SetInputData(data);
  showPoints();
  colorMap();
}

bool Scene::within(std::size_t point) const {
  if (!slice_) return true;
  const float h = heights_.empty() ? (*cloud_)[point].z : heights_[point];
  return h >= slice_->first && h <= slice_->second;
}

void Scene::showPoints() {
  if (!cloud_) return;
  // One cell holding every point, which draws far faster than a cell per point.
  vtkNew<vtkIdTypeArray> ids, offsets;
  ids->SetNumberOfValues(static_cast<vtkIdType>(cloud_->size()));
  shown_ = 0;
  for (std::size_t i = 0; i < cloud_->size(); ++i)
    if (within(i)) ids->SetValue(static_cast<vtkIdType>(shown_++), static_cast<vtkIdType>(i));
  ids->Resize(static_cast<vtkIdType>(shown_));
  offsets->InsertNextValue(0);
  if (shown_ > 0) offsets->InsertNextValue(static_cast<vtkIdType>(shown_));
  vtkNew<vtkCellArray> cells;
  cells->SetData(offsets, ids);
  auto* data = mapperOf(actor(Layer::Map))->GetInput();
  data->SetVerts(cells);
  data->Modified();
}

void Scene::setSlice(std::optional<std::pair<float, float>> slice) {
  if (slice == slice_) return;
  slice_ = slice;
  showPoints();
}

void Scene::colorMap() {
  if (!cloud_ || cloud_->empty()) return;
  const auto n = static_cast<vtkIdType>(cloud_->size());
  // By class or in the file's own colors: each point has its color, not a number.
  const bool byClass = colorBy_ == ColorBy::Class && looks_ && looks_->classes.size() == cloud_->size();
  const bool own = colorBy_ == ColorBy::File && looks_ && looks_->colors.size() == cloud_->size();
  if (byClass || own) {
    vtkNew<vtkUnsignedCharArray> rgb;
    rgb->SetNumberOfComponents(3);
    rgb->SetNumberOfTuples(n);
    for (vtkIdType i = 0; i < n; ++i)
      rgb->SetTypedTuple(i,
                         byClass ? colorOfClass(looks_->classes[std::size_t(i)]).data() : looks_->colors[std::size_t(i)].data());
    auto* mapper = mapperOf(actor(Layer::Map));
    mapper->GetInput()->GetPointData()->SetScalars(rgb);
    mapper->SetColorModeToDirectScalars();
    mapper->SetScalarVisibility(!backdrop_);
    return;
  }
  // Spread the colors over the middle 96% so a few stray points don't wash them out. Returns false if all are alike.
  const auto spread = [n](std::vector<float> sorted, double& low, double& high) {
    const auto at = [&](double fraction) {
      auto it = sorted.begin() + static_cast<std::ptrdiff_t>(fraction * static_cast<double>(n - 1));
      std::nth_element(sorted.begin(), it, sorted.end());
      return double{*it};
    };
    low = at(0.02), high = at(0.98);
    const bool varies = high > low;
    high = std::max(high, low + 1e-3);
    return varies;
  };
  if (colorBy_ >= ColorBy::Theme1) {  // plugins/color-themes: a color for each point, from its height and intensity
    std::vector<float> z(std::size_t(n), 0.f), strength(std::size_t(n), 0.f);
    for (std::size_t i = 0; i < std::size_t(n); ++i) z[i] = (*cloud_)[i].z, strength[i] = (*cloud_)[i].intensity;
    double zLow, zHigh, iLow, iHigh;
    spread(z, zLow, zHigh);
    const bool shaded = spread(strength, iLow, iHigh);  // else all alike: as if all were strong
    const auto theme = static_cast<Theme>(int(colorBy_) - int(ColorBy::Theme1));
    vtkNew<vtkUnsignedCharArray> rgb;
    rgb->SetNumberOfComponents(3);
    rgb->SetNumberOfTuples(n);
    for (vtkIdType i = 0; i < n; ++i) {
      const auto& p = (*cloud_)[std::size_t(i)];
      rgb->SetTypedTuple(
          i, themeColor(theme, (p.z - zLow) / (zHigh - zLow), shaded ? (p.intensity - iLow) / (iHigh - iLow) : 1.0).data());
    }
    auto* mapper = mapperOf(actor(Layer::Map));
    mapper->GetInput()->GetPointData()->SetScalars(rgb);
    mapper->SetColorModeToDirectScalars();
    mapper->SetScalarVisibility(!backdrop_);
    return;
  }
  vtkNew<vtkFloatArray> values;
  values->SetNumberOfValues(n);
  for (vtkIdType i = 0; i < n; ++i) values->SetValue(i, colorBy_ == ColorBy::Height ? (*cloud_)[i].z : (*cloud_)[i].intensity);
  double low, high;
  spread(std::vector<float>(values->GetPointer(0), values->GetPointer(0) + n), low, high);

  static constexpr double kViridis[][3] = {
      {0.267, 0.005, 0.329}, {0.229, 0.322, 0.546}, {0.128, 0.567, 0.551}, {0.369, 0.789, 0.383}, {0.993, 0.906, 0.144}};
  vtkNew<vtkColorTransferFunction> colors;
  for (int i = 0; i < 5; ++i) colors->AddRGBPoint(low + (high - low) * i / 4, kViridis[i][0], kViridis[i][1], kViridis[i][2]);

  auto* mapper = mapperOf(actor(Layer::Map));
  mapper->GetInput()->GetPointData()->SetScalars(values);
  mapper->SetColorModeToMapScalars();
  mapper->SetLookupTable(colors);
  mapper->UseLookupTableScalarRangeOn();
  mapper->SetScalarVisibility(!backdrop_);
}

void Scene::setLine(Layer layer, const std::vector<TrajectoryPoint>& track) {
  vtkNew<vtkPoints> points;
  vtkNew<vtkCellArray> cells;
  if (!track.empty()) cells->InsertNextCell(static_cast<int>(track.size()));
  for (const auto& p : track) cells->InsertCellPoint(points->InsertNextPoint(p.position.data()));
  vtkNew<vtkPolyData> data;
  data->SetPoints(points);
  data->SetLines(cells);
  mapperOf(actor(layer))->SetInputData(data);
  if (layer != Layer::Path) return;
  track_.clear();
  for (const auto& p : track) track_.push_back(p.position);
  if (editor_) showNodes();
  if (track_.empty() && view_ == View::Fpv) setView(View::Perspective);
  setAlong(along_);
}

void Scene::setMarker(std::optional<Eigen::Vector3d> place) {
  marker_->SetVisibility(place.has_value());
  if (!place) return;
  vtkNew<vtkPoints> points;
  vtkNew<vtkCellArray> cells;
  const vtkIdType id = points->InsertNextPoint(place->data());
  cells->InsertNextCell(1, &id);
  vtkNew<vtkPolyData> data;
  data->SetPoints(points);
  data->SetVerts(cells);
  mapperOf(marker_)->SetInputData(data);
}

void Scene::setLandmarks(const std::vector<std::pair<std::string, Eigen::Vector3d>>& landmarks) {
  vtkNew<vtkPoints> points;
  vtkNew<vtkCellArray> cells;
  for (auto& n : names_) renderer_->RemoveActor(n);
  names_.clear();
  for (const auto& [name, at] : landmarks) {
    const vtkIdType id = points->InsertNextPoint(at.data());
    cells->InsertNextCell(1, &id);
    vtkNew<vtkBillboardTextActor3D> text;
    text->SetInput(name.c_str());
    text->SetPosition(at.x(), at.y(), at.z());
    text->SetDisplayOffset(9, 5);
    text->GetTextProperty()->SetFontSize(16);
    text->GetTextProperty()->SetColor(1, 1, 1);
    text->GetTextProperty()->SetBackgroundColor(0.1, 0.11, 0.13);
    text->GetTextProperty()->SetBackgroundOpacity(0.6);
    // Drawn as translucent, with some drivers they and everything flat, such as the grid, go missing.
    text->ForceOpaqueOn();
    text->SetVisibility(isVisible(Layer::Landmarks));
    renderer_->AddActor(text);
    names_.emplace_back(text);
  }
  vtkNew<vtkPolyData> data;
  data->SetPoints(points);
  data->SetVerts(cells);
  mapperOf(actor(Layer::Landmarks))->SetInputData(data);
}

std::optional<std::size_t> Scene::pick(int x, int y) const {
  if (!cloud_ || !isVisible(Layer::Map)) return std::nullopt;
  constexpr double kReach = 6;  // pixels
  const int* size = window_->GetSize();
  const double width = size[0], height = size[1];
  const auto view = projection();
  // The mouse as the view counts, from -1 to 1, so that most points are passed over after two sums and no division.
  const double mouseX = 2 * x / width - 1, mouseY = 2 * y / height - 1;
  struct Found {
    double depth = 1;  // 1: the far end of the view
    std::size_t point = std::numeric_limits<std::size_t>::max();
    void offer(const Found& other) {  // of equally near ones, the first
      if (other.depth < depth || (other.depth == depth && other.point < point)) *this = other;
    }
  } best;
  const auto points = static_cast<std::ptrdiff_t>(cloud_->size());
#pragma omp parallel
  {
    Found own;
#pragma omp for nowait
    for (std::ptrdiff_t i = 0; i < points; ++i) {
      const auto& p = (*cloud_)[static_cast<std::size_t>(i)];
      const Eigen::Vector4d v(p.x, p.y, p.z, 1);
      const double w = view.row(3).dot(v);
      if (w <= 0) continue;
      const double dx = (view.row(0).dot(v) - mouseX * w) * width / 2;  // pixels, times w
      if (std::abs(dx) > kReach * w) continue;
      const double dy = (view.row(1).dot(v) - mouseY * w) * height / 2;
      if (dx * dx + dy * dy > kReach * kReach * w * w) continue;
      const double depth = view.row(2).dot(v) / w;
      if (depth >= -1 && depth < 1 && within(static_cast<std::size_t>(i))) own.offer({depth, static_cast<std::size_t>(i)});
    }
#pragma omp critical
    best.offer(own);
  }
  if (best.depth >= 1) return std::nullopt;
  return best.point;
}

Eigen::Matrix<double, 4, 4, Eigen::RowMajor> Scene::projection() const {
  const int* size = window_->GetSize();
  Eigen::Matrix<double, 4, 4, Eigen::RowMajor> out;
  vtkMatrix4x4::DeepCopy(out.data(),
                         renderer_->GetActiveCamera()->GetCompositeProjectionTransformMatrix(double(size[0]) / size[1], -1, 1));
  return out;
}

Eigen::Vector2d Scene::toPixels(const Eigen::Vector3d& place) const {
  const int* size = window_->GetSize();
  const Eigen::Vector4d q = projection() * place.homogeneous();
  if (q.w() <= 0) return {-1e6, -1e6};  // behind the camera
  return {(q.x() / q.w() + 1) * size[0] / 2, (q.y() / q.w() + 1) * size[1] / 2};
}

Eigen::Vector2d Scene::fromAbove(int x, int y) const {
  const Eigen::Vector2d zero = toPixels({0, 0, 0});
  return (Eigen::Vector2d(x, y) - zero) / (toPixels({1, 0, 0}) - zero).x();
}

std::optional<std::size_t> Scene::pickPath(int x, int y) {
  constexpr double kReach = 12;  // pixels
  auto* points = mapperOf(actor(Layer::Path))->GetInput()->GetPoints();
  if (!points || !isVisible(Layer::Path)) return std::nullopt;
  const Eigen::Vector2d mouse(x, y);
  std::optional<std::size_t> best;
  double nearest = kReach;
  Eigen::Vector2d before;
  for (vtkIdType i = 0; i < points->GetNumberOfPoints(); ++i) {
    const Eigen::Vector2d at = toPixels(Eigen::Vector3d(points->GetPoint(i)));
    const bool seen = at.x() > -1e6;
    // Zoomed in, positions are far apart, so the line between them counts too.
    const double d = !seen ? kReach + 1 : i > 0 && before.x() > -1e6 ? distanceTo(mouse, before, at) : (mouse - at).norm();
    if (d < nearest) {
      nearest = d;
      best = std::size_t(i > 0 && (mouse - before).norm() < (mouse - at).norm() ? i - 1 : i);
    }
    before = at;
  }
  return best;
}

void Scene::setSelection(const std::vector<TrajectoryPoint>& track) {
  vtkNew<vtkPoints> points;
  vtkNew<vtkCellArray> cells;
  if (track.size() > 1) cells->InsertNextCell(static_cast<int>(track.size()));
  for (const auto& p : track) {
    const auto id = points->InsertNextPoint(p.position.data());
    if (track.size() > 1) cells->InsertCellPoint(id);
  }
  vtkNew<vtkPolyData> data;
  data->SetPoints(points);
  data->SetLines(cells);
  mapperOf(selection_)->SetInputData(data);
}

double Scene::handleSize() {
  auto* camera = renderer_->GetActiveCamera();
  const double height = std::max(1, window_->GetSize()[1]);
  if (camera->GetParallelProjection()) return kHandlePixels * 2 * camera->GetParallelScale() / height;
  const Eigen::Vector3d eye(camera->GetPosition()), ahead(camera->GetDirectionOfProjection());
  const double depth = std::max(1e-3, (center_.value_or(eye + ahead) - eye).dot(ahead));
  return kHandlePixels * 2 * depth * std::tan(camera->GetViewAngle() * M_PI / 360) / height;
}

std::vector<Scene::Handle> Scene::handles() const {
  std::vector<Handle> out;
  const int near = facing();  // only what lies across the view can be followed with the mouse
  for (int axis = 0; axis < 3; ++axis) {
    const Eigen::Vector3d along = Eigen::Vector3d::Unit(axis), a = Eigen::Vector3d::Unit((axis + 1) % 3),
                          b = Eigen::Vector3d::Unit((axis + 2) % 3);
    if (axis != near) {
      const Eigen::Vector3d side = near >= 0 ? Eigen::Vector3d(Eigen::Vector3d::Unit(3 - near - axis)) : a;
      const Eigen::Vector3d neck = along * 0.85;
      out.push_back({Handle::Shift, axis, {along * 0.2, along, neck + side * 0.07, along, neck - side * 0.07}});
    }
    if (near < 0 || axis == near) {
      Handle ring{Handle::Turn, axis, {}};
      for (int i = 0; i <= 48; ++i) ring.outline.push_back(0.7 * (std::cos(i * M_PI / 24) * a + std::sin(i * M_PI / 24) * b));
      out.push_back(ring);
    }
  }
  if (near >= 0) {
    const Eigen::Vector3d a = 0.1 * Eigen::Vector3d::Unit((near + 1) % 3), b = 0.1 * Eigen::Vector3d::Unit((near + 2) % 3);
    out.push_back({Handle::Plane, near, {-a - b, a - b, a + b, b - a, -a - b}});
  }
  return out;
}

void Scene::drawHandles() {
  // Not in first person: the view would move with the path it is on.
  const bool shown = center_.has_value() && view_ != View::Fpv;
  handlesActor_->SetVisibility(shown);
  if (!shown) return;
  static constexpr unsigned char kColors[][3] = {{255, 90, 90}, {110, 230, 110}, {110, 160, 255}};
  vtkNew<vtkPoints> points;
  vtkNew<vtkCellArray> lines;
  vtkNew<vtkUnsignedCharArray> colors;
  colors->SetNumberOfComponents(3);
  for (const auto& h : handles()) {
    lines->InsertNextCell(static_cast<int>(h.outline.size()));
    for (const auto& p : h.outline) lines->InsertCellPoint(points->InsertNextPoint(p.data()));
    static constexpr unsigned char kWhite[] = {255, 255, 255};
    colors->InsertNextTypedTuple(h.kind == Handle::Plane ? kWhite : kColors[h.axis]);
  }
  vtkNew<vtkPolyData> data;
  data->SetPoints(points);
  data->SetLines(lines);
  data->GetCellData()->SetScalars(colors);
  mapperOf(handlesActor_)->SetInputData(data);
  handlesActor_->SetPosition(center_->data());
  handlesActor_->SetScale(handleSize());
}

void Scene::setHandles(std::optional<Eigen::Vector3d> center) {
  center_ = center;
  if (!center) held_.reset();
  drawHandles();
}

std::optional<std::size_t> Scene::pickScan(int x, int y) {
  std::optional<std::size_t> best;
  if (!editor_ || !isVisible(Layer::Path)) return best;
  double nearest = 9;  // pixels
  const Eigen::Vector2d mouse(x, y);
  for (std::size_t i = 0; i < scanPlaces_.size(); ++i)
    if (const double d = (toPixels(scanPlaces_[i]) - mouse).norm(); d < nearest) nearest = d, best = i;
  return best;
}

bool Scene::grab(int x, int y) {
  held_.reset();
  heldNode_.reset();
  if (editor_) {
    double nearest = 9;  // pixels
    const Eigen::Vector2d mouse(x, y);
    for (std::size_t i = 0; i < track_.size(); ++i)
      if (const double d = (toPixels(track_[i]) - mouse).norm(); d < nearest) nearest = d, heldNode_ = i;
    heldAt_ = mouse;
    return heldNode_.has_value();
  }
  if (!center_ || view_ == View::Fpv) return false;
  const double size = handleSize();
  const Eigen::Vector2d mouse(x, y);
  // Inside the small square, moving freely is what is meant even if an arrow is as close.
  double nearest = 8;
  for (const auto& h : handles()) {
    Eigen::Vector2d before;
    for (std::size_t i = 0; i < h.outline.size(); ++i) {
      const Eigen::Vector2d at = toPixels(*center_ + size * h.outline[i]);
      if (i > 0) {
        const double d = distanceTo(mouse, before, at);
        if (d < nearest) nearest = d, held_ = h;
      }
      before = at;
    }
    if (h.kind == Handle::Plane && (mouse - toPixels(*center_)).cwiseAbs().maxCoeff() <= 0.1 * kHandlePixels) held_ = h;
  }
  heldAt_ = last_ = mouse;
  turned_ = 0;
  return held_.has_value();
}

PathChange Scene::dragged(int x, int y) {
  PathChange out;
  if (!held_ || !center_) return out;
  const Eigen::Vector2d mouse(x, y), middle = toPixels(*center_);
  const double size = handleSize();
  const auto onScreen = [&](int axis) -> Eigen::Vector2d {  // pixels per meter along the axis
    return (toPixels(*center_ + size * Eigen::Vector3d::Unit(axis)) - middle) / size;
  };
  if (held_->kind == Handle::Turn) {
    // Follow the mouse around the center, a step at a time so that a full turn does not wrap.
    const Eigen::Vector2d a = last_ - middle, b = mouse - middle;
    if (a.norm() > 2 && b.norm() > 2) turned_ += std::atan2(a.x() * b.y() - a.y() * b.x(), a.dot(b));
    const Eigen::Vector3d ahead(renderer_->GetActiveCamera()->GetDirectionOfProjection());
    out.turn[held_->axis] = ahead[held_->axis] > 0 ? -turned_ : turned_;  // seen from behind, it goes the other way
  } else {
    for (int axis = 0; axis < 3; ++axis) {
      if ((axis == held_->axis) != (held_->kind == Handle::Shift)) continue;
      const Eigen::Vector2d step = onScreen(axis);
      // An axis pointing at the viewer cannot be followed; do not let it run away.
      if (step.norm() * size > 0.1 * kHandlePixels) out.shift[axis] = (mouse - heldAt_).dot(step) / step.squaredNorm();
    }
  }
  last_ = mouse;
  return out;
}

Eigen::Vector3d Scene::eyeDirection() const {
  if (view_ == View::Top) return {0, 0, 1};
  if (view_ == View::Perspective) return Eigen::Vector3d(0, -1, 1.2).normalized();
  static const Eigen::Vector3d kSides[] = {{0, -1, 0}, {1, 0, 0}, {0, 1, 0}, {-1, 0, 0}};
  return kSides[side_];
}

int Scene::facing() const {
  return view_ == View::Perspective || view_ == View::Fpv ? -1 : view_ == View::Top ? 2 : side_ % 2 == 0 ? 1 : 0;
}

void Scene::setView(View view) {
  if (view == view_ && view != View::Side) return;
  auto* camera = renderer_->GetActiveCamera();
  if (view == View::Fpv) {
    if (track_.empty()) return;
    outsideAngle_ = camera->GetViewAngle();
    lookLeft_ = lookUp_ = 0;
    view_ = view;
    camera->SetParallelProjection(false);
    camera->SetViewAngle(70);
    camera->SetViewUp(0, 0, 1);
    renderer_->SetNearClippingPlaneTolerance(0.0002);  // or walls close by would be cut open
    placeEye();
    drawHandles();
    return;
  }
  constexpr double kAround = 25;  // meters to see around the place one was at
  const bool inside = view_ == View::Fpv;
  if (inside) {
    camera->SetViewAngle(outsideAngle_);
    renderer_->SetNearClippingPlaneTolerance(0);  // automatic
  }
  const Eigen::Vector3d middle = inside && !track_.empty() ? placeAt(along_) : Eigen::Vector3d(camera->GetFocalPoint());
  const double half = std::tan(camera->GetViewAngle() * M_PI / 360);
  // The same width of the map stays in view.
  const double scale = inside ? kAround : view_ == View::Perspective ? camera->GetDistance() * half : camera->GetParallelScale();
  side_ = view == View::Side && view_ == View::Side ? (side_ + 1) % 4 : 0;
  view_ = view;
  double distance = scale / half;
  if (view != View::Perspective) {
    // Without perspective the distance changes nothing, except that points behind the camera are not drawn.
    double b[6];
    renderer_->ComputeVisiblePropBounds(b);
    if (b[0] <= b[1]) {
      const Eigen::Vector3d low(b[0], b[2], b[4]), high(b[1], b[3], b[5]);
      distance = std::max(distance, (high - low).norm() + (middle - (low + high) / 2).norm());
    }
  }
  const Eigen::Vector3d eye = middle + eyeDirection() * distance;
  camera->SetParallelProjection(view != View::Perspective);
  camera->SetParallelScale(scale);
  camera->SetFocalPoint(middle.data());
  camera->SetPosition(eye.data());
  camera->SetViewUp(0, isFlat() ? 1 : 0, isFlat() ? 0 : 1);
  renderer_->ResetCameraClippingRange();
  drawHandles();
}

Eigen::Vector3d Scene::placeAt(double position) const {
  const std::size_t i = std::min(std::size_t(position), track_.size() - 1), next = std::min(i + 1, track_.size() - 1);
  return track_[i] + (position - double(i)) * (track_[next] - track_[i]);
}

void Scene::setAlong(double position) {
  along_ = track_.empty() ? 0 : std::clamp(position, 0.0, double(track_.size() - 1));
  if (view_ == View::Fpv) placeEye();
}

void Scene::ride(double meters) {
  if (track_.empty()) return;
  double at = along_, left = std::abs(meters);
  const double end = meters > 0 ? double(track_.size() - 1) : 0;
  while (left > 0 && at != end) {
    const double next = meters > 0 ? std::floor(at) + 1 : std::ceil(at) - 1;
    const double length = (placeAt(next) - placeAt(at)).norm();
    if (length > left) {
      at += (next - at) * left / length;
      break;
    }
    left -= length;
    at = next;
  }
  setAlong(at);
}

void Scene::look(double left, double up) {
  constexpr double kSteepest = 1.5;  // just short of straight up, where left and right lose their meaning
  lookLeft_ = std::remainder(lookLeft_ + left, 2 * M_PI);
  lookUp_ = std::clamp(lookUp_ + up, -kSteepest, kSteepest);
  if (view_ == View::Fpv) placeEye();
}

// The way the path goes rather than the scanner's own heading, which depends on how it was mounted.
void Scene::placeEye() {
  constexpr double kSmooth = 2, kAbove = 0.4;  // meters; the line of the path would run through the eye otherwise
  const Eigen::Vector3d here = placeAt(along_);
  const auto beyond = [&](int step) {  // the first position that far off, or the last there is
    long i = long(step > 0 ? std::ceil(along_) : std::floor(along_));
    const long end = step > 0 ? long(track_.size()) - 1 : 0;
    while (i != end && (track_[std::size_t(i)] - here).head<2>().norm() < kSmooth) i += step;
    return track_[std::size_t(i)];
  };
  const Eigen::Vector3d way = beyond(1) - beyond(-1);
  const double heading = (way.head<2>().norm() > 0.01 ? std::atan2(way.y(), way.x()) : 0) + lookLeft_;
  const Eigen::Vector3d ahead(std::cos(heading) * std::cos(lookUp_), std::sin(heading) * std::cos(lookUp_), std::sin(lookUp_));
  const Eigen::Vector3d eye = here + Eigen::Vector3d(0, 0, kAbove), target = eye + ahead;
  auto* camera = renderer_->GetActiveCamera();
  camera->SetPosition(eye.data());
  camera->SetFocalPoint(target.data());
  camera->SetViewUp(0, 0, 1);
  renderer_->ResetCameraClippingRange();
}

void Scene::lookAt(const Eigen::Vector3d& place) {
  if (view_ == View::Fpv) {  // go to the nearest part of the path
    std::size_t best = 0;
    for (std::size_t i = 1; i < track_.size(); ++i)
      if ((track_[i] - place).norm() < (track_[best] - place).norm()) best = i;
    touched_ = true;
    return setAlong(double(best));
  }
  auto* camera = renderer_->GetActiveCamera();
  const Eigen::Vector3d move = place - Eigen::Vector3d(camera->GetFocalPoint());
  const Eigen::Vector3d eye = Eigen::Vector3d(camera->GetPosition()) + move;
  camera->SetFocalPoint(place.data());
  camera->SetPosition(eye.data());
  renderer_->ResetCameraClippingRange();
  touched_ = true;
}

void Scene::zoomTo(const Eigen::Vector3d& place) {
  constexpr double kNear = 4;  // meters from the middle of the picture to its top
  lookAt(place);
  auto* camera = renderer_->GetActiveCamera();
  if (view_ == View::Fpv) {  // turn to it as well
    const Eigen::Vector3d eye(camera->GetPosition()), way = place - eye, now = Eigen::Vector3d(camera->GetFocalPoint()) - eye;
    const auto up = [](const Eigen::Vector3d& v) { return std::atan2(v.z(), v.head<2>().norm()); };
    return look(std::atan2(way.y(), way.x()) - std::atan2(now.y(), now.x()), up(way) - up(now));
  }
  if (view_ == View::Perspective) {
    const double distance = kNear / std::tan(camera->GetViewAngle() * M_PI / 360);
    const Eigen::Vector3d away = Eigen::Vector3d(camera->GetPosition()) - place;
    if (away.norm() > distance) camera->SetPosition(Eigen::Vector3d(place + away.normalized() * distance).data());
  } else {
    camera->SetParallelScale(std::min(camera->GetParallelScale(), kNear));
  }
  renderer_->ResetCameraClippingRange();
}

void Scene::setVisible(Layer layer, bool visible) {
  wanted_[static_cast<int>(layer)] = visible;
  showLayers();
}

void Scene::showLayers() {
  for (int i = 0; i < kLayers; ++i) {
    const auto layer = static_cast<Layer>(i);
    actors_[i]->SetVisibility(wanted_[i] && (!editor_ || layer == Layer::Path || layer == Layer::Landmarks) &&
                              !(backdrop_ && layer == Layer::Path));
  }
  for (auto& n : names_) n->SetVisibility(isVisible(Layer::Landmarks));
  scans_->SetVisibility(editor_ && isVisible(Layer::Path));
  nodes_->SetVisibility(editor_ && isVisible(Layer::Path));
  for (auto* a : {leads_.Get(), differences_.Get(), controls_.Get(), checks_.Get()})
    a->SetVisibility(editor_ && isVisible(Layer::Landmarks));
  for (auto* a : {tiedChecks_.Get(), tiedControls_.Get()})
    a->SetVisibility(editor_ && isVisible(Layer::Path) && isVisible(Layer::Landmarks));
}

void Scene::setEditor(bool on) {
  editor_ = on;
  heldNode_.reset();
  if (on) showNodes();
  showLayers();
}

void Scene::showNodes() {
  vtkNew<vtkPoints> points;
  vtkNew<vtkCellArray> cells;
  for (const auto& p : track_) {
    const vtkIdType id = points->InsertNextPoint(p.data());
    cells->InsertNextCell(1, &id);
  }
  vtkNew<vtkPolyData> data;
  data->SetPoints(points);
  data->SetVerts(cells);
  mapperOf(nodes_)->SetInputData(data);
}

void Scene::setScans(const std::vector<Eigen::Vector3d>& places) {
  scanPlaces_ = places;
  vtkNew<vtkPoints> points;
  vtkNew<vtkCellArray> cells;
  for (const auto& p : places) {
    const vtkIdType id = points->InsertNextPoint(p.data());
    cells->InsertNextCell(1, &id);
  }
  vtkNew<vtkPolyData> data;
  data->SetPoints(points);
  data->SetVerts(cells);
  mapperOf(scans_)->SetInputData(data);
}

std::size_t Scene::tiedNodes(TieRole role) const {
  auto* actor = role == TieRole::Control ? tiedControls_.Get() : tiedChecks_.Get();
  auto* data = role == TieRole::None ? nullptr : mapperOf(actor)->GetInput();
  return data ? std::size_t(data->GetNumberOfPoints()) : 0;
}

void Scene::setTies(const std::vector<Tie>& ties) {
  struct Part {
    vtkNew<vtkPoints> points;
    vtkNew<vtkCellArray> cells;
  } leads, differences, controls, checks, checkNodes, controlNodes;
  const auto line = [](Part& p, const Eigen::Vector3d& a, const Eigen::Vector3d& b) {
    const vtkIdType ids[] = {p.points->InsertNextPoint(a.data()), p.points->InsertNextPoint(b.data())};
    p.cells->InsertNextCell(2, ids);
  };
  for (const auto& t : ties) {
    line(leads, t.scanner, t.shown);
    if (t.role != TieRole::None) {
      Part& node = t.role == TieRole::Control ? controlNodes : checkNodes;
      const vtkIdType id = node.points->InsertNextPoint(t.scanner.data());
      node.cells->InsertNextCell(1, &id);
    }
    if (!t.control) continue;
    line(differences, t.shown, *t.control);
    Part& p = t.role == TieRole::Control ? controls : checks;
    const vtkIdType id = p.points->InsertNextPoint(t.control->data());
    p.cells->InsertNextCell(1, &id);
  }
  const auto put = [](vtkActor* a, Part& p, bool lines) {
    vtkNew<vtkPolyData> data;
    data->SetPoints(p.points);
    lines ? data->SetLines(p.cells) : data->SetVerts(p.cells);
    mapperOf(a)->SetInputData(data);
  };
  put(leads_, leads, true), put(differences_, differences, true), put(controls_, controls, false), put(checks_, checks, false);
  put(tiedControls_, controlNodes, false), put(tiedChecks_, checkNodes, false);
}

void Scene::setCoordinates(const Eigen::Vector3d& origin, double meters) { origin_ = origin, meters_ = meters; }

// In pixels, behind everything, and anew for every picture: so the lines stay thin and the numbers at the edges.
void Scene::drawGrid() {
  const bool on = editor_ && grid_ && isFlat();
  gridLines_->SetVisibility(on);
  for (auto& t : gridTexts_) t->VisibilityOff();
  gridStep_ = 0;
  if (!on) return;
  const int* size = window_->GetSize();
  const Eigen::Vector2d zero = toPixels({0, 0, 0});
  const double pixels = (toPixels({1, 0, 0}) - zero).x() * meters_;  // per unit
  if (!(pixels > 0) || size[0] < 10 || size[1] < 10) return;
  constexpr double kLeast = 90;  // pixels between lines, so that the numbers fit
  double step = std::pow(10, std::floor(std::log10(kLeast / pixels)));
  for (const double more : {2.0, 5.0, 10.0})
    if (step * pixels < kLeast) step = std::pow(10, std::floor(std::log10(kLeast / pixels))) * more;
  gridStep_ = step;
  const int decimals = std::max(0, int(std::ceil(-std::log10(step) - 1e-9)));
  vtkNew<vtkPoints> points;
  vtkNew<vtkCellArray> cells;
  std::size_t texts = 0;
  for (int axis = 0; axis < 2; ++axis) {
    const double base = origin_[axis] / meters_, low = base - zero[axis] / pixels, high = low + size[axis] / pixels;
    const double first = std::ceil(low / step);
    for (int i = 0; (first + i) * step <= high && i < 200; ++i) {
      const double value = (first + i) * step, at = (value - low) * pixels;
      double a[3] = {0, 0, 0}, b[3] = {double(size[0]), double(size[1]), 0};
      a[axis] = b[axis] = at;
      const vtkIdType ids[] = {points->InsertNextPoint(a), points->InsertNextPoint(b)};
      cells->InsertNextCell(2, ids);
      if (texts == gridTexts_.size()) {
        auto t = vtkSmartPointer<vtkTextActor>::New();
        t->GetTextProperty()->SetFontSize(13);
        t->GetTextProperty()->SetColor(0.65, 0.68, 0.72);
        renderer_->AddViewProp(t);
        gridTexts_.push_back(t);
      }
      auto& t = gridTexts_[texts++];
      char number[40];
      std::snprintf(number, sizeof number, "%.*f", decimals, value == 0 ? 0.0 : value);
      t->SetInput(number);
      // Those of y begin above the row of x.
      axis == 0 ? t->SetDisplayPosition(int(at) + 4, 4) : t->SetDisplayPosition(4, int(at) + 3);
      t->SetVisibility(axis == 0 || at > 20);
    }
  }
  vtkNew<vtkPolyData> data;
  data->SetPoints(points);
  data->SetLines(cells);
  vtkPolyDataMapper2D::SafeDownCast(gridLines_->GetMapper())->SetInputData(data);
}

vtkIdType Scene::pointCount(Layer layer) { return mapperOf(actor(layer))->GetInput()->GetNumberOfPoints(); }

void Scene::setColorBy(ColorBy mode) {
  colorBy_ = mode;
  colorMap();
}

void Scene::setBackdrop(bool on) {
  backdrop_ = on;
  actor(Layer::Map)->GetProperty()->SetColor(0.33, 0.35, 0.39);
  mapperOf(actor(Layer::Map))->SetScalarVisibility(!on);
  showLayers();
}

void Scene::setPointSize(int pixels) { actor(Layer::Map)->GetProperty()->SetPointSize(static_cast<float>(pixels)); }

void Scene::frameAll() {
  touched_ = false;
  if (view_ == View::Fpv) return placeEye();
  auto* camera = renderer_->GetActiveCamera();
  camera->SetFocalPoint(0, 0, 0);
  camera->SetPosition(eyeDirection().eval().data());
  camera->SetViewUp(0, isFlat() ? 1 : 0, isFlat() ? 0 : 1);
  renderer_->ResetCamera();
  camera->Zoom(1.4);
  double b[6];
  renderer_->ComputeVisiblePropBounds(b);
  const int* size = window_->GetSize();
  if (!editor_ || b[0] > b[1] || size[0] < 1 || size[1] < 1) return;
  // From above the path fills the window, with room for the buttons at the top and the numbers of the grid.
  constexpr double kRoom = 1.3;
  camera->SetParallelScale(std::max({(b[3] - b[2]) / 2, (b[1] - b[0]) / 2 * size[1] / size[0], 0.5}) * kRoom);
}

}  // namespace lio_sam_offline
