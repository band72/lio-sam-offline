#include "scene.hpp"

#include <vtkAxesActor.h>
#include <vtkCamera.h>
#include <vtkCellArray.h>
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
#include <vtkProperty.h>
#include <vtkTextProperty.h>

#include <algorithm>
#include <cmath>
#include <numeric>

namespace lio_sam_offline {
namespace {

vtkPolyDataMapper* mapperOf(vtkActor* actor) { return vtkPolyDataMapper::SafeDownCast(actor->GetMapper()); }

// Turns the view like the standard style, and also reports clicks. While the button is down the
// standard style keeps all events to itself, so an outside listener would miss the release.
class ClickableStyle : public vtkInteractorStyleTrackballCamera {
 public:
  static ClickableStyle* New();
  vtkTypeMacro(ClickableStyle, vtkInteractorStyleTrackballCamera);
  std::function<void(int, int)> clicked;
  std::function<void()> touched;

  void OnLeftButtonDown() override {
    this->Interactor->GetEventPosition(pressed_);
    touched();
    Superclass::OnLeftButtonDown();
  }
  void OnLeftButtonUp() override {
    int at[2];
    this->Interactor->GetEventPosition(at);
    Superclass::OnLeftButtonUp();
    if (std::abs(at[0] - pressed_[0]) <= 3 && std::abs(at[1] - pressed_[1]) <= 3) clicked(at[0], at[1]);
  }
  void OnMiddleButtonDown() override { touched(), Superclass::OnMiddleButtonDown(); }
  void OnRightButtonDown() override { touched(), Superclass::OnRightButtonDown(); }
  void OnMouseWheelForward() override { touched(), Superclass::OnMouseWheelForward(); }
  void OnMouseWheelBackward() override { touched(), Superclass::OnMouseWheelBackward(); }

 private:
  int pressed_[2] = {-100, -100};
};
vtkStandardNewMacro(ClickableStyle);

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
  actor(Layer::Landmarks)->GetProperty()->SetColor(1.0, 0.25, 0.6);
  actor(Layer::Landmarks)->GetProperty()->SetPointSize(12);
  actor(Layer::Landmarks)->GetProperty()->RenderPointsAsSpheresOn();
}

void Scene::watchClicks(vtkRenderWindowInteractor* interactor) {
  vtkNew<ClickableStyle> style;
  style->clicked = [this](int x, int y) {
    if (onClick_) onClick_(x, y);
  };
  style->touched = [this] { touched_ = true; };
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

void Scene::setMap(const MapCloud::Ptr& cloud) {
  cloud_ = cloud;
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

  // One cell holding every point, which draws far faster than a cell per point.
  vtkNew<vtkIdTypeArray> ids, offsets;
  ids->SetNumberOfValues(n);
  std::iota(ids->GetPointer(0), ids->GetPointer(0) + n, vtkIdType{0});
  offsets->InsertNextValue(0);
  offsets->InsertNextValue(n);
  vtkNew<vtkCellArray> cells;
  cells->SetData(offsets, ids);

  vtkNew<vtkPolyData> data;
  data->SetPoints(points);
  data->SetVerts(cells);
  mapperOf(actor(Layer::Map))->SetInputData(data);
  colorMap();
}

void Scene::colorMap() {
  if (!cloud_ || cloud_->empty()) return;
  const auto n = static_cast<vtkIdType>(cloud_->size());
  vtkNew<vtkFloatArray> values;
  values->SetNumberOfValues(n);
  for (vtkIdType i = 0; i < n; ++i)
    values->SetValue(i, colorBy_ == ColorBy::Height ? (*cloud_)[i].z : (*cloud_)[i].intensity);

  // Spread the colours over the middle 96% so a few stray points don't wash them out.
  std::vector<float> sorted(values->GetPointer(0), values->GetPointer(0) + n);
  const auto at = [&](double fraction) {
    auto it = sorted.begin() + static_cast<std::ptrdiff_t>(fraction * static_cast<double>(n - 1));
    std::nth_element(sorted.begin(), it, sorted.end());
    return double{*it};
  };
  const double low = at(0.02), high = std::max(at(0.98), low + 1e-3);

  static constexpr double kViridis[][3] = {
      {0.267, 0.005, 0.329}, {0.229, 0.322, 0.546}, {0.128, 0.567, 0.551}, {0.369, 0.789, 0.383}, {0.993, 0.906, 0.144}};
  vtkNew<vtkColorTransferFunction> colors;
  for (int i = 0; i < 5; ++i) colors->AddRGBPoint(low + (high - low) * i / 4, kViridis[i][0], kViridis[i][1], kViridis[i][2]);

  auto* mapper = mapperOf(actor(Layer::Map));
  mapper->GetInput()->GetPointData()->SetScalars(values);
  mapper->SetLookupTable(colors);
  mapper->UseLookupTableScalarRangeOn();
  mapper->ScalarVisibilityOn();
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
    text->SetVisibility(isVisible(Layer::Landmarks));
    renderer_->AddActor(text);
    names_.emplace_back(text);
  }
  vtkNew<vtkPolyData> data;
  data->SetPoints(points);
  data->SetVerts(cells);
  mapperOf(actor(Layer::Landmarks))->SetInputData(data);
}

std::optional<std::size_t> Scene::pick(int x, int y) {
  if (!cloud_ || !isVisible(Layer::Map)) return std::nullopt;
  constexpr double kReach = 6;  // pixels
  const int* size = window_->GetSize();
  const double width = size[0], height = size[1];
  Eigen::Matrix<double, 4, 4, Eigen::RowMajor> view;
  vtkMatrix4x4::DeepCopy(view.data(), renderer_->GetActiveCamera()->GetCompositeProjectionTransformMatrix(width / height, -1, 1));
  std::optional<std::size_t> best;
  double nearest = 1;  // 1: the far end of the view
  for (std::size_t i = 0; i < cloud_->size(); ++i) {
    const auto& p = (*cloud_)[i];
    const Eigen::Vector4d q = view * Eigen::Vector4d(p.x, p.y, p.z, 1);
    if (q.w() <= 0) continue;
    const double dx = (q.x() / q.w() + 1) * width / 2 - x, dy = (q.y() / q.w() + 1) * height / 2 - y, depth = q.z() / q.w();
    if (dx * dx + dy * dy <= kReach * kReach && depth >= -1 && depth < nearest) nearest = depth, best = i;
  }
  return best;
}

void Scene::setVisible(Layer layer, bool visible) {
  actor(layer)->SetVisibility(visible);
  if (layer == Layer::Landmarks)
    for (auto& n : names_) n->SetVisibility(visible);
}

vtkIdType Scene::pointCount(Layer layer) { return mapperOf(actor(layer))->GetInput()->GetNumberOfPoints(); }

void Scene::setColorBy(ColorBy mode) {
  colorBy_ = mode;
  colorMap();
}

void Scene::setPointSize(int pixels) { actor(Layer::Map)->GetProperty()->SetPointSize(static_cast<float>(pixels)); }

void Scene::frameAll() {
  touched_ = false;
  auto* camera = renderer_->GetActiveCamera();
  camera->SetFocalPoint(0, 0, 0);
  camera->SetPosition(0, -1, 1.2);
  camera->SetViewUp(0, 0, 1);
  renderer_->ResetCamera();
  camera->Zoom(1.4);
}

}  // namespace lio_sam_offline
