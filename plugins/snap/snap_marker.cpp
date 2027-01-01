#include "snap_marker.hpp"

#include <vtkCamera.h>
#include <vtkCellArray.h>
#include <vtkCommand.h>
#include <vtkPoints.h>
#include <vtkPolyData.h>
#include <vtkPolyDataMapper2D.h>
#include <vtkProperty2D.h>
#include <vtkTextProperty.h>

#include <cmath>

namespace lio_sam_offline {
namespace {

constexpr double kSize = 9;  // pixels from the middle

const char* nameOf(SnapKind kind) {
  switch (kind) {
    case SnapKind::Mark: return "Landmark";
    case SnapKind::Corner: return "Corner";
    case SnapKind::Center: return "Center";
    case SnapKind::Node: return "Node";
    case SnapKind::Point: return "Point";
    default: return "Wall";
  }
}

vtkSmartPointer<vtkPolyData> shapeOf(SnapKind kind) {
  auto points = vtkSmartPointer<vtkPoints>::New();
  auto lines = vtkSmartPointer<vtkCellArray>::New();
  const auto line = [&](std::initializer_list<Eigen::Vector2d> through) {
    lines->InsertNextCell(int(through.size()));
    for (const auto& p : through) lines->InsertCellPoint(points->InsertNextPoint(p.x() * kSize, p.y() * kSize, 0));
  };
  if (kind == SnapKind::Corner) line({{-1, -1}, {1, -1}, {1, 1}, {-1, 1}, {-1, -1}});
  if (kind == SnapKind::Mark) line({{0, -1.2}, {1.2, 0}, {0, 1.2}, {-1.2, 0}, {0, -1.2}});
  if (kind == SnapKind::Point) line({{-0.8, 0}, {0.8, 0}}), line({{0, -0.8}, {0, 0.8}});
  if (kind == SnapKind::Node) line({{-1.3, -1.3}, {1.3, -1.3}, {1.3, 1.3}, {-1.3, 1.3}, {-1.3, -1.3}});  // round its dot
  if (kind == SnapKind::Wall) line({{-0.8, -0.8}, {0.8, 0.8}}), line({{-0.8, 0.8}, {0.8, -0.8}});
  if (kind == SnapKind::Center) {
    constexpr int kSides = 32;
    lines->InsertNextCell(kSides + 1);
    for (int i = 0; i <= kSides; ++i) {
      const double angle = 2 * M_PI * i / kSides;
      lines->InsertCellPoint(points->InsertNextPoint(kSize * std::cos(angle), kSize * std::sin(angle), 0));
    }
    line({{-0.35, 0}, {0.35, 0}}), line({{0, -0.35}, {0, 0.35}});
  }
  auto out = vtkSmartPointer<vtkPolyData>::New();
  out->SetPoints(points);
  out->SetLines(lines);
  return out;
}

}  // namespace

SnapMarker::SnapMarker(vtkRenderer* renderer) : renderer_(renderer) {
  watching_ = renderer->AddObserver(vtkCommand::StartEvent, this, &SnapMarker::hideBehind);
  const auto add = [&](vtkActor2D* actor, double r, double g, double b, float width) {
    vtkNew<vtkPolyDataMapper2D> mapper;
    vtkNew<vtkPolyData> empty;
    mapper->SetInputData(empty);
    actor->SetMapper(mapper);
    actor->GetProperty()->SetColor(r, g, b);
    actor->GetProperty()->SetLineWidth(width);
    actor->GetPositionCoordinate()->SetCoordinateSystemToWorld();
    actor->VisibilityOff();
    renderer->AddViewProp(actor);
  };
  add(edge_, 0.05, 0.06, 0.07, 6);
  add(shape_, 1.0, 0.95, 0.3, 3);
  auto* look = text_->GetTextProperty();
  look->SetFontSize(13);
  look->SetColor(1.0, 0.95, 0.3);
  look->SetBackgroundColor(0.05, 0.06, 0.07);
  look->SetBackgroundOpacity(0.85);
  look->SetJustificationToCentered();
  look->SetVerticalJustificationToTop();
  place_->SetCoordinateSystemToWorld();
  text_->GetPositionCoordinate()->SetCoordinateSystemToViewport();
  text_->GetPositionCoordinate()->SetReferenceCoordinate(place_);
  text_->SetPosition(0, -kSize - 7);
  text_->VisibilityOff();
  renderer->AddViewProp(text_);
}

SnapMarker::~SnapMarker() { renderer_->RemoveObserver(watching_); }

void SnapMarker::hideBehind() {
  if (!wanted_) return;
  auto* camera = renderer_->GetActiveCamera();
  const Eigen::Vector3d at(place_->GetValue()), eye(camera->GetPosition()), way(camera->GetDirectionOfProjection());
  const bool seen = camera->GetParallelProjection() || (at - eye).dot(way) > 0;
  for (auto* a : {edge_.Get(), shape_.Get()}) a->SetVisibility(seen);
  text_->SetVisibility(seen);
}

void SnapMarker::show(const std::optional<Snap>& snap) {
  wanted_ = snap.has_value();
  for (auto* a : {edge_.Get(), shape_.Get()}) {
    a->SetVisibility(snap.has_value());
    if (!snap) continue;
    vtkPolyDataMapper2D::SafeDownCast(a->GetMapper())->SetInputData(shapeOf(snap->kind));
    a->GetPositionCoordinate()->SetValue(snap->at.x(), snap->at.y(), snap->height);
  }
  text_->SetVisibility(snap.has_value());
  if (!snap) return;
  text_->SetInput(snap->name.empty() ? nameOf(snap->kind) : snap->name.c_str());
  place_->SetValue(snap->at.x(), snap->at.y(), snap->height);
  if (!std::exchange(shown_, true)) added_ = true;
}

std::string SnapMarker::label() const { return text_->GetVisibility() ? text_->GetInput() : ""; }

}  // namespace lio_sam_offline
