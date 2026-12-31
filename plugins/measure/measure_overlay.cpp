#include "measure_overlay.hpp"

#include <vtkCamera.h>
#include <vtkCellArray.h>
#include <vtkCommand.h>
#include <vtkCoordinate.h>
#include <vtkPoints.h>
#include <vtkPolyData.h>
#include <vtkPolyDataMapper.h>
#include <vtkPolyDataMapper2D.h>
#include <vtkProperty.h>
#include <vtkProperty2D.h>
#include <vtkTextProperty.h>

namespace lio_sam_offline {

MeasureOverlay::MeasureOverlay(vtkRenderer* renderer) : renderer_(renderer) {
  const auto add = [&](vtkActor2D* actor, double r, double g, double b, float width) {
    vtkNew<vtkPolyDataMapper2D> mapper;
    vtkNew<vtkPolyData> empty;
    vtkNew<vtkCoordinate> inMap;  // VTK works out the pixels again whenever the view moves
    inMap->SetCoordinateSystemToWorld();
    mapper->SetInputData(empty);
    mapper->SetTransformCoordinate(inMap);
    actor->SetMapper(mapper);
    actor->GetProperty()->SetColor(r, g, b);
    actor->GetProperty()->SetLineWidth(width);
    actor->GetProperty()->SetPointSize(width);
    actor->VisibilityOff();
    renderer_->AddViewProp(actor);
  };
  add(edges_, 0.05, 0.06, 0.07, 6);
  add(lines_, 0.55, 1.0, 0.35, 3);
  add(ends_, 0.55, 1.0, 0.35, 9);
  // Drawn as if nearer, so that the map does not hide them; the lines in front of their edges.
  const auto solid = [&](vtkActor* actor, double r, double g, double b, float width, double nearer) {
    vtkNew<vtkPolyDataMapper> mapper;
    vtkNew<vtkPolyData> empty;
    mapper->SetInputData(empty);
    mapper->SetResolveCoincidentTopologyToPolygonOffset();
    mapper->SetRelativeCoincidentTopologyLineOffsetParameters(0, nearer);
    mapper->SetRelativeCoincidentTopologyPointOffsetParameter(nearer);
    actor->SetMapper(mapper);
    actor->GetProperty()->LightingOff();
    actor->GetProperty()->SetColor(r, g, b);
    actor->GetProperty()->SetLineWidth(width);
    actor->GetProperty()->SetPointSize(width);
    actor->VisibilityOff();
    renderer_->AddActor(actor);
  };
  solid(solidEdges_, 0.05, 0.06, 0.07, 6, -1e6);
  solid(solidLines_, 0.55, 1.0, 0.35, 3, -2e6);
  solid(solidEnds_, 0.55, 1.0, 0.35, 9, -2e6);
  watching_ = renderer_->AddObserver(vtkCommand::StartEvent, this, &MeasureOverlay::hideBehind);
}

MeasureOverlay::~MeasureOverlay() { renderer_->RemoveObserver(watching_); }

void MeasureOverlay::hideBehind() {
  auto* camera = renderer_->GetActiveCamera();
  const Eigen::Vector3d eye(camera->GetPosition()), way(camera->GetDirectionOfProjection());
  for (std::size_t i = 0; i < used_; ++i) {
    const Eigen::Vector3d at(texts_[i]->GetPositionCoordinate()->GetValue());
    texts_[i]->SetVisibility(!solid_ || (at - eye).dot(way) > 0);
  }
}

void MeasureOverlay::show(const std::vector<Measurement>& all, const std::optional<Eigen::Vector2d>& cursor,
                          const LengthUnit& unit, std::optional<double> cursorHeight) {
  vtkNew<vtkPoints> points;
  vtkNew<vtkCellArray> lines, ends;
  used_ = 0;
  for (Measurement m : all) {
    if (m.height.empty() == solid_) continue;  // of the other tool
    const bool open = !m.done;
    if (open && cursor && (!solid_ || cursorHeight)) {
      m.at.push_back(*cursor);
      if (solid_) m.height.push_back(*cursorHeight);
    }
    if (m.at.empty()) continue;
    const auto place = [&](std::size_t i) {
      return Eigen::Vector3d(m.at[i].x(), m.at[i].y(), m.height.empty() ? 0 : m.height[i]);
    };
    std::vector<vtkIdType> ids;
    for (std::size_t i = 0; i < m.at.size(); ++i) {
      const Eigen::Vector3d p = place(i);
      ids.push_back(points->InsertNextPoint(p.data()));
      ends->InsertNextCell(1, &ids.back());
    }
    if (m.kind == MeasureKind::Area && ids.size() > 2) ids.push_back(ids.front());
    if (ids.size() < 2) continue;
    lines->InsertNextCell(vtkIdType(ids.size()), ids.data());
    for (std::size_t i = 1; i < ids.size(); ++i) {
      const Eigen::Vector3d a = place(i - 1), b = place(i % m.at.size());
      write((a + b) / 2, lengthText((b - a).norm(), unit), false);
    }
    if (m.kind == MeasureKind::Path && m.at.size() > 2)
      write(place(m.at.size() - 1), "Total " + lengthText(lengthOf(m), unit), true);
    if (m.kind == MeasureKind::Area && m.at.size() > 2) {
      Eigen::Vector3d middle(0, 0, 0);
      for (std::size_t i = 0; i < m.at.size(); ++i) middle += place(i) / double(m.at.size());
      write(middle, crossesItself(m) ? "Outline crosses itself" : areaText(areaOf(m), unit), true);
    }
  }
  vtkNew<vtkPolyData> outline, dots;
  outline->SetPoints(points);
  outline->SetLines(lines);
  dots->SetPoints(points);
  dots->SetVerts(ends);
  const bool any = points->GetNumberOfPoints() > 0;
  for (auto* a : {edges_.Get(), lines_.Get()}) vtkPolyDataMapper2D::SafeDownCast(a->GetMapper())->SetInputData(outline);
  vtkPolyDataMapper2D::SafeDownCast(ends_->GetMapper())->SetInputData(dots);
  for (auto* a : {edges_.Get(), lines_.Get(), ends_.Get()}) a->SetVisibility(any && !solid_);
  for (auto* a : {solidEdges_.Get(), solidLines_.Get()}) vtkPolyDataMapper::SafeDownCast(a->GetMapper())->SetInputData(outline);
  vtkPolyDataMapper::SafeDownCast(solidEnds_->GetMapper())->SetInputData(dots);
  for (auto* a : {solidEdges_.Get(), solidLines_.Get(), solidEnds_.Get()}) a->SetVisibility(any && solid_);
  for (std::size_t i = used_; i < texts_.size(); ++i) texts_[i]->VisibilityOff();
}

void MeasureOverlay::write(const Eigen::Vector3d& at, const std::string& text, bool total) {
  if (used_ == texts_.size()) {
    auto t = vtkSmartPointer<vtkTextActor>::New();
    t->GetPositionCoordinate()->SetCoordinateSystemToWorld();
    auto* look = t->GetTextProperty();
    look->SetFontSize(15);
    look->SetBackgroundColor(0.05, 0.06, 0.07);
    look->SetBackgroundOpacity(0.85);
    look->SetVerticalJustificationToCentered();
    renderer_->AddViewProp(t);
    texts_.push_back(t);
    added_ = true;
  }
  auto& t = texts_[used_++];
  t->SetInput(text.c_str());
  t->GetPositionCoordinate()->SetValue(at.x(), at.y(), at.z());
  auto* look = t->GetTextProperty();
  look->SetBold(total);
  total ? look->SetColor(0.55, 1.0, 0.35) : look->SetColor(1, 1, 1);
  look->SetJustificationToCentered();
  look->SetLineOffset(0);
  t->VisibilityOn();
}

std::vector<std::string> MeasureOverlay::labels() const {
  std::vector<std::string> out;
  for (std::size_t i = 0; i < used_; ++i) out.push_back(texts_[i]->GetInput());
  return out;
}

}  // namespace lio_sam_offline
