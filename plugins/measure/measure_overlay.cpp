#include "measure_overlay.hpp"

#include <vtkCellArray.h>
#include <vtkCoordinate.h>
#include <vtkPoints.h>
#include <vtkPolyData.h>
#include <vtkPolyDataMapper2D.h>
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
}

void MeasureOverlay::show(const std::vector<Measurement>& all, const std::optional<Eigen::Vector2d>& cursor,
                          const LengthUnit& unit) {
  vtkNew<vtkPoints> points;
  vtkNew<vtkCellArray> lines, ends;
  used_ = 0;
  for (Measurement m : all) {
    const bool open = !m.done;
    if (open && cursor) m.at.push_back(*cursor);
    if (m.at.empty()) continue;
    std::vector<vtkIdType> ids;
    for (const auto& p : m.at) {
      ids.push_back(points->InsertNextPoint(p.x(), p.y(), 0));
      ends->InsertNextCell(1, &ids.back());
    }
    if (m.kind == MeasureKind::Area && ids.size() > 2) ids.push_back(ids.front());
    if (ids.size() < 2) continue;
    lines->InsertNextCell(vtkIdType(ids.size()), ids.data());
    for (std::size_t i = 1; i < ids.size(); ++i) {
      const Eigen::Vector2d &a = m.at[i - 1], &b = m.at[i % m.at.size()];
      write((a + b) / 2, lengthText((b - a).norm(), unit), false);
    }
    if (m.kind == MeasureKind::Path && m.at.size() > 2) write(m.at.back(), "Total " + lengthText(lengthOf(m), unit), true);
    if (m.kind == MeasureKind::Area && m.at.size() > 2) {
      Eigen::Vector2d middle(0, 0);
      for (const auto& p : m.at) middle += p / double(m.at.size());
      write(middle, crossesItself(m) ? "Outline crosses itself" : areaText(areaOf(m), unit), true);
    }
  }
  vtkNew<vtkPolyData> outline, dots;
  outline->SetPoints(points);
  outline->SetLines(lines);
  dots->SetPoints(points);
  dots->SetVerts(ends);
  for (auto* a : {edges_.Get(), lines_.Get()}) vtkPolyDataMapper2D::SafeDownCast(a->GetMapper())->SetInputData(outline);
  vtkPolyDataMapper2D::SafeDownCast(ends_->GetMapper())->SetInputData(dots);
  for (auto* a : {edges_.Get(), lines_.Get(), ends_.Get()}) a->SetVisibility(points->GetNumberOfPoints() > 0);
  for (std::size_t i = used_; i < texts_.size(); ++i) texts_[i]->VisibilityOff();
}

void MeasureOverlay::write(const Eigen::Vector2d& at, const std::string& text, bool total) {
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
  t->GetPositionCoordinate()->SetValue(at.x(), at.y(), 0);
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
