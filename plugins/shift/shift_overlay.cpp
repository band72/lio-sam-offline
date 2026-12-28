#include "shift_overlay.hpp"

#include <vtkCellArray.h>
#include <vtkLookupTable.h>
#include <vtkPointData.h>
#include <vtkPoints.h>
#include <vtkPolyData.h>
#include <vtkPolyDataMapper.h>
#include <vtkProperty.h>
#include <vtkTextProperty.h>
#include <vtkUnsignedCharArray.h>

#include <algorithm>
#include <cmath>

namespace lio_sam_offline {

namespace {
vtkPolyDataMapper* mapperOf(vtkActor* a) { return vtkPolyDataMapper::SafeDownCast(a->GetMapper()); }
}  // namespace

ShiftOverlay::ShiftOverlay(vtkRenderer* renderer) {
  const auto add = [&](vtkActor* a, float width, float size) {
    vtkNew<vtkPolyDataMapper> mapper;
    vtkNew<vtkPolyData> empty;
    mapper->SetInputData(empty);
    // As if nearer, so that the map does not hide it.
    mapper->SetResolveCoincidentTopologyToPolygonOffset();
    mapper->SetRelativeCoincidentTopologyLineOffsetParameters(0, -1e6);
    mapper->SetRelativeCoincidentTopologyPointOffsetParameter(-1e6);
    a->SetMapper(mapper);
    a->GetProperty()->LightingOff();
    a->GetProperty()->SetLineWidth(width);
    a->GetProperty()->SetPointSize(size);
    a->VisibilityOff();
    renderer->AddActor(a);
  };
  add(was_, 2, 1);
  add(path_, 2, 1);
  add(guides_, 3, 1);
  add(nodes_, 1, 7);
  was_->GetProperty()->SetColor(0.62, 0.64, 0.68);
  path_->GetProperty()->SetColor(1, 1, 1);

  scale_->SetNumberOfLabels(5);
  scale_->SetMaximumWidthInPixels(130);
  scale_->SetMaximumHeightInPixels(360);
  scale_->SetPosition(0.86, 0.25);
  scale_->SetWidth(0.13);
  scale_->SetHeight(0.5);
  scale_->SetVerticalTitleSeparation(8);
  scale_->UnconstrainedFontSizeOn();
  for (auto* t : {scale_->GetTitleTextProperty(), scale_->GetLabelTextProperty(), note_->GetTextProperty()}) {
    t->SetFontFamilyToArial();
    t->SetFontSize(14);
    t->SetColor(1, 1, 1);
    t->ItalicOff();
    t->BoldOff();
    t->ShadowOff();
  }
  scale_->VisibilityOff();
  renderer->AddViewProp(scale_);
  note_->GetPositionCoordinate()->SetCoordinateSystemToNormalizedViewport();
  note_->SetPosition(0.17, 0.03);
  note_->GetTextProperty()->SetBackgroundColor(0.05, 0.06, 0.07);
  note_->GetTextProperty()->SetBackgroundOpacity(0.85);
  note_->VisibilityOff();
  renderer->AddViewProp(note_);
}

void ShiftOverlay::hide() {
  shown_ = false;
  for (auto* a : {was_.Get(), path_.Get(), guides_.Get(), nodes_.Get()}) a->VisibilityOff();
  scale_->VisibilityOff();
  note_->VisibilityOff();
}

void ShiftOverlay::show(const PathShift& shift, ShiftPart part, ShiftLines way, int enlarged, double progress,
                        const LengthUnit& unit, const std::string& was) {
  const double largest = std::max(std::abs(summarize(shift, part).largest), 1e-6);
  const std::size_t n = shift.after.size();
  // A guideline moves only the way that is asked for, so that its length says the same as its colour.
  const auto only = [&](Eigen::Vector3d at, std::size_t i) {
    if (part == ShiftPart::Horizontal) at.z() = shift.after[i].z();
    if (part == ShiftPart::Height) at.head<2>() = shift.after[i].head<2>();
    return at;
  };
  vtkNew<vtkPoints> then, now, both;
  vtkNew<vtkCellArray> thenLine, nowLine, dots, lines;
  vtkNew<vtkUnsignedCharArray> dotColors, lineColors;
  for (auto* c : {dotColors.Get(), lineColors.Get()}) c->SetNumberOfComponents(3);
  thenLine->InsertNextCell(int(n));
  nowLine->InsertNextCell(int(n));
  for (std::size_t i = 0; i < n; ++i) {
    const Eigen::Vector3d from = only(drawnAt(shift, i, enlarged, 0), i), to = only(drawnAt(shift, i, enlarged, progress), i);
    const Eigen::Vector3d c = 255 * shiftColor(part, shift.moved(i, part) / largest * progress);
    const unsigned char rgb[] = {(unsigned char)(std::lround(c.x())), (unsigned char)(std::lround(c.y())),
                                 (unsigned char)(std::lround(c.z()))};
    thenLine->InsertCellPoint(then->InsertNextPoint(from.data()));
    const vtkIdType id = now->InsertNextPoint(to.data());
    nowLine->InsertCellPoint(id);
    dots->InsertNextCell(1, &id);
    dotColors->InsertNextTypedTuple(rgb);
    // Of heights, up is to the left.
    const Eigen::Vector3d other =
        way == ShiftLines::Moved ? from : Eigen::Vector3d(to + enlarged * progress * shift.moved(i, part) * besideAt(shift, i));
    const vtkIdType ends[] = {both->InsertNextPoint(other.data()), both->InsertNextPoint(to.data())};
    lines->InsertNextCell(2, ends);
    for (int e = 0; e < 2; ++e) lineColors->InsertNextTypedTuple(rgb);
  }
  const auto fill = [](vtkActor* a, vtkPoints* points, vtkCellArray* cells, bool dotted, vtkUnsignedCharArray* colors) {
    vtkNew<vtkPolyData> data;
    data->SetPoints(points);
    dotted ? data->SetVerts(cells) : data->SetLines(cells);
    if (colors) data->GetPointData()->SetScalars(colors);
    mapperOf(a)->SetInputData(data);
    mapperOf(a)->SetScalarVisibility(colors != nullptr);
    a->VisibilityOn();
  };
  fill(was_, then, thenLine, false, nullptr);
  fill(path_, now, nowLine, false, nullptr);
  fill(guides_, both, lines, false, lineColors);
  fill(nodes_, now, dots, true, dotColors);

  vtkNew<vtkLookupTable> colors;
  constexpr int kSteps = 128;
  const double high = largest / unit.metres, low = part == ShiftPart::Height ? -high : 0;
  colors->SetNumberOfTableValues(kSteps);
  colors->SetTableRange(low, high);
  for (int i = 0; i < kSteps; ++i) {
    const double at = double(i) / (kSteps - 1);
    const auto c = shiftColor(part, part == ShiftPart::Height ? 2 * at - 1 : at);
    colors->SetTableValue(i, c.x(), c.y(), c.z());
  }
  scale_->SetLookupTable(colors);
  scale_->SetLabelFormat(high < 10 ? "%.3f" : "%.1f");
  const char* what = part == ShiftPart::Height ? "Height" : part == ShiftPart::Horizontal ? "Horizontal" : "Movement";
  scale_->SetTitle((std::string(what) + "\n" + unit.label).c_str());
  scale_->VisibilityOn();
  std::string text = "Grey: path " + was + "   White: path now\n";
  text += way == ShiftLines::Moved    ? "Coloured lines: the way each keyframe moved"
          : part == ShiftPart::Height ? "Coloured lines: how far each keyframe moved, up to the left and down to the right"
                                      : "Coloured lines: how far each keyframe moved";
  text += enlarged > 1 ? "\nMovement drawn " + std::to_string(enlarged) + " times larger" : "\nTrue to scale";
  if (shift.startsJoined) text += "\nBoth starts are laid on each other: before, the map had no place on Earth";
  note_->SetInput(text.c_str());
  note_->VisibilityOn();
  added_ = added_ || !shown_;
  shown_ = true;
}

vtkIdType ShiftOverlay::guides() const { return shown_ ? mapperOf(guides_.Get())->GetInput()->GetNumberOfLines() : 0; }

Eigen::Vector3d ShiftOverlay::guideStart(vtkIdType i) const {
  return Eigen::Vector3d(mapperOf(guides_.Get())->GetInput()->GetPoint(2 * i));
}

Eigen::Vector3d ShiftOverlay::guideEnd(vtkIdType i) const {
  return Eigen::Vector3d(mapperOf(guides_.Get())->GetInput()->GetPoint(2 * i + 1));
}

Eigen::Vector3d ShiftOverlay::guideColor(vtkIdType i) const {
  return Eigen::Vector3d(mapperOf(guides_.Get())->GetInput()->GetPointData()->GetScalars()->GetTuple3(2 * i + 1)) / 255;
}

std::string ShiftOverlay::note() const { return shown_ ? note_->GetInput() : ""; }

}  // namespace lio_sam_offline
