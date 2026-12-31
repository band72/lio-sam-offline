#pragma once
#include <vtkActor.h>
#include <vtkActor2D.h>
#include <vtkNew.h>
#include <vtkRenderer.h>
#include <vtkSmartPointer.h>
#include <vtkTextActor.h>

#include <optional>
#include <utility>

#include "measure.hpp"

namespace lio_sam_offline {

// Draws measurements: lines, their ends, and how long they are. Flat over a view from straight above, or in 3D at their heights.
class MeasureOverlay {
 public:
  explicit MeasureOverlay(vtkRenderer* renderer);
  ~MeasureOverlay();
  void setSolid(bool on) { solid_ = on; }  // draw the 3D measurements, or else those from above
  // `cursor`: where the next place of an unfinished measurement would be, in 3D at `cursorHeight`.
  void show(const std::vector<Measurement>& all, const std::optional<Eigen::Vector2d>& cursor, const LengthUnit& unit,
            std::optional<double> cursorHeight = {});
  // Whether a new text was added since the last call. VTK leaves a text out of the first image it should be in, so draw twice.
  bool addedText() { return std::exchange(added_, false); }
  void hide() { show({}, {}, {1, "", ""}); }
  std::vector<std::string> labels() const;  // those shown

 private:
  void write(const Eigen::Vector3d& at, const std::string& text, bool total);
  void hideBehind();  // texts whose place is behind the eye, which would show up mirrored

  vtkSmartPointer<vtkRenderer> renderer_;
  unsigned long watching_ = 0;
  vtkNew<vtkActor2D> edges_, lines_, ends_;  // the edges are darker and wider, to stand out from bright points
  // In 3D: actors in the map itself, so that VTK cuts off what is behind the eye.
  vtkNew<vtkActor> solidEdges_, solidLines_, solidEnds_;
  std::vector<vtkSmartPointer<vtkTextActor>> texts_;
  std::size_t used_ = 0;
  bool solid_ = false;
  bool added_ = false;
};

}  // namespace lio_sam_offline
