#pragma once
#include <vtkActor2D.h>
#include <vtkNew.h>
#include <vtkRenderer.h>
#include <vtkSmartPointer.h>
#include <vtkTextActor.h>

#include <optional>
#include <utility>

#include "measure.hpp"

namespace lio_sam_offline {

// Draws measurements over a view from straight above: lines, their ends, and how long they are.
class MeasureOverlay {
 public:
  explicit MeasureOverlay(vtkRenderer* renderer);
  // `cursor`: where the next place of an unfinished measurement would be.
  void show(const std::vector<Measurement>& all, const std::optional<Eigen::Vector2d>& cursor, const LengthUnit& unit);
  // Whether a new text was added since the last call. VTK leaves a text out of the first image it should be in, so draw twice.
  bool addedText() { return std::exchange(added_, false); }
  void hide() { show({}, {}, {1, "", ""}); }
  std::vector<std::string> labels() const;  // those shown

 private:
  void write(const Eigen::Vector2d& at, const std::string& text, bool total);

  vtkRenderer* renderer_;
  vtkNew<vtkActor2D> edges_, lines_, ends_;  // the edges are darker and wider, to stand out from bright points
  std::vector<vtkSmartPointer<vtkTextActor>> texts_;
  std::size_t used_ = 0;
  bool added_ = false;
};

}  // namespace lio_sam_offline
