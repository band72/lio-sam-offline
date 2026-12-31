#pragma once
#include <vtkActor2D.h>
#include <vtkCoordinate.h>
#include <vtkNew.h>
#include <vtkRenderer.h>
#include <vtkSmartPointer.h>
#include <vtkTextActor.h>

#include <string>
#include <utility>

#include "snap.hpp"

namespace lio_sam_offline {

// Shows where a click would snap to, over a view from straight above: a square on a corner, a circle on a centre, a diamond on a
// landmark, a cross on a wall. Keeps its size on screen.
class SnapMarker {
 public:
  explicit SnapMarker(vtkRenderer* renderer);
  ~SnapMarker();
  void show(const std::optional<Snap>& snap);
  bool addedText() { return std::exchange(added_, false); }  // as in MeasureOverlay
  std::string label() const;                                 // what is shown; empty: nothing

 private:
  void hideBehind();  // while its place is behind the eye, where it would show up mirrored

  vtkSmartPointer<vtkRenderer> renderer_;
  unsigned long watching_ = 0;
  bool wanted_ = false;
  vtkNew<vtkActor2D> edge_, shape_;  // the edge is darker and wider, to stand out from bright points
  vtkNew<vtkCoordinate> place_;      // what the text is below
  vtkNew<vtkTextActor> text_;
  bool shown_ = false, added_ = false;
};

}  // namespace lio_sam_offline
