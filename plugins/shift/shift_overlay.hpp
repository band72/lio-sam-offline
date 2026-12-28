#pragma once
#include <vtkActor.h>
#include <vtkNew.h>
#include <vtkRenderer.h>
#include <vtkScalarBarActor.h>
#include <vtkTextActor.h>

#include <string>
#include <utility>

#include "coordinates.hpp"
#include "shift.hpp"

namespace lio_sam_offline {

// Draws how the path moved: where it was in grey, and at each keyframe a line coloured by how far.
// With a scale of the colours, and a note that says how much larger than true the movement is drawn.
class ShiftOverlay {
 public:
  explicit ShiftOverlay(vtkRenderer* renderer);
  // `progress`: 0 shows the path where it was, 1 where it is now.
  void show(const PathShift& shift, ShiftPart part, ShiftLines way, int enlarged, double progress, const LengthUnit& unit,
            const std::string& was);
  void hide();
  // Whether a text appeared since the last call. VTK leaves it out of the first image it should be in, so draw twice.
  bool addedText() { return std::exchange(added_, false); }
  bool isShown() const { return shown_; }
  vtkIdType guides() const;  // lines drawn
  Eigen::Vector3d guideStart(vtkIdType i) const;
  Eigen::Vector3d guideEnd(vtkIdType i) const;    // where one ends now
  Eigen::Vector3d guideColor(vtkIdType i) const;  // from 0 to 1
  std::string note() const;

 private:
  vtkNew<vtkActor> was_, guides_, path_, nodes_;
  vtkNew<vtkScalarBarActor> scale_;
  vtkNew<vtkTextActor> note_;
  bool shown_ = false, added_ = false;
};

}  // namespace lio_sam_offline
