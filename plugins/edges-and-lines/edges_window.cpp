// Edges and lines in the main window: reading them onto the open map, drawing them, and measuring to their ends.
#include <vtkCellArray.h>
#include <vtkNew.h>
#include <vtkPoints.h>
#include <vtkPolyData.h>
#include <vtkPolyDataMapper.h>
#include <vtkProperty.h>
#include <vtkRenderer.h>
#include <vtkUnsignedCharArray.h>
#include <vtkCellData.h>

#include <QAction>
#include <QFileDialog>
#include <QFileInfo>
#include <QStatusBar>

#include "edges.hpp"
#include "main_window.hpp"

namespace lio_sam_offline {

void MainWindow::makeEdgesTool() {
  edgesActor_ = vtkSmartPointer<vtkActor>::New();
  edgesActor_->SetMapper(vtkSmartPointer<vtkPolyDataMapper>::New());
  edgesActor_->GetProperty()->SetLineWidth(5);
  edgesActor_->GetProperty()->SetRenderLinesAsTubes(true);
  edgesActor_->GetProperty()->SetLighting(false);
  edgesActor_->PickableOff();
  edgesActor_->VisibilityOff();
  scene_.renderer()->AddActor(edgesActor_);
  // The grid on walls is thin and faint, so that the edges stand out from it.
  gridActor_ = vtkSmartPointer<vtkActor>::New();
  gridActor_->SetMapper(vtkSmartPointer<vtkPolyDataMapper>::New());
  gridActor_->GetProperty()->SetColor(0.6, 0.62, 0.66);
  gridActor_->GetProperty()->SetLighting(false);
  gridActor_->PickableOff();
  gridActor_->VisibilityOff();
  scene_.renderer()->AddActor(gridActor_);
  edgesAction_ = new QAction("Edges and lines…", this);
  edgesAction_->setObjectName("edgesAndLines");
  edgesAction_->setCheckable(true);
  edgesAction_->setToolTip("Draws the lines of a PLY file over the map; measuring can take their ends");
  connect(edgesAction_, &QAction::triggered, this, &MainWindow::showEdges);
}

void MainWindow::showEdges(bool on) {
  if (on) {
    const auto path = QFileDialog::getOpenFileName(this, "Open edges and lines", {}, "Edges and lines (*.ply)");
    if (!path.isEmpty() && !busy_ && map_.cloud) openLinesAt(path);
  } else {
    edges_.clear(), edgeKinds_.clear();
  }
  placeEdges();
  updateControls();
  redraw();
}

void MainWindow::openLinesAt(const QString& path) {
  if (busy_) return;
  if (!map_.cloud) {
    emit failed("Open the map or cloud that " + path + " belongs to first.");
    return;
  }
  try {
    const Edges read = readEdges(path.toStdString());
    // A file that does not say its unit is taken to be in the one shown.
    const double metres = read.metres.value_or(map_.las ? map_.las->horizontal : unit().metres);
    const Eigen::Vector3d origin = map_.origin.value_or(Eigen::Vector3d::Zero());
    Eigen::Vector3d low = Eigen::Vector3d::Constant(1e300), high = -low;
    for (const auto& p : *map_.cloud) {
      const Eigen::Vector3d at(p.x, p.y, p.z);
      low = low.cwiseMin(at), high = high.cwiseMax(at);
    }
    std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> lines;
    std::vector<int> kinds;
    bool near = false;
    for (const auto& e : read.lines) {
      lines.emplace_back(e.a * metres - origin, e.b * metres - origin), kinds.push_back(e.kind);
      for (const auto& end : {lines.back().first, lines.back().second})
        near = near || ((end.head<2>() - low.head<2>()).minCoeff() > -100 && (high.head<2>() - end.head<2>()).minCoeff() > -100);
    }
    if (!near) {
      emit failed(path + " is nowhere near the map. Check that both are in the same coordinate system and unit.");
      return;
    }
    edges_ = std::move(lines), edgeKinds_ = std::move(kinds), edgesOn_ = map_.cloud;
    placeEdges();
    updateControls();
    redraw();
    statusBar()->showMessage(QString("%1 lines from %2").arg(edges_.size()).arg(QFileInfo(path).fileName()));
    emit finished();
  } catch (const std::exception& e) {
    emit failed(path + " could not be used: " + QString::fromUtf8(e.what()));
  }
}

std::size_t MainWindow::linesShown() const { return edgesActor_->GetVisibility() ? edges_.size() : 0; }

void MainWindow::placeEdges() {
  if (edgesOn_ != map_.cloud) edges_.clear(), edgeKinds_.clear();  // the map has moved from under them
  edgesOn_ = map_.cloud;
  // Wall feet, wall tops, corners, poles; white where the file does not say.
  static constexpr unsigned char kColours[][3] = {{80, 170, 255}, {150, 120, 255}, {255, 80, 80}, {90, 230, 90}, {255, 255, 255}};
  vtkNew<vtkPoints> points;
  points->SetDataTypeToDouble();
  vtkNew<vtkCellArray> cells, grid;
  vtkNew<vtkUnsignedCharArray> colours;
  colours->SetNumberOfComponents(3);
  for (std::size_t i = 0; i < edges_.size(); ++i) {
    const vtkIdType ids[2] = {points->InsertNextPoint(edges_[i].first.data()), points->InsertNextPoint(edges_[i].second.data())};
    if (edgeKinds_[i] == 4) {
      grid->InsertNextCell(2, ids);
    } else {
      cells->InsertNextCell(2, ids);
      colours->InsertNextTypedTuple(kColours[edgeKinds_[i] < 0 ? 4 : edgeKinds_[i]]);
    }
  }
  vtkNew<vtkPolyData> data;
  data->SetPoints(points);
  data->SetLines(cells);
  data->GetCellData()->SetScalars(colours);
  vtkPolyDataMapper::SafeDownCast(edgesActor_->GetMapper())->SetInputData(data);
  edgesActor_->SetVisibility(!edges_.empty() && !scene_.isEditor());
  vtkNew<vtkPolyData> gridData;
  gridData->SetPoints(points);
  gridData->SetLines(grid);
  vtkPolyDataMapper::SafeDownCast(gridActor_->GetMapper())->SetInputData(gridData);
  gridActor_->SetVisibility(edgesActor_->GetVisibility());
}

// The end of a line under the mouse: seen from above within reach, or with `solid` within a few pixels on screen.
std::optional<Snap> MainWindow::lineEndAt(int x, int y, bool solid) const {
  if (!snapping() || linesShown() == 0) return std::nullopt;
  const Eigen::Vector2d mouse(x, y), at = solid ? mouse : scene_.fromAbove(x, y);
  double least = solid ? 10 : snapReach(x, y);  // pixels, or metres
  std::optional<Snap> nearest;
  for (const auto& line : edges_)
    for (const auto& end : {line.first, line.second}) {
      const double away = solid ? (scene_.toPixels(end) - mouse).norm() : (end.head<2>() - at).norm();
      // Of ends above one another, seen from above, the lowest.
      if (away < least || (nearest && away == least && end.z() < nearest->height))
        least = away, nearest = Snap{end.head<2>(), SnapKind::Mark, "line end", end.z()};
    }
  return nearest;
}

}  // namespace lio_sam_offline
