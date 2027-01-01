#include "area_tool.hpp"

#include <vtkCellArray.h>
#include <vtkCommand.h>
#include <vtkCoordinate.h>
#include <vtkPoints.h>
#include <vtkPolyData.h>
#include <vtkPolyDataMapper2D.h>
#include <vtkProperty2D.h>

#include <QFile>
#include <QLabel>
#include <QPushButton>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>

#include "measure.hpp"

namespace lio_sam_offline {

AreaTool::AreaTool(vtkRenderer* renderer) : renderer_(renderer) {
  auto* layout = new QVBoxLayout(this);
  auto* help = new QLabel(
      "Click the corners of the area to certify, in order. Backspace takes one away, Escape ends.\n"
      "Save it as approved-area.csv in the submittal folder.");
  help->setWordWrap(true);
  layout->addWidget(help);
  size_ = new QLabel;
  size_->setObjectName("areaSize");
  size_->setWordWrap(true);
  layout->addWidget(size_);
  const auto button = [&](const char* name, const QString& text) {
    auto* b = new QPushButton(text);
    b->setObjectName(name);
    layout->addWidget(b);
    return b;
  };
  connect(button("openArea", "Open…"), &QPushButton::clicked, this, &AreaTool::openAsked);
  save_ = button("saveArea", "Save…");
  connect(save_, &QPushButton::clicked, this, &AreaTool::saveAsked);
  remove_ = button("removeCorner", "Take away last corner");
  connect(remove_, &QPushButton::clicked, this, &AreaTool::removeLast);
  clear_ = button("clearArea", "Clear");
  connect(clear_, &QPushButton::clicked, this, &AreaTool::clear);
  layout->addStretch();

  vtkNew<vtkPolyDataMapper2D> mapper;
  vtkNew<vtkPolyData> empty;
  vtkNew<vtkCoordinate> inMap;
  inMap->SetCoordinateSystemToWorld();
  mapper->SetInputData(empty);
  mapper->SetTransformCoordinate(inMap);
  actor_->SetMapper(mapper);
  actor_->GetProperty()->SetColor(1.0, 0.85, 0.2);
  actor_->GetProperty()->SetPointSize(4);
  actor_->VisibilityOff();
  renderer_->AddViewProp(actor_);
  watching_ = renderer_->AddObserver(vtkCommand::StartEvent, this, &AreaTool::draw);
  refresh();
}

AreaTool::~AreaTool() {
  renderer_->RemoveObserver(watching_);
  renderer_->RemoveViewProp(actor_);
}

void AreaTool::setMap(const std::optional<Eigen::Vector3d>& origin, const LengthUnit& unit, double floor) {
  origin_ = origin.value_or(Eigen::Vector3d::Zero()), unit_ = unit, floor_ = floor;
  refresh();
}

void AreaTool::add(const Eigen::Vector2d& corner) {
  corners_.push_back(corner);
  refresh();
}

void AreaTool::removeLast() {
  if (!corners_.empty()) corners_.pop_back();
  refresh();
}

void AreaTool::clear() {
  corners_.clear();
  refresh();
}

void AreaTool::save(const QString& path) {
  Outline full = corners_;
  for (auto& c : full) c += origin_.head<2>();
  QFile file(path);
  const std::string text = outlineCsv(full, unit_.meters);
  if (!file.open(QIODevice::WriteOnly) || file.write(text.data(), qint64(text.size())) != qint64(text.size()) || !file.flush())
    emit failed("The approved area could not be saved to " + path);
}

void AreaTool::open(const QString& path) {
  try {
    Outline read = readOutline(path.toStdString(), unit_.meters);
    for (auto& c : read) c -= origin_.head<2>();
    corners_ = std::move(read);
    refresh();
  } catch (const std::exception& e) {
    emit failed(path + " could not be used: " + QString::fromUtf8(e.what()));
  }
}

void AreaTool::refresh() {
  const std::string fault = outlineFault(corners_);
  QString text = QString::number(corners_.size()) + (corners_.size() == 1 ? " corner" : " corners");
  if (corners_.size() >= 3)
    text += "\n" + QString::fromStdString(fault.empty() ? areaText(sizeOf(corners_), unit_) : "Not an outline: " + fault + ".");
  size_->setText(text);
  save_->setEnabled(fault.empty());
  remove_->setEnabled(!corners_.empty());
  clear_->setEnabled(!corners_.empty());
  draw();
  emit changed();
}

void AreaTool::draw() {
  vtkNew<vtkPoints> points;
  vtkNew<vtkCellArray> cells;
  if (!corners_.empty()) {
    // How far 10 pixels are, at the first corner.
    const auto pixels = [&](double x, double y) {
      renderer_->SetWorldPoint(x, y, floor_, 1);
      renderer_->WorldToDisplay();
      const double* at = renderer_->GetDisplayPoint();
      return Eigen::Vector2d(at[0], at[1]);
    };
    const Eigen::Vector2d first = corners_.front();
    const double meter = (pixels(first.x() + 1, first.y()) - pixels(first.x(), first.y())).norm();
    double around = 0;
    for (std::size_t i = 0; i < corners_.size(); ++i) around += (corners_[(i + 1) % corners_.size()] - corners_[i]).norm();
    const double step = std::max(meter > 0 ? 10 / meter : around / 200, around / 5000);
    const std::size_t sides = corners_.size() < 3 ? corners_.size() - 1 : corners_.size();
    const auto dot = [&](const Eigen::Vector2d& p) {
      const vtkIdType id = points->InsertNextPoint(p.x(), p.y(), floor_);
      cells->InsertNextCell(1, &id);
    };
    for (std::size_t i = 0; i < sides; ++i) {
      const Eigen::Vector2d a = corners_[i], side = corners_[(i + 1) % corners_.size()] - a;
      const int n = step > 0 ? std::max(1, int(std::ceil(side.norm() / step))) : 1;
      for (int k = 0; k < n; ++k) dot(a + side * (double(k) / n));
    }
    if (sides < corners_.size()) dot(corners_.back());
  }
  dots_ = int(points->GetNumberOfPoints());
  vtkNew<vtkPolyData> data;
  data->SetPoints(points);
  data->SetVerts(cells);
  vtkPolyDataMapper2D::SafeDownCast(actor_->GetMapper())->SetInputData(data);
  actor_->SetVisibility(dots_ > 0);
}

}  // namespace lio_sam_offline
