// SLAM warnings in the main window: the list, the stretches coloured on the path, and the export.
#include <vtkCellArray.h>
#include <vtkNew.h>
#include <vtkPoints.h>
#include <vtkPolyData.h>
#include <vtkPolyDataMapper.h>
#include <vtkProperty.h>
#include <vtkRenderer.h>

#include <QAction>
#include <QDialog>
#include <QFileDialog>
#include <QHeaderView>
#include <QLabel>
#include <QPushButton>
#include <QStatusBar>
#include <QTableWidget>
#include <QVBoxLayout>

#include "lio_sam_offline/slam_log.hpp"
#include "main_window.hpp"

namespace lio_sam_offline {

void MainWindow::makeSlamLogTool() {
  slamActor_ = vtkSmartPointer<vtkActor>::New();
  slamActor_->SetMapper(vtkSmartPointer<vtkPolyDataMapper>::New());
  slamActor_->GetProperty()->SetColor(1.0, 0.55, 0.0);
  slamActor_->GetProperty()->SetLineWidth(9);
  slamActor_->GetProperty()->SetPointSize(14);
  slamActor_->GetProperty()->SetRenderPointsAsSpheres(true);
  slamActor_->GetProperty()->SetRenderLinesAsTubes(true);
  slamActor_->GetProperty()->SetLighting(false);
  slamActor_->PickableOff();
  slamActor_->VisibilityOff();
  scene_.renderer()->AddActor(slamActor_);

  slamDialog_ = new QDialog(this);
  slamDialog_->setWindowTitle("SLAM warnings");
  slamDialog_->resize(900, 320);
  auto* layout = new QVBoxLayout(slamDialog_);
  auto* summary = new QLabel(slamDialog_);
  summary->setObjectName("slamWarningsSummary");
  summary->setWordWrap(true);
  layout->addWidget(summary);
  slamTable_ = new QTableWidget(0, 6, slamDialog_);
  slamTable_->setObjectName("slamWarningsTable");
  slamTable_->setHorizontalHeaderLabels({"Time (s)", "Scan", "Scans", "Warning", "Detail", "What to do"});
  slamTable_->setEditTriggers(QAbstractItemView::NoEditTriggers);
  slamTable_->setSelectionBehavior(QAbstractItemView::SelectRows);
  slamTable_->horizontalHeader()->setStretchLastSection(true);
  slamTable_->verticalHeader()->hide();
  layout->addWidget(slamTable_);
  auto* button = new QPushButton("Export log…", slamDialog_);
  button->setObjectName("exportSlamLog");
  layout->addWidget(button, 0, Qt::AlignRight);
  connect(button, &QPushButton::clicked, this, [this] {
    const auto path = QFileDialog::getSaveFileName(slamDialog_, "Export SLAM log", "slam-log.csv",
                                                   "Comma-separated (*.csv);;Web page (*.html)");
    if (!path.isEmpty()) exportSlamLogTo(path);
  });
  // A double click goes to where it happened.
  connect(slamTable_, &QTableWidget::cellDoubleClicked, this, [this](int row, int) {
    if (!map_.slam || map_.trajectory.empty() || std::size_t(row) >= map_.slam->events.size()) return;
    const auto place = placeOf(map_, map_.slam->events[std::size_t(row)]);
    scene_.zoomTo(map_.trajectory[place.keyframe].position.cast<double>());
    redraw();
  });
  connect(slamDialog_, &QDialog::finished, this, [this] {
    placeSlamLog();
    updateControls();
    redraw();
  });

  slamAction_ = new QAction("SLAM warnings…", this);
  slamAction_->setObjectName("slamWarnings");
  slamAction_->setCheckable(true);
  slamAction_->setToolTip("What went wrong, or nearly, while the recording was mapped, and where");
  connect(slamAction_, &QAction::triggered, this, &MainWindow::showSlamLog);
}

void MainWindow::showSlamLog(bool on) {
  if (on)
    slamDialog_->show();
  else
    slamDialog_->hide();
  slamOn_.reset();  // fill the list anew
  placeSlamLog();
  updateControls();
  redraw();
}

void MainWindow::placeSlamLog() {
  const bool shown = !slamDialog_->isHidden() && map_.slam && !map_.trajectory.empty();
  if (!shown) {
    if (!map_.slam) slamDialog_->hide();
    slamActor_->VisibilityOff();
    slamStretches_ = 0, slamOn_.reset();
    return;
  }
  const auto& events = map_.slam->events;
  if (slamOn_ != map_.cloud) {
    slamOn_ = map_.cloud;
    slamDialog_->findChild<QLabel*>("slamWarningsSummary")
        ->setText(QString::fromStdString(describe(*map_.slam)) + ". Double-click a warning to go there.");
    slamTable_->setRowCount(int(events.size()));
    for (std::size_t i = 0; i < events.size(); ++i) {
      const auto& e = events[i];
      const QString cells[] = {QString::number(placeOf(map_, e).seconds, 'f', 1),
                               QString::number(e.firstScan),
                               QString::number(e.scans),
                               nameOf(e.kind),
                               QString::fromStdString(e.detail),
                               whatToDo(e.kind)};
      for (int column = 0; column < 6; ++column) slamTable_->setItem(int(i), column, new QTableWidgetItem(cells[column]));
    }
    slamTable_->resizeColumnsToContents();
  }
  // The stretches of the path: a dot where one begins, and the path from there to where it ends.
  vtkNew<vtkPoints> points;
  vtkNew<vtkCellArray> dots, lines;
  slamStretches_ = 0;
  for (const auto& e : events) {
    if (e.kind == SlamEvent::ScanSkipped) continue;
    const std::size_t from = placeOf(map_, e).keyframe;
    SlamEvent end = e;
    end.fromNs = e.toNs;
    const std::size_t to = placeOf(map_, end).keyframe;
    vtkIdType last = -1;
    for (std::size_t k = from; k <= to; ++k) {
      const Eigen::Vector3d at = map_.trajectory[k].position.cast<double>();
      const vtkIdType id = points->InsertNextPoint(at.data());
      if (last < 0) {
        dots->InsertNextCell(1, &id);
      } else {
        const vtkIdType ids[2] = {last, id};
        lines->InsertNextCell(2, ids);
      }
      last = id;
    }
    ++slamStretches_;
  }
  vtkNew<vtkPolyData> data;
  data->SetPoints(points);
  data->SetVerts(dots);
  data->SetLines(lines);
  vtkPolyDataMapper::SafeDownCast(slamActor_->GetMapper())->SetInputData(data);
  slamActor_->SetVisibility(slamStretches_ > 0);
}

std::size_t MainWindow::slamStretchesShown() const { return slamActor_->GetVisibility() ? slamStretches_ : 0; }

void MainWindow::exportSlamLogTo(const QString& path) {
  if (busy_) return;
  try {
    exportSlamLog(map_, path.toStdString());
    statusBar()->showMessage("SLAM log saved to " + path);
    emit finished();
  } catch (const std::exception& e) {
    emit failed(QString::fromUtf8(e.what()));
  }
}

}  // namespace lio_sam_offline
