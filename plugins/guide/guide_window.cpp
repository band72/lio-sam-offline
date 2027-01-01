// The survey steps in the main window: the list, and a button that does the next one.
#include <QAction>
#include <QDialog>
#include <QHeaderView>
#include <QPushButton>
#include <QTableWidget>
#include <QVBoxLayout>

#include "guide.hpp"
#include "main_window.hpp"

namespace lio_sam_offline {

void MainWindow::showGuide() {
  if (!guideDialog_) {
    guideDialog_ = new QDialog(this);
    guideDialog_->setWindowTitle("Survey steps");
    guideDialog_->resize(760, 320);
    auto* layout = new QVBoxLayout(guideDialog_);
    guideTable_ = new QTableWidget(0, 3, guideDialog_);
    guideTable_->setObjectName("guideTable");
    guideTable_->setHorizontalHeaderLabels({"Step", "State", "Note"});
    guideTable_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    guideTable_->setSelectionBehavior(QAbstractItemView::SelectRows);
    guideTable_->horizontalHeader()->setStretchLastSection(true);
    layout->addWidget(guideTable_);
    guideNext_ = new QPushButton(guideDialog_);
    guideNext_->setObjectName("guideNext");
    layout->addWidget(guideNext_, 0, Qt::AlignRight);
    connect(guideNext_, &QPushButton::clicked, this, [this] {
      const auto steps = surveySteps(map_, trail_);  // kept: nextStep() points into it
      if (const auto* next = nextStep(steps)) doGuideStep(QString::fromStdString(next->action));
    });
    connect(guideTable_, &QTableWidget::cellDoubleClicked, this,
            [this](int row) { doGuideStep(QString::fromStdString(surveySteps(map_, trail_).at(std::size_t(row)).action)); });
  }
  updateGuide();
  guideDialog_->show();
  guideDialog_->raise();
}

void MainWindow::updateGuide() {
  if (!guideDialog_) return;
  static const char* const kStates[] = {"To do", "Done", "Done, read it", "Not known"};
  const auto steps = surveySteps(map_, trail_);
  guideTable_->setRowCount(int(steps.size()));
  for (int row = 0; row < int(steps.size()); ++row) {
    const auto& s = steps[std::size_t(row)];
    const QString cells[] = {QString::fromStdString(s.title), kStates[s.state], QString::fromStdString(s.detail)};
    for (int c = 0; c < 3; ++c) guideTable_->setItem(row, c, new QTableWidgetItem(cells[c]));
  }
  guideTable_->resizeColumnToContents(0);
  const auto* next = nextStep(steps);
  guideNext_->setEnabled(!busy_ && next);
  guideNext_->setText(next ? "Next: " + QString::fromStdString(next->title) : QString("All done"));
}

void MainWindow::doGuideStep(const QString& name) {
  if (auto* action = findChild<QAction*>(name); action && action->isEnabled()) action->trigger();
}

}  // namespace lio_sam_offline
