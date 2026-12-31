// Localize in the main window: what it would do is shown first, then applied as one step that Undo takes back.
#include <QCheckBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QLabel>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QStatusBar>
#include <QVBoxLayout>

#include "main_window.hpp"
#include "shift_panel.hpp"

namespace lio_sam_offline {
namespace {

// The surveyed points of the map are the coordinates that they must have.
std::vector<Landmark> targetsOf(const Map& map) {
  std::vector<Landmark> out;
  for (const auto& l : map.landmarks)
    if (l.surveyed) out.push_back(l);
  return out;
}

}  // namespace

void MainWindow::chooseLocalize() {
  if (busy_ || !map_.cloud) return;
  auto* dialog = new QDialog(this);
  dialog->setObjectName("localizeDialog");
  dialog->setWindowTitle("Localize: the very last step");
  dialog->setAttribute(Qt::WA_DeleteOnClose);
  dialog->setModal(true);
  auto* column = new QVBoxLayout(dialog);
  auto* about = new QLabel(
      "Do this after all other adjustments. The whole map is turned about the vertical and shifted so that the placed "
      "landmarks get their surveyed coordinates, without bending or tilting it. H and V in the landmark table say what each "
      "point constrains; check points take no part.");
  about->setWordWrap(true);
  column->addWidget(about);
  auto* scale = new QCheckBox("Also scale horizontally (needs 3 points)");
  scale->setObjectName("localizeScale");
  column->addWidget(scale);
  auto* again = new QCheckBox("This map is already localized. Localize it again, on top of that");
  again->setObjectName("localizeAgain");
  again->setVisible(map_.history.localized.has_value());
  column->addWidget(again);
  auto* report = new QPlainTextEdit;
  report->setObjectName("localizeReport");
  report->setReadOnly(true);
  report->setLineWrapMode(QPlainTextEdit::WidgetWidth);
  QFont fixed("monospace");  // for the columns of the residuals
  fixed.setStyleHint(QFont::TypeWriter);
  report->setFont(fixed);
  report->setMinimumHeight(240);
  column->addWidget(report);
  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Cancel);
  auto* apply = buttons->addButton("Apply", QDialogButtonBox::AcceptRole);
  apply->setObjectName("localizeApply");
  column->addWidget(buttons);

  const auto options = [scale, again] {
    LocalizeOptions o;
    o.scale = scale->isChecked(), o.again = again->isChecked();
    return o;
  };
  const auto show = [this, options, report, apply] {
    try {
      const LocalizePlan plan = planLocalization(map_, targetsOf(map_), options());
      report->setPlainText(QString::fromStdString(describeLocalization(plan, unitOf(plan.units, plan.epsg))));
      apply->setEnabled(true);
    } catch (const std::exception& e) {
      report->setPlainText(QString::fromUtf8(e.what()));
      apply->setEnabled(false);
    }
  };
  connect(scale, &QCheckBox::toggled, dialog, show);
  connect(again, &QCheckBox::toggled, dialog, show);
  connect(buttons, &QDialogButtonBox::rejected, dialog, &QDialog::reject);
  connect(buttons, &QDialogButtonBox::accepted, dialog, [this, dialog, options] {
    const LocalizeOptions chosen = options();
    dialog->accept();
    localizeMap(chosen);
  });
  show();
  dialog->resize(720, 560);  // wide enough for the residuals
  dialog->open();
}

void MainWindow::localizeMap(const LocalizeOptions& options) {
  if (busy_ || !map_.cloud) return;
  using Result = std::pair<LocalizePlan, Map>;
  inBackground<Result>(
      "Localizing …",
      [map = map_, options] {
        LocalizePlan plan = planLocalization(map, targetsOf(map), options);
        Map moved = applyLocalization(map, plan);
        return Result{std::move(plan), std::move(moved)};
      },
      [this](Result r) {
        remember();
        const LocalizePlan& plan = r.first;
        QString details = QString::fromStdString(describeLocalization(plan, {1, "m", "metres"}));  // the trail is in metres
        base_ = map_ = std::move(r.second);
        errors_.clear();
        doubt_.reset();
        unsaved_ = true;
        note("localize", details.replace('\n', "; "));
        showMap(true);
        if (!plan.newFrame)
          afterCorrection(ShiftSince::LastChange);
        else if (shifting_)
          setShift(false);  // lines to where it was, far away, would show nothing
        const LocalizeSolution& s = plan.solution;
        statusBar()->showMessage(QString("Localized: turned %1°%2. Left at the control points, RMS: %3 %4")
                                     .arg(s.turn * 180 / M_PI, 0, 'f', 4)
                                     .arg(s.scaled ? QString(", scale %1 ppm").arg((s.scale - 1) * 1e6, 0, 'f', 1) : QString())
                                     .arg(s.rmsHorizontal / unit().metres, 0, 'f', 3)
                                     .arg(unit().label));
      });
}

}  // namespace lio_sam_offline
