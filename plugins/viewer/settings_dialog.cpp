#include "settings_dialog.hpp"

#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QInputDialog>
#include <QLabel>
#include <QLineEdit>
#include <QLocale>
#include <QMessageBox>
#include <QPushButton>
#include <QSpinBox>
#include <QTabWidget>
#include <QVBoxLayout>
#include <climits>
#include <cmath>
#include <stdexcept>
#include <type_traits>

#include "angles_window.hpp"
#include "imu_view.hpp"
#include "imu_visual_dialog.hpp"
#include "my_sensors.hpp"
#include "sensors.hpp"

namespace lio_sam_offline {
namespace {

// Text rather than a spin box: these run from 0.00001 to 1000, and rounding one would change the map.
template <class T>
QString exact(T value) {
  return QLocale::c().toString(double(value), 'g', std::is_same_v<T, float> ? 7 : 15).remove(',');
}

double number(const QString& text, const QString& key) {
  bool ok = false;
  const double value = QLocale::c().toDouble(text.trimmed(), &ok);
  if (!ok || !std::isfinite(value)) throw std::runtime_error((key + ": not a number").toStdString());
  return value;
}

// A value in the unit shown. Seven digits: as many as the float settings hold.
QString converted(double meters, double factor) { return QLocale::c().toString(meters / factor, 'g', 7).remove(','); }

// "{0.4}" in a tip is a length in meters, written in the unit shown.
QString lengthsIn(QString text, const LengthUnit& unit) {
  for (int from = text.indexOf('{'); from >= 0; from = text.indexOf('{')) {
    const int to = text.indexOf('}', from);
    const QString meters = text.mid(from + 1, to - from - 1);
    const QString shown = unit.meters == 1 ? meters : QString::number(meters.toDouble() / unit.meters, 'f', 2);
    text.replace(from, to - from + 1, shown);
  }
  return text;
}

}  // namespace

SettingsDialog::SettingsDialog(const Config& current, const Config& imported, QWidget* parent, const Misclosure& measured,
                               const LengthUnit& unit, const QString& gap)
    : QDialog(parent), base_(current), presets_(tuningPresets(imported)) {
  const auto factorOf = [this, unit](const char* key, const QString& label) {
    const int power = label.endsWith("(m²)") ? 2 : label.endsWith("(m)") ? 1 : 0;
    const double factor = std::pow(unit.meters, power);
    if (factor != 1) factor_[key] = factor;
    return factor;
  };
  setWindowTitle("SLAM settings");
  auto* column = new QVBoxLayout(this);
  auto* top = new QHBoxLayout;
  column->addLayout(top);
  preset_ = new QComboBox;
  preset_->setObjectName("preset");
  preset_->setToolTip(
      "Fills in values that go together: spacings, keyframes, search distances and the farthest point.\nIt does not change the "
      "lidar's model, the IMU or anything else.");
  preset_->addItem("Your own values");
  for (const auto& p : presets_) {
    preset_->addItem(QString::fromStdString(p.label));
    preset_->setItemData(preset_->count() - 1, QString::fromStdString(p.about), Qt::ToolTipRole);
  }
  auto* about = new QLabel;
  about->setObjectName("aboutPreset");
  about->setWordWrap(true);
  top->addWidget(new QLabel("Preset"));
  top->addWidget(preset_);
  top->addWidget(about, 1);
  connect(preset_, QOverload<int>::of(&QComboBox::activated), this, &SettingsDialog::usePreset);
  auto* tabs = new QTabWidget;
  column->addWidget(tabs);

  QFormLayout* form = nullptr;
  QHBoxLayout* row = nullptr;  // of the page: the form, and room beside it
  const auto page = [&](const QString& title) {
    auto* w = new QWidget;
    row = new QHBoxLayout(w);
    form = new QFormLayout;
    row->addLayout(form, 1);
    tabs->addTab(w, title);
  };
  const auto add = [&](QWidget* field, const char* key, const QString& label, const QString& tip) {
    field->setObjectName(key);
    field->setToolTip(lengthsIn(tip, unit) + "\nIn the settings file: " + key);
    QString named = label;
    if (unit.meters != 1) named.replace("(m²)", "(ft²)").replace("(m)", QString("(%1)").arg(unit.label));
    form->addRow(named, field);
  };
  const auto text = [&](std::string Config::*at, const char* key, const QString& label, const QString& tip) {
    auto* f = new QLineEdit;
    add(f, key, label, tip);
    fill_.push_back([=](const Config& c) { f->setText(QString::fromStdString(c.*at)); });
    read_.push_back([=](Config& c) { c.*at = f->text().trimmed().toStdString(); });
    connect(f, &QLineEdit::textChanged, this, &SettingsDialog::check);
  };
  const auto whole = [&](int Config::*at, const char* key, const QString& label, const QString& tip) {
    auto* f = new QSpinBox;
    f->setRange(0, INT_MAX);
    add(f, key, label, tip);
    fill_.push_back([=](const Config& c) { f->setValue(c.*at); });
    read_.push_back([=](Config& c) { c.*at = f->value(); });
    connect(f, QOverload<int>::of(&QSpinBox::valueChanged), this, &SettingsDialog::check);
  };
  const auto real = [&](auto Config::*at, const char* key, const QString& label, const QString& tip) {
    auto* f = new QLineEdit;
    add(f, key, label, tip);
    const double factor = factorOf(key, label);
    const auto shown = [=](const Config& c) { return factor == 1 ? exact(c.*at) : converted(double(c.*at), factor); };
    fill_.push_back([=](const Config& c) { f->setText(shown(c)); });
    read_.push_back([=](Config& c) {
      // Untouched text gives back exactly the value it was made from.
      if (f->text() != shown(c)) c.*at = static_cast<std::decay_t<decltype(c.*at)>>(number(f->text(), key) * factor);
    });
    connect(f, &QLineEdit::textChanged, this, &SettingsDialog::check);
  };
  const auto yes = [&](bool Config::*at, const char* key, const QString& label, const QString& tip) {
    auto* f = new QCheckBox;
    add(f, key, label, tip);
    fill_.push_back([=](const Config& c) { f->setChecked(c.*at); });
    read_.push_back([=](Config& c) { c.*at = f->isChecked(); });
    connect(f, &QCheckBox::toggled, this, &SettingsDialog::check);
  };
  const auto matrix = [&](auto Config::*at, const char* key, const QString& label, const QString& tip) {
    auto* f = new QLineEdit;
    add(f, key, label, tip);
    const double factor = factorOf(key, label);
    const auto shown = [=](const Config& c) {
      QStringList cells;
      const auto& m = c.*at;
      for (int i = 0; i < m.size(); ++i) {
        const double value = double(m(i / m.cols(), i % m.cols()));
        cells << (factor == 1 ? exact(value) : converted(value, factor));
      }
      return cells.join(", ");
    };
    fill_.push_back([=](const Config& c) { f->setText(shown(c)), f->setCursorPosition(0); });
    read_.push_back([=](Config& c) {
      if (f->text() == shown(c)) return;
      auto& m = c.*at;
      const QStringList cells = f->text().split(',');
      if (cells.size() != m.size())
        throw std::runtime_error(std::string(key) + ": needs " + std::to_string(m.size()) + " numbers separated by commas");
      for (int i = 0; i < m.size(); ++i) m(i / m.cols(), i % m.cols()) = number(cells[i], key) * factor;
    });
    connect(f, &QLineEdit::textChanged, this, &SettingsDialog::check);
  };
#define AT(name) &Config::name, #name

  page("Mapping");
  real(AT(surroundingkeyframeAddingDistThreshold), "New keyframe every (m)",
       "Smaller gives a denser map, but takes longer and makes larger files. {1} suits most surveys.");
  real(AT(surroundingkeyframeAddingAngleThreshold), "… or after turning (rad)",
       "A new keyframe is also added after this much turning.");
  real(AT(odometrySurfLeafSize), "Scan surface spacing (m)",
       "Surface points in each scan are thinned to this. Try {0.4} outdoors, {0.2} indoors.");
  real(AT(mappingCornerLeafSize), "Edge spacing (m)",
       "Edge points are thinned to this for matching. Try {0.2} outdoors, {0.1} indoors.");
  real(AT(mappingSurfLeafSize), "Surface spacing (m)",
       "Surface points are thinned to this for matching. Try {0.4} outdoors, {0.2} indoors.");
  real(AT(surroundingKeyframeSearchRadius), "Match against map within (m)",
       "Each scan is matched against keyframes within this distance.");
  real(AT(surroundingKeyframeDensity), "Spacing of those keyframes (m)",
       "Nearby keyframes are thinned to this. Larger is faster.");
  real(AT(mappingProcessInterval), "Least time between scans (s)",
       "0 uses every scan. Larger skips scans, which is faster but less accurate.");
  whole(AT(numberOfCores), "Processor cores", "More is faster. The map is the same for any number.");

  page("Loop closure");
  yes(AT(loopClosureEnableFlag), "Correct drift where the path returns",
      "Recognize places seen before and correct the path between.");
  yes(AT(loopClosureForce), "Force closure: the recording ends where it started",
      "Joins the end of the path to its start even if they do not match by themselves. Only for recordings that really return "
      "to close to the start: otherwise it bends the map wrongly.");
  auto* found = new QLabel;
  found->setObjectName("measuredMisclosure");
  found->setWordWrap(true);
  found->setText(
      measured.how == Misclosure::NotMeasured ? "Not measured yet. Run maps the recording and measures it."
      : measured.how == Misclosure::TooShort
          ? "Not measured: the recording is too short."
          : QString::fromStdString(describe(measured, unit)) +
                (measured.measured() ? "" : " If it ends exactly on the start, spreading uses the distance between them.") +
                (gap.isEmpty() ? "" : " " + gap));
  form->addRow("Misclosure of this map", found);
  yes(AT(misclosureDistribute), "Spread the misclosure along the path",
      "Fills in the misclosure of this map below. The next Run takes that amount out of the end of the path, and out of every "
      "earlier place in proportion to the distance traveled (compass rule).");
  matrix(AT(misclosure), "Misclosure to spread (m)",
         "x, y, z: where the end was mapped minus where it should be. Each Run fills in what it measured, unless spreading is "
         "turned on.");
  auto* use = new QPushButton("Use the misclosure of this map");
  use->setObjectName("useMeasured");
  use->setEnabled(measured.how == Misclosure::NoMatch || measured.measured());
  form->addRow("", use);
  const auto useMeasured = [this, measured, unit] {
    QStringList cells;
    for (const double v : measured.error) cells << QString::number(v / unit.meters, 'f', unit.meters == 1 ? 4 : 5);
    findChild<QLineEdit*>("misclosure")->setText(cells.join(", "));
  };
  connect(use, &QPushButton::clicked, this, useMeasured);
  // Only when the user ticks it: filling in the form must keep the amount in the settings.
  connect(findChild<QCheckBox*>("misclosureDistribute"), &QCheckBox::clicked, this, [this, use, useMeasured](bool on) {
    if (!on) return;
    if (use->isEnabled()) useMeasured();
    findChild<QCheckBox*>("loopClosureForce")->setChecked(false);  // one or the other
  });
  connect(findChild<QCheckBox*>("loopClosureForce"), &QCheckBox::clicked, this, [this](bool on) {
    if (on) findChild<QCheckBox*>("misclosureDistribute")->setChecked(false);
  });
  real(AT(historyKeyframeSearchRadius), "Search within (m)", "How far off the path may have drifted and still be recognized.");
  real(AT(historyKeyframeSearchTimeDiff), "Only places seen before (s)", "Ignore places seen more recently than this.");
  whole(AT(historyKeyframeSearchNum), "Keyframes to compare, each side", "How much of the older map a scan is compared with.");
  real(AT(historyKeyframeFitnessScore), "Largest mismatch (m²)", "Smaller accepts only closer matches.");
  real(AT(loopClosureFrequency), "Searches per second of recording", "How often to look for a known place.");

  page("Lidar");
  auto* make = new QComboBox;
  for (const auto* s : allSensors()) {
    QString name = s->name;
    name[0] = name[0].toUpper();
    make->addItem(name, int(s->type));
  }
  add(make, "sensor", "Make",
      "The make that recorded the bag. For a model's usual settings, import the bag again and choose it.");
  fill_.push_back([=](const Config& c) { make->setCurrentIndex(make->findData(int(c.sensor))); });
  read_.push_back([=](Config& c) { c.sensor = static_cast<SensorType>(make->currentData().toInt()); });
  connect(make, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &SettingsDialog::check);
  text(AT(pointCloudTopic), "Topic", "The recording's lidar topic.");
  whole(AT(N_SCAN), "Rings", "Number of laser rings: 16, 32, 64 or 128. Livox: lines, 4 or 6.");
  whole(AT(Horizon_SCAN), "Points per ring",
        "Velodyne: 1800. Ouster: 512, 1024 or 2048. Livox: the most points per line in one scan.");
  whole(AT(downsampleRate), "Use every n-th ring", "1 uses all of them.");
  real(AT(lidarMinRange), "Nearest point (m)", "Drops points closer than this, such as the vehicle or operator.");
  real(AT(lidarMaxRange), "Farthest point (m)", "Drops points farther than this.");
  matrix(
      AT(selfBox), "Box around the vehicle (m)",
      "Points inside are the vehicle or whoever carries the scanner, and are dropped by Run and Clean map: x from, x to, y from, "
      "y to, z from, z to, as the lidar sees it. All 0 drops none.");
  real(AT(edgeThreshold), "Edge threshold", "Points rougher than this count as edges.");
  real(AT(surfThreshold), "Surface threshold", "Points smoother than this count as surfaces.");
  whole(AT(edgeFeatureMinValidNum), "Fewest edge points", "A scan with fewer is not matched to the map.");
  whole(AT(surfFeatureMinValidNum), "Fewest surface points", "A scan with fewer is not matched to the map.");

  page("IMU");
  text(AT(imuTopic), "Topic", "The recording's IMU topic.");
  yes(AT(imuHasOrientation), "IMU measures orientation",
      "Off for IMUs without a compass, such as those built into Ouster and Livox: roll and pitch then come from gravity "
      "and the gyroscope. Keep the scanner still for the first second.");
  yes(AT(imuAccelerationInG), "Acceleration is in g", "On for the IMUs built into Livox. Others report m/s².");
  real(AT(imuAccNoise), "Accelerometer noise", "From the IMU's data sheet or calibration.");
  real(AT(imuGyrNoise), "Gyroscope noise", "From the IMU's data sheet or calibration.");
  real(AT(imuAccBiasN), "Accelerometer bias drift", "From the IMU's data sheet or calibration.");
  real(AT(imuGyrBiasN), "Gyroscope bias drift", "From the IMU's data sheet or calibration.");
  real(AT(imuGravity), "Gravity (m/s²)", "Local gravity.");
  real(AT(imuRPYWeight), "Trust in IMU roll and pitch", "0 ignores the IMU's own roll and pitch; 1 uses only them.");
  yes(AT(useImuHeadingInitialization), "Start with the IMU's heading", "Needs an IMU with a compass.");
  matrix(AT(extrinsicTrans), "IMU position from lidar (m)", "x, y, z");
  matrix(AT(extrinsicRot), "IMU rotation to lidar", "A 3 by 3 rotation matrix, row by row.");
  matrix(AT(extrinsicRPY), "IMU attitude rotation", "The same for the IMU's own roll, pitch and yaw.");
  for (const char* name : {"extrinsicTrans", "extrinsicRot", "extrinsicRPY"}) findChild<QLineEdit*>(name)->setMinimumWidth(210);
  auto* view = new ImuView;
  view->setUnit(unit);
  row->addSpacing(12);
  auto* viewColumn = new QVBoxLayout;
  viewColumn->addWidget(view, 1);
  auto* example = new QPushButton("LIO-SAM example: IMU turned over under the lidar (x back, z down)");
  example->setObjectName("lioSamExample");
  example->setAutoDefault(false);
  example->setToolTip("Both rotations of LIO-SAM's params.yaml, for its MicroStrain 3DM-GX5-25 mounted under the lidar");
  viewColumn->addWidget(example);
  row->addLayout(viewColumn, 1);
  const std::vector<std::function<void(Config&)>> mounting(read_.end() - 3, read_.end());
  auto* measures = findChild<QCheckBox*>("imuHasOrientation");
  const auto draw = [=] {
    Config c = base_;
    try {
      for (const auto& read : mounting) read(c);
      const Mounting m{c.extrinsicRot, c.extrinsicRPY, c.extrinsicTrans, measures->isChecked()};
      view->setMounting(m);
      if (angles_) angles_->setMounting(m);
    } catch (const std::exception& e) {
      view->setProblem(QString::fromUtf8(e.what()));
      if (angles_) angles_->setProblem(QString::fromUtf8(e.what()));
    }
  };
  connect(measures, &QCheckBox::toggled, view, draw);
  for (const char* name : {"extrinsicTrans", "extrinsicRot", "extrinsicRPY"})
    connect(findChild<QLineEdit*>(name), &QLineEdit::textChanged, view, draw);
  const auto put = [this](const char* name, const Eigen::Matrix3d& value) {
    QStringList cells;
    for (int i = 0; i < 9; ++i) cells << exact(value(i / 3, i % 3));
    findChild<QLineEdit*>(name)->setText(cells.join(", "));
  };
  connect(view, &ImuView::edited, this, [put](const Mounting& m) {
    put("extrinsicRot", m.rot);
    put("extrinsicRPY", m.rpy);
  });
  connect(example, &QPushButton::clicked, this, [put] {
    Eigen::Matrix3d rot, rpy;
    rot << -1, 0, 0, 0, 1, 0, 0, 0, -1;
    rpy << 0, 1, 0, -1, 0, 0, 0, 0, 1;
    put("extrinsicRot", rot);
    put("extrinsicRPY", rpy);
  });
  view->picture()->setToolTip(
      "Drag to look from another side. Double-click to go back. Click for Angles and directions: the lidar's and the "
      "IMU's axes with their roll, pitch and yaw.");
  const auto openVisual = [=] {
    if (recording_.isEmpty()) {
      auto* box = new QMessageBox(QMessageBox::Information, "IMU visual",
                                  "Import a recording first: IMU visual shows what its IMU measured and solves the "
                                  "rotation from it. A short one is enough: stand still for two seconds, then drive off.",
                                  QMessageBox::Ok, this);
      box->setObjectName("imuVisualMessage");
      box->setAttribute(Qt::WA_DeleteOnClose);
      box->open();
      return;
    }
    Config c = base_;
    Mounting page;
    try {
      for (const auto& read : mounting) read(c);
      page = {c.extrinsicRot, c.extrinsicRPY, c.extrinsicTrans, measures->isChecked()};
    } catch (const std::exception&) {  // the arrows can still follow the solved rotation
    }
    ImuTrace trace;
    try {
      QApplication::setOverrideCursor(Qt::WaitCursor);
      trace = readImuTrace(recording_.toStdString(), findChild<QLineEdit*>("imuTopic")->text().trimmed().toStdString(),
                           findChild<QCheckBox*>("imuAccelerationInG")->isChecked(),
                           findChild<QLineEdit*>("imuGravity")->text().toDouble());
      QApplication::restoreOverrideCursor();
    } catch (const std::exception& e) {
      QApplication::restoreOverrideCursor();
      auto* box = new QMessageBox(QMessageBox::Warning, "IMU visual", QString::fromUtf8(e.what()), QMessageBox::Ok, this);
      box->setObjectName("imuVisualMessage");
      box->setAttribute(Qt::WA_DeleteOnClose);
      box->open();
      return;
    }
    auto* visual = new ImuVisualDialog(std::move(trace), page, this);
    visual->setAttribute(Qt::WA_DeleteOnClose);
    connect(visual, &ImuVisualDialog::chosen, this, [put](const Eigen::Matrix3d& rot, const Eigen::Matrix3d& rpy) {
      put("extrinsicRot", rot);
      put("extrinsicRPY", rpy);
    });
    visual->open();
  };
  connect(view, &ImuView::pictureClicked, this, [=] {
    if (!angles_) {
      angles_ = new AnglesWindow(this);
      angles_->setAttribute(Qt::WA_DeleteOnClose);
      connect(angles_, &AnglesWindow::checkAsked, this, openVisual);
    }
    draw();
    angles_->show();
    angles_->raise();
  });

  page("GPS");
  yes(AT(gpsFactors), "Use GPS while mapping",
      "Holds the path to the recording's GPS fixes, which limits drift. It is no more accurate than the GPS.");
  text(AT(gpsFixTopic), "Topic", "The recording's GPS fix topic (NavSatFix).");
  yes(AT(useGpsElevation), "Use GPS heights too", "GPS heights are usually much worse than its positions.");
  real(AT(gpsCovThreshold), "Largest variance accepted (m²)", "Fixes less certain than this are left out.");
  real(AT(gpsSampleDistance), "One fix every (m)", "Distance traveled between the fixes that are used.");
  matrix(AT(gpsAntenna), "Antenna position from lidar (m)", "x, y, z");

  page("Limits");
  real(AT(z_tollerance), "Height limit (m)", "Keeps the path within this of its starting height. {1000} means no limit.");
  real(AT(rotation_tollerance), "Tilt limit (rad)", "Keeps roll and pitch within this. 1000 means no limit.");
#undef AT

  problem_ = new QLabel;
  problem_->setObjectName("problem");
  problem_->setWordWrap(true);
  column->addWidget(problem_);
  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
  auto* restore = buttons->addButton("Restore", QDialogButtonBox::ResetRole);
  restore->setObjectName("restore");
  restore->setToolTip("Go back to the settings the bag was imported with");
  auto* open = buttons->addButton("Load…", QDialogButtonBox::ActionRole);
  auto* save = buttons->addButton("Save as…", QDialogButtonBox::ActionRole);
  save->setObjectName("saveSettings");
  auto* saveSensor = buttons->addButton("Save as sensor model…", QDialogButtonBox::ActionRole);
  saveSensor->setObjectName("saveAsSensor");
  saveSensor->setToolTip(
      "Keep these settings under a name of your own: it is offered with the lidar models when importing, "
      "and --sensor takes it on the command line");
  column->addWidget(buttons);
  connect(buttons, &QDialogButtonBox::accepted, this, &QDialog::accept);
  connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
  connect(restore, &QPushButton::clicked, this, [this, imported] { show(imported); });
  connect(open, &QPushButton::clicked, this, &SettingsDialog::load);
  connect(save, &QPushButton::clicked, this, &SettingsDialog::save);
  connect(saveSensor, &QPushButton::clicked, this, &SettingsDialog::askSaveAsSensor);
  show(current);
}

void SettingsDialog::openPage(const QString& title) {
  auto* tabs = findChild<QTabWidget*>();
  for (int i = 0; i < tabs->count(); ++i)
    if (tabs->tabText(i) == title) tabs->setCurrentIndex(i);
}

Config SettingsDialog::config() const {
  Config c = base_;
  for (const auto& read : read_) read(c);
  checkConfig(c);
  return c;
}

void SettingsDialog::show(const Config& config) {
  base_ = config;
  for (const auto& fill : fill_) fill(config);
  check();
}

QString SettingsDialog::textOf(const std::string& key, double value) const {
  const auto factor = factor_.find(key);
  return factor == factor_.end() ? exact(value) : converted(value, factor->second);
}

// Whether a field holds this value, in meters.
bool SettingsDialog::holds(const QLineEdit& field, const std::string& key, double value) const {
  const auto factor = factor_.find(key);
  if (factor == factor_.end()) return field.text().trimmed() == exact(value);
  return std::abs(field.text().toDouble() * factor->second - value) <= 1e-6 * std::max(1.0, std::abs(value));
}

void SettingsDialog::usePreset(int index) {
  if (index > 0)
    for (const auto& [name, value] : presets_[index - 1].values) {
      auto* field = findChild<QWidget*>(QString::fromStdString(name));
      if (auto* count = qobject_cast<QSpinBox*>(field))
        count->setValue(int(value));
      else
        qobject_cast<QLineEdit*>(field)->setText(textOf(name, value));
    }
  check();
}

void SettingsDialog::check() {
  // Name the preset that the fields agree with, if any.
  int match = 0;
  for (int i = 0; i < int(presets_.size()) && !match; ++i) {
    bool same = true;
    for (const auto& [name, value] : presets_[i].values) {
      auto* field = findChild<QWidget*>(QString::fromStdString(name));
      const auto* count = qobject_cast<QSpinBox*>(field);
      const auto* line = qobject_cast<QLineEdit*>(field);
      same = same && (count ? count->value() == int(value) : line && holds(*line, name, value));
    }
    if (same) match = i + 1;
  }
  preset_->setCurrentIndex(match);
  findChild<QLabel*>("aboutPreset")->setText(match ? QString::fromStdString(presets_[match - 1].about) : QString());

  QString problem;
  try {
    config();
  } catch (const std::exception& e) {
    problem = QString::fromUtf8(e.what());
  }
  problem_->setText(problem);
  findChild<QDialogButtonBox*>()->button(QDialogButtonBox::Ok)->setEnabled(problem.isEmpty());
  if (auto* save = findChild<QPushButton*>("saveSettings")) save->setEnabled(problem.isEmpty());
}

void SettingsDialog::load() {
  const auto path = QFileDialog::getOpenFileName(this, "Load settings", {}, "Settings (*.yaml *.yml)");
  if (path.isEmpty()) return;
  try {
    show(loadConfig(path.toStdString()));
  } catch (const std::exception& e) {
    problem_->setText(QString::fromUtf8(e.what()));
  }
}

void SettingsDialog::save() {
  QFileDialog dialog(this, "Save settings", "params.yaml", "Settings (*.yaml)");
  dialog.setAcceptMode(QFileDialog::AcceptSave);
  dialog.setDefaultSuffix("yaml");
  if (dialog.exec() != QDialog::Accepted) return;
  try {
    saveConfig(config(), dialog.selectedFiles().first().toStdString());
  } catch (const std::exception& e) {
    problem_->setText(QString::fromUtf8(e.what()));
  }
}

QString SettingsDialog::saveAsSensor(const QString& name) {
  try {
    const std::string saved = saveMySensor(config(), name.trimmed().toStdString());
    return "Saved as the sensor model \u201c" + name.trimmed() + "\u201d. Choose it when importing, or give --sensor " +
           QString::fromStdString(saved) + " on the command line.";
  } catch (const std::exception& e) {
    return "Not saved: " + QString::fromUtf8(e.what());
  }
}

void SettingsDialog::askSaveAsSensor() {
  bool ok = false;
  const QString name = QInputDialog::getText(this, "Save as sensor model",
                                             "Name, as it will be listed with the lidar models (for example OS1-64 + "
                                             "3DM-GX5-25):",
                                             QLineEdit::Normal, {}, &ok)
                           .trimmed();
  if (!ok || name.isEmpty()) return;
  try {
    if (mySensorTaken(name.toStdString()) &&
        QMessageBox::question(this, "Save as sensor model", "There is a sensor model of yours by that name. Replace it?") !=
            QMessageBox::Yes)
      return;
  } catch (const std::exception& e) {
    problem_->setText(QString::fromUtf8(e.what()));
    return;
  }
  const QString said = saveAsSensor(name);
  if (said.startsWith("Not saved"))
    problem_->setText(said);
  else
    QMessageBox::information(this, "Save as sensor model", said);
}

}  // namespace lio_sam_offline
