#include "trajectory_panel.hpp"

#include <QAbstractTableModel>
#include <QCheckBox>
#include <QComboBox>
#include <QEvent>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QInputDialog>
#include <QLabel>
#include <QListWidget>
#include <QMenu>
#include <QPushButton>
#include <QScrollBar>
#include <QSignalBlocker>
#include <QTabWidget>
#include <QTableView>
#include <QVBoxLayout>
#include <cmath>
#include <limits>

#include "coordinates.hpp"
#include "track_graph.hpp"

namespace lio_sam_offline {
namespace {
constexpr double kDegrees = 180 / M_PI;
const double kNone = std::numeric_limits<double>::quiet_NaN();

// Reads what was typed over `before`. A comma may separate decimals or thousands: the closer number is meant.
std::optional<double> numberNear(const QString& text, double before) {
  std::optional<double> out;
  for (const QString& separator : {QString("."), QString()}) {
    bool ok = false;
    const double v = QString(text).replace(',', separator).toDouble(&ok);
    if (ok && std::isfinite(v) && (!out || std::abs(v - before) < std::abs(*out - before))) out = v;
  }
  return out;
}
}  // namespace

// Reads the panel's map directly: paths can have tens of thousands of positions.
class PositionTable : public QAbstractTableModel {
 public:
  enum Column { Number, Time, East, North, Height, Roll, Pitch, Yaw, SigmaFlat, SigmaUp, OffFlat, OffUp, kColumns };
  using QAbstractTableModel::QAbstractTableModel;

  void show(const Map* map, const std::optional<Comparison>* comparison) {
    beginResetModel();
    map_ = map;
    unit_ = unitOf(map->units, map->epsg);
    off_.assign(map->trajectory.size(), nullptr);
    if (*comparison)
      for (const auto& d : (*comparison)->at) off_[d.keyframe] = &d;
    endResetModel();
  }
  void setEditable(bool on) { editable_ = on; }

  int rowCount(const QModelIndex& parent = {}) const override {
    return map_ && !parent.isValid() ? int(map_->trajectory.size()) : 0;
  }
  int columnCount(const QModelIndex& parent = {}) const override { return parent.isValid() ? 0 : kColumns; }
  QVariant headerData(int section, Qt::Orientation orientation, int role) const override {
    if (orientation != Qt::Horizontal || !map_) return {};
    const bool grid = map_->origin.has_value();
    const QString u = QString(" (%1)").arg(unit_.label);
    const QString names[] = {"#",
                             "Time (s)",
                             (grid ? "Easting" : "x") + u,
                             (grid ? "Northing" : "y") + u,
                             (grid ? "Height" : "z") + u,
                             "Roll (°)",
                             "Pitch (°)",
                             "Yaw (°)",
                             "± horizontal" + u,
                             "± height" + u,
                             "Off, horizontal" + u,
                             "Off, height" + u};
    if (role == Qt::DisplayRole) return names[section];
    if (role == Qt::ToolTipRole && section >= East && section <= Height)
      return "Double-click to type another value. The path nearby follows, over the Blend distance of Edit path.";
    if (role == Qt::ToolTipRole && (section == SigmaFlat || section == SigmaUp))
      return "Estimated accuracy, one standard deviation. Known after Adjust or Correct path.";
    if (role == Qt::ToolTipRole && section >= OffFlat) return "Distance from the reference";
    if (role == Qt::ToolTipRole && section == Yaw) return "Counter-clockwise from the x axis or grid east";
    return {};
  }
  QVariant data(const QModelIndex& index, int role) const override {
    if (role == Qt::TextAlignmentRole) return int(Qt::AlignRight | Qt::AlignVCenter);
    if (!map_ || (role != Qt::DisplayRole && role != Qt::EditRole)) return {};
    const auto k = std::size_t(index.row());
    const auto& p = map_->trajectory[k];
    const Eigen::Vector3d at = (p.position + map_->origin.value_or(Eigen::Vector3d::Zero())) / unit_.meters;
    const auto number = [](double v, int decimals) { return QString::number(v, 'f', decimals); };
    const bool known = map_->accuracy.size() == map_->trajectory.size();
    switch (index.column()) {
      case Number: return int(k);
      case Time: return number(p.time, 3);
      case East:
      case North:
      case Height: return number(at[index.column() - East], 3);
      case Roll:
      case Pitch:
      case Yaw: return number(p.rollPitchYaw[index.column() - Roll] * kDegrees, 3);
      case SigmaFlat: return known ? number(map_->accuracy[k].position.head<2>().norm() / unit_.meters, 3) : QVariant();
      case SigmaUp:
        return known && map_->accuracy[k].position.z() > 0 ? number(map_->accuracy[k].position.z() / unit_.meters, 3)
                                                           : QVariant();
      case OffFlat: return off_[k] ? number(off_[k]->horizontal() / unit_.meters, 3) : QVariant();
      case OffUp: return off_[k] ? number(off_[k]->offset.z() / unit_.meters, 3) : QVariant();
    }
    return {};
  }
  Qt::ItemFlags flags(const QModelIndex& index) const override {
    const auto f = QAbstractTableModel::flags(index);
    return editable_ && index.column() >= East && index.column() <= Height ? f | Qt::ItemIsEditable : f;
  }
  bool setData(const QModelIndex& index, const QVariant& value, int role) override {
    if (role != Qt::EditRole || !(flags(index) & Qt::ItemIsEditable) || !typed) return false;
    const QString before = data(index, Qt::EditRole).toString();
    if (value.toString() == before) return false;
    const auto number = numberNear(value.toString().trimmed(), before.toDouble());
    if (!number) return false;
    const double v = *number;
    Eigen::Vector3d place = map_->trajectory[std::size_t(index.row())].position + map_->origin.value_or(Eigen::Vector3d::Zero());
    place[index.column() - East] = v * unit_.meters;
    typed(index.row(), place);
    return true;
  }
  std::function<void(int, const Eigen::Vector3d&)> typed;

 private:
  const Map* map_ = nullptr;
  LengthUnit unit_{1, "m", "meters"};
  std::vector<const Difference*> off_;
  bool editable_ = false;
};

TrajectoryPanel::TrajectoryPanel(QWidget* parent) : QWidget(parent) {
  auto* column = new QVBoxLayout(this);
  column->setContentsMargins(6, 4, 6, 4);
  auto* row = new QHBoxLayout;
  const auto button = [&](const char* name, const QString& text, const QString& tip, void (TrajectoryPanel::*signal)()) {
    auto* b = new QPushButton(text);
    b->setObjectName(name);
    b->setToolTip(tip);
    connect(b, &QPushButton::clicked, this, signal);
    row->addWidget(b);
    return b;
  };
  what_ = new QComboBox;
  what_->setObjectName("graphOf");
  what_->addItems({"Height", "Speed", "Heading", "Roll and pitch", "Estimated accuracy", "Off the reference",
                   "Off: along and across", "Off: heading"});
  against_ = new QComboBox;
  against_->setObjectName("graphAgainst");
  against_->addItems({"by distance", "by time"});
  summary_ = new QLabel;
  summary_->setObjectName("referenceInfo");
  summary_->setTextInteractionFlags(Qt::TextSelectableByMouse);
  summary_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);  // a long text must not widen the window
  row->addWidget(summary_, 1);
  import_ = button("importReference", "Import reference…",
                   "A trajectory to compare the path with, such as post-processed GNSS/INS: SBET, RTKLIB .pos, NMEA, CSV, TUM",
                   &TrajectoryPanel::importRequested);
  gps_ =
      button("useGps", "Use the bag's GPS", "Compare the path with the GPS of the imported bag", &TrajectoryPanel::gpsRequested);
  clear_ = button("clearReference", "Remove", "Forget the reference", &TrajectoryPanel::clearRequested);
  correct_ = button("correctPath", "Correct path…", "Bend the path to the reference, as far as its accuracy asks for",
                    &TrajectoryPanel::correctRequested);
  export_ =
      button("exportPath", "Export…", "Save the path as CSV, SBET, DXF, KML, GeoJSON or TUM", &TrajectoryPanel::exportRequested);
  column->addLayout(row);

  tabs_ = new QTabWidget;
  tabs_->setObjectName("trajectoryTabs");
  graph_ = new TrackGraph;
  graph_->setObjectName("trackGraph");
  tabs_->addTab(graph_, "Graph");
  // Beside the tabs, where there is room: in the row above, they made the window too wide for small screens.
  auto* choice = new QWidget;
  auto* choices = new QHBoxLayout(choice);
  choices->setContentsMargins(0, 0, 0, 2);
  showGrips_ = new QCheckBox("Grips");
  showGrips_->setObjectName("showGrips");
  showGrips_->setChecked(true);
  showGrips_->setToolTip(
      "Squares on the height of the path. Drag one up or down to correct the height there; the grips beside it stay. "
      "With Shift: ten times finer. Double-click: type the height. Right-click: add or remove a grip.");
  choices->addWidget(showGrips_);
  choices->addWidget(what_);
  choices->addWidget(against_);
  tabs_->setCornerWidget(choice);
  positions_ = new PositionTable(this);
  table_ = new QTableView;
  table_->setObjectName("positions");
  table_->setModel(positions_);
  table_->verticalHeader()->hide();
  table_->verticalHeader()->setDefaultSectionSize(table_->fontMetrics().height() + 6);
  table_->setSelectionBehavior(QAbstractItemView::SelectRows);
  table_->setSelectionMode(QAbstractItemView::ContiguousSelection);
  tabs_->addTab(table_, "Positions");
  findings_ = new QListWidget;
  findings_->setObjectName("findings");
  tabs_->addTab(findings_, "Checks");
  column->addWidget(tabs_, 1);

  for (auto* box : {what_, against_}) connect(box, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this] { draw(); });
  connect(showGrips_, &QCheckBox::toggled, this, [this] { draw(); });
  connect(graph_, &TrackGraph::gripDragged, this, [this](int k, double change, const QString& mark, bool done) {
    dragGrip(std::size_t(k), change * unitOf(map_.units, map_.epsg).meters, mark, done);
  });
  connect(graph_, &TrackGraph::gripOpened, this, [this](int k) { typeHeight(std::size_t(k)); });
  connect(graph_, &TrackGraph::menuRequested, this,
          [this](int k, bool on, const QPoint& at) { openMenu(std::size_t(k), on, at); });
  connect(graph_, &TrackGraph::hovered, this, &TrajectoryPanel::hovered);
  connect(graph_, &TrackGraph::clicked, this, &TrajectoryPanel::picked);
  connect(graph_, &TrackGraph::dragged, this, &TrajectoryPanel::stretchChosen);
  connect(table_, &QTableView::clicked, this, [this](const QModelIndex& i) {
    if (table_->selectionModel()->selectedRows().size() <= 1) emit picked(i.row());
  });
  table_->viewport()->installEventFilter(this);
  // Later: the edit replaces the table that is calling.
  positions_->typed = [this](int k, const Eigen::Vector3d& at) {
    QMetaObject::invokeMethod(this, [this, k, at] { emit placeTyped(k, at); }, Qt::QueuedConnection);
  };
  connect(findings_, &QListWidget::itemClicked, this, [this](QListWidgetItem* item) {
    const int i = findings_->row(item);
    if (i >= int(places_.size()) || places_[std::size_t(i)].first < 0) return;
    const auto [first, last] = places_[std::size_t(i)];
    emit stretchChosen(first, last);
    emit picked((first + last) / 2);
  });
}

bool TrajectoryPanel::eventFilter(QObject* object, QEvent* event) {
  // Several rows are chosen by dragging or with Shift; the table's clicked() does not tell of the first.
  if (object == table_->viewport() && event->type() == QEvent::MouseButtonRelease) {
    const auto rows = table_->selectionModel()->selectedRows();
    if (rows.size() > 1) {
      int low = rows[0].row(), high = low;
      for (const auto& r : rows) low = std::min(low, r.row()), high = std::max(high, r.row());
      QMetaObject::invokeMethod(this, [this, low, high] { emit stretchChosen(low, high); }, Qt::QueuedConnection);
    }
  }
  return QWidget::eventFilter(object, event);
}

void TrajectoryPanel::setGraph(Graph graph) { what_->setCurrentIndex(int(graph)); }

void TrajectoryPanel::show(const Map& map, const Comparison* comparison, const Reference* reference, const QString& name,
                           const QString& why) {
  if (map.trajectory.size() != map_.trajectory.size() ||
      (!map.trajectory.empty() && map.trajectory[0].time != map_.trajectory[0].time))
    ownGrips_ = false;  // another path
  map_ = Map();
  map_.trajectory = map.trajectory, map_.origin = map.origin, map_.epsg = map.epsg, map_.units = map.units;
  map_.accuracy = map.accuracy, map_.scans = map.scans;
  comparison_.reset();
  if (comparison) comparison_ = *comparison;
  distance_.assign(map_.trajectory.size(), 0);
  for (std::size_t k = 1; k < distance_.size(); ++k)
    distance_[k] = distance_[k - 1] + (map_.trajectory[k].position - map_.trajectory[k - 1].position).norm();
  referenceHeight_.clear(), referenceHeading_.clear();
  if (reference && reference->placed && comparison) {
    referenceHeight_.assign(distance_.size(), kNone);
    if (reference->attitude) referenceHeading_.assign(distance_.size(), kNone);
    for (const auto& d : comparison->at) {
      referenceHeight_[d.keyframe] = map_.trajectory[d.keyframe].position.z() - d.offset.z();
      if (reference->attitude) referenceHeading_[d.keyframe] = map_.trajectory[d.keyframe].rollPitchYaw.z() - d.heading;
    }
  }
  positions_->show(&map_, &comparison_);
  for (int c = 0; c < positions_->columnCount(); ++c)
    table_->setColumnWidth(c, std::max(table_->horizontalHeader()->sectionSizeHint(c), c == PositionTable::Time ? 120 : 90));

  const LengthUnit u = unitOf(map_.units, map_.epsg);
  const auto length = [&](double meters) { return QString::number(meters / u.meters, 'f', 3); };
  if (name.isEmpty())
    summary_->setText("No reference");
  else if (!comparison)
    summary_->setText(name + ": " + why);
  else
    summary_->setText(QString("%1: %2horizontal %3 %6, height %4 %6 (RMSE)%5")
                          .arg(name, comparison->fitted ? "shape only, " : "")
                          .arg(length(comparison->horizontal.rmse), length(comparison->height.rmse))
                          .arg(comparison->at.size() < map_.trajectory.size()
                                   ? QString(", at %1 of %2 positions").arg(comparison->at.size()).arg(map_.trajectory.size())
                                   : "")
                          .arg(u.label));
  summary_->setToolTip(summary_->text() +  // it may be cut off
                       (comparison && comparison->fitted
                            ? "\nThe path was moved onto the reference before comparing, as it is not in the same place."
                            : ""));

  findings_->clear();
  places_.clear();
  const auto add = [&](std::size_t first, std::size_t last, const QString& text) {
    findings_->addItem(
        (first == last ? QString("Position %1: ").arg(first) : QString("Positions %1 to %2: ").arg(first).arg(last)) + text);
    places_.emplace_back(int(first), int(last));
  };
  for (const auto& f : checkPath(map_)) {
    add(f.first, f.last, QString::fromStdString(f.text));
  }
  if (comparison) {  // stretches that stand out
    const double limit = std::max(3 * comparison->horizontal.median, 0.05);
    const auto& at = comparison->at;
    for (std::size_t i = 0; i < at.size(); ++i) {
      if (at[i].horizontal() <= limit) continue;
      const std::size_t first = i;
      double worst = 0;
      for (; i < at.size() && at[i].horizontal() > limit; ++i) worst = std::max(worst, at[i].horizontal());
      add(at[first].keyframe, at[i - 1].keyframe,
          QString("%1 %2 from the reference, where %3 %2 is typical.")
              .arg(length(worst), u.label, length(comparison->horizontal.median)));
    }
  }
  tabs_->setTabText(2, places_.empty() ? "Checks" : QString("Checks (%1)").arg(places_.size()));
  if (places_.empty())
    findings_->addItem(map_.trajectory.empty() ? "" : "Nothing stands out: no jumps, holes or uncertain stretches.");
  draw();
}

void TrajectoryPanel::setProfile(Profile profile) {
  profile_ = std::move(profile);
  draw();
}

void TrajectoryPanel::addGrip(std::size_t position) {
  if (position >= map_.trajectory.size() || std::count(grips_.begin(), grips_.end(), position)) return;
  grips_.insert(std::lower_bound(grips_.begin(), grips_.end(), position), position);
  ownGrips_ = true;
  draw();
}
void TrajectoryPanel::removeGrip(std::size_t position) {
  if (grips_.size() < 2) return;
  grips_.erase(std::remove(grips_.begin(), grips_.end(), position), grips_.end());
  ownGrips_ = true;
  draw();
}
void TrajectoryPanel::resetGrips() {
  ownGrips_ = false;
  draw();
}

std::vector<double> TrajectoryPanel::heights() const {
  const double meters = unitOf(map_.units, map_.epsg).meters, origin = map_.origin ? map_.origin->z() : 0;
  std::vector<double> out;
  for (const auto& p : map_.trajectory) out.push_back((p.position.z() + origin) / meters);
  return out;
}

void TrajectoryPanel::dragGrip(std::size_t position, double meters, const QString& setTo, bool done) {
  const auto rise = riseOf(map_.trajectory, grips_, position, meters);
  auto line = heights();
  for (std::size_t k = 0; k < line.size(); ++k) line[k] += rise[k] / unitOf(map_.units, map_.epsg).meters;
  graph_->setPreview(std::move(line));  // stays until the map has followed
  emit profileDragged(rise, setTo, done);
}

void TrajectoryPanel::setGripHeight(std::size_t position, double height) {
  if (!std::count(grips_.begin(), grips_.end(), position)) return;
  const double now = map_.trajectory.at(position).position.z() + (map_.origin ? map_.origin->z() : 0);
  // The same height as a control point, as far as it can be typed, is that of the control point.
  QString setTo;
  for (const auto& c : profile_.control)
    if (c.control && c.keyframe == position && std::abs(c.height + (map_.origin ? map_.origin->z() : 0) - height) < 0.00051)
      setTo = QString::fromStdString(c.name);
  dragGrip(position, height - now, setTo, true);
}

void TrajectoryPanel::typeHeight(std::size_t position) {
  const LengthUnit u = unitOf(map_.units, map_.epsg);
  const double now = heights().at(position);
  QString label = QString("Height of the path at position %1, in %2:").arg(position).arg(u.label);
  for (const auto& c : profile_.control)
    if (c.keyframe == position)
      label += QString("\n%1 asks for %2%3")
                   .arg(QString::fromStdString(c.name))
                   .arg((c.height + (map_.origin ? map_.origin->z() : 0)) / u.meters, 0, 'f', 3)
                   .arg(c.control ? "" : " (check only: setting the path to it spoils the check)");
  bool ok = false;
  const double typed = QInputDialog::getDouble(this, "Height", label, now, -1e6, 1e6, 3, &ok);
  if (ok && std::abs(typed - now) > 0.00051) setGripHeight(position, typed * u.meters);
}

void TrajectoryPanel::openMenu(std::size_t position, bool onGrip, const QPoint& at) {
  auto* menu = new QMenu(this);
  menu->setObjectName("gripMenu");
  menu->setAttribute(Qt::WA_DeleteOnClose);
  if (onGrip) {
    menu->addAction("Type the height…", this, [this, position] { typeHeight(position); });
    menu->addAction("Remove this grip", this, [this, position] { removeGrip(position); })->setEnabled(grips_.size() > 1);
  } else {
    menu->addAction("Add a grip here", this, [this, position] { addGrip(position); });
  }
  menu->addAction("Usual grips again", this, &TrajectoryPanel::resetGrips)->setEnabled(ownGrips_);
  menu->popup(at);
}

void TrajectoryPanel::draw() {
  const auto& path = map_.trajectory;
  const LengthUnit u = unitOf(map_.units, map_.epsg);
  const double height = map_.origin ? map_.origin->z() : 0;
  std::vector<double> along(path.size());
  const bool byTime = against_->currentIndex() == 1;
  for (std::size_t k = 0; k < path.size(); ++k) {
    along[k] = byTime ? path[k].time - path[0].time : distance_[k] / u.meters;
    if (k > 0) along[k] = std::max(along[k], along[k - 1]);
  }
  const auto each = [&](auto value) {
    std::vector<double> v(path.size());
    for (std::size_t k = 0; k < v.size(); ++k) v[k] = value(k);
    return v;
  };
  const auto off = [&](auto value) {
    std::vector<double> v(path.size(), kNone);
    if (comparison_)
      for (const auto& d : comparison_->at) v[d.keyframe] = value(d);
    return v;
  };
  const auto unwrapped = [](std::vector<double> v) {  // without a step from 180 to -180
    double last = kNone;
    for (auto& x : v) {
      if (!std::isfinite(x)) continue;
      if (std::isfinite(last)) x = last + std::remainder(x - last, 360);
      last = x;
    }
    return v;
  };
  std::vector<TrackGraph::Series> series;
  QString unit = u.label,
          nothing = path.empty() ? "Open a map to see its trajectory." : "Import a reference to see how far the path is from it.";
  int decimals = 3;
  const auto graph = Graph(what_->currentIndex());
  showGrips_->setVisible(graph == Graph::Height);
  graph_->setToolTip(QString("Click: go there. Drag: select a stretch. Wheel: zoom. Double-click: show all.") +
                     (graph == Graph::Height && showGrips_->isChecked()
                          ? "\nDrag a square: correct the height. With Shift: finer. Double-click it: type the height. "
                            "Right-click: add or remove one.\nGreen: where the path meets a surveyed height. Hollow: check only."
                          : ""));
  switch (graph) {
    case Graph::Height:
      series.push_back({profile_.name, heights()});
      if (!referenceHeight_.empty())
        series.push_back({"Reference", each([&](std::size_t k) { return (referenceHeight_[k] + height) / u.meters; })});
      if (!path.empty() && profile_.before.size() == path.size())
        series.push_back(
            {profile_.nameBefore, each([&](std::size_t k) { return (profile_.before[k] + height) / u.meters; }), true});
      break;
    case Graph::Speed:
      series.push_back({"Speed", each([&](std::size_t k) {
                          const std::size_t a = k > 0 ? k - 1 : k, b = std::min(k + 1, path.size() - 1);
                          const double t = path[b].time - path[a].time;
                          return t > 0 ? (distance_[b] - distance_[a]) / t / u.meters : kNone;
                        })});
      unit += "/s", decimals = 2;
      break;
    case Graph::Heading: {
      series.push_back({"Path", unwrapped(each([&](std::size_t k) { return path[k].rollPitchYaw.z() * kDegrees; }))});
      if (!referenceHeading_.empty()) {
        auto v = each([&](std::size_t k) { return referenceHeading_[k] * kDegrees; });
        for (std::size_t k = 0; k < v.size(); ++k)  // on the same turn as the path
          if (std::isfinite(v[k])) v[k] = series[0].values[k] + std::remainder(v[k] - series[0].values[k], 360);
        series.push_back({"Reference", std::move(v)});
      }
      unit = "°, counter-clockwise from " + QString(map_.origin ? "grid east" : "x"), decimals = 2;
      break;
    }
    case Graph::Tilt:
      series.push_back({"Roll", each([&](std::size_t k) { return path[k].rollPitchYaw.x() * kDegrees; })});
      series.push_back({"Pitch", each([&](std::size_t k) { return path[k].rollPitchYaw.y() * kDegrees; })});
      unit = "°", decimals = 2;
      break;
    case Graph::Accuracy:
      if (map_.accuracy.size() == path.size())
        for (int i = 0; i < 3; ++i) {
          const char* names[] = {"± east", "± north", "± height"};
          if (i == 2 && std::none_of(path.begin(), path.end(), [&](const auto& p) {
                return map_.accuracy[std::size_t(&p - path.data())].position.z() > 0;
              }))
            break;  // nothing measured it
          series.push_back({names[i], each([&](std::size_t k) { return map_.accuracy[k].position[i] / u.meters; })});
        }
      if (!path.empty()) nothing = "The accuracy is known after Adjust with surveyed points, or Correct path with a reference.";
      break;
    case Graph::Difference:
      for (int i = 0; i < 3; ++i) {
        const char* names[] = {"East", "North", "Height"};
        series.push_back({names[i], off([&](const Difference& d) { return d.offset[i] / u.meters; })});
      }
      break;
    case Graph::Along:
      series.push_back({"Ahead", off([&](const Difference& d) { return d.along / u.meters; })});
      series.push_back({"To the left", off([&](const Difference& d) { return d.across / u.meters; })});
      break;
    case Graph::HeadingDifference:
      series.push_back({"Heading", off([&](const Difference& d) { return d.heading * kDegrees; })});
      unit = "°";
      if (comparison_) nothing = "The reference has no heading.";
      break;
  }
  graph_->setData(std::move(along), byTime ? QString("s from the start") : u.label + QString(" along the path"),
                  std::move(series), unit, decimals, nothing);
  if (!ownGrips_) {
    std::vector<std::size_t> control;
    for (const auto& c : profile_.control) control.push_back(c.keyframe);
    grips_ = usualGrips(path, control);
  }
  if (graph != Graph::Height) return;
  std::vector<TrackGraph::Mark> marks;
  for (const auto& c : profile_.control)
    marks.push_back({int(c.keyframe), (c.height + height) / u.meters, QString::fromStdString(c.name), c.control});
  graph_->setGrips(showGrips_->isChecked() ? std::vector<int>(grips_.begin(), grips_.end()) : std::vector<int>{},
                   std::move(marks));
}

void TrajectoryPanel::setSelection(const std::optional<Stretch>& stretch) {
  graph_->setSelection(stretch ? std::optional(std::pair(int(stretch->a), int(stretch->b))) : std::nullopt);
}
void TrajectoryPanel::setMarker(std::optional<std::size_t> position) {
  graph_->setMarker(position ? std::optional(int(*position)) : std::nullopt);
  if (!position || int(*position) >= positions_->rowCount()) return;
  const QSignalBlocker quiet(table_);
  if (tabs_->currentWidget() != table_) table_->selectRow(int(*position));
  const int across = table_->horizontalScrollBar()->value();
  table_->scrollTo(positions_->index(int(*position), 0));
  table_->horizontalScrollBar()->setValue(across);
}

void TrajectoryPanel::setState(bool idle, bool editable, bool hasGps, bool hasReference, bool mayCorrect) {
  const bool path = !map_.trajectory.empty();
  import_->setEnabled(idle && path);
  gps_->setEnabled(idle && path && hasGps);
  clear_->setVisible(hasReference);
  clear_->setEnabled(idle);
  correct_->setEnabled(idle && editable && mayCorrect);
  export_->setEnabled(idle && path);
  positions_->setEditable(idle && editable);
  graph_->setMovable(idle && editable);
  showGrips_->setEnabled(editable);
  if (idle && !graph_->isHeld()) graph_->setPreview({});
}

}  // namespace lio_sam_offline
