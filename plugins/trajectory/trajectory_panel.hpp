#pragma once
#include <QWidget>
#include <optional>

#include "lio_sam_offline/path_edit.hpp"
#include "track_check.hpp"

class QAbstractTableModel;
class QComboBox;
class QLabel;
class QListWidget;
class QPushButton;
class QTableView;
class QTabWidget;

namespace lio_sam_offline {

class TrackGraph;
class PositionTable;

// The path as graphs, as a table of coordinates and as a list of what to check, next to a reference if there is one.
// Shows what it is given and reports what was asked for.
class TrajectoryPanel : public QWidget {
  Q_OBJECT
 public:
  explicit TrajectoryPanel(QWidget* parent = nullptr);

  enum class Graph { Height, Speed, Heading, Tilt, Accuracy, Difference, Along, HeadingDifference };
  void setGraph(Graph graph);
  // `reference`: its name, or empty. `comparison` may be missing even then, with `why`.
  void show(const Map& map, const Comparison* comparison, const Reference* reference, const QString& name, const QString& why);
  void setSelection(const std::optional<Stretch>& stretch);
  void setMarker(std::optional<std::size_t> position);
  void setState(bool idle, bool editable, bool hasGps, bool hasReference, bool mayCorrect);

 signals:
  void importRequested();
  void gpsRequested();
  void clearRequested();
  void correctRequested();
  void exportRequested();
  void hovered(int position);  // -1: no longer
  void picked(int position);
  void stretchChosen(int from, int to);
  void placeTyped(int position, const Eigen::Vector3d& place);  // full coordinates in metres

 protected:
  bool eventFilter(QObject* object, QEvent* event) override;

 private:
  void draw();
  TrackGraph* graph_;
  PositionTable* positions_;
  QTableView* table_;
  QListWidget* findings_;
  QTabWidget* tabs_;
  QComboBox *what_, *against_;
  QPushButton *import_, *gps_, *clear_, *correct_, *export_;
  QLabel* summary_;
  Map map_;  // without its points
  std::vector<double> distance_;
  std::optional<Comparison> comparison_;
  std::vector<double> referenceHeight_, referenceHeading_;  // at the path's positions; empty without
  std::vector<std::pair<int, int>> places_;                 // of the findings
};

}  // namespace lio_sam_offline
