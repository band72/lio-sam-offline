#pragma once
#include <QWidget>
#include <optional>

#include "lio_sam_offline/path_edit.hpp"
#include "profile.hpp"
#include "track_check.hpp"

class QAbstractTableModel;
class QCheckBox;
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
  // For the graph of heights. `before`: at each position before it was corrected, in the map's coordinates; may be empty.
  struct Profile {
    QString name = "Path", nameBefore;
    std::vector<double> before;
    std::vector<ControlHeight> control;
  };
  void setProfile(Profile profile);
  const std::vector<std::size_t>& grips() const { return grips_; }
  void addGrip(std::size_t position);
  void removeGrip(std::size_t position);
  void resetGrips();
  void setGripHeight(std::size_t position, double height);  // full, in metres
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
  // How much each position rises with the grip that is being dragged. `setTo`: the control point it is on, or empty.
  void profileDragged(const std::vector<double>& rise, const QString& setTo, bool done);
  void placeTyped(int position, const Eigen::Vector3d& place);  // full coordinates in metres

 protected:
  bool eventFilter(QObject* object, QEvent* event) override;

 private:
  void draw();
  void dragGrip(std::size_t position, double metres, const QString& setTo, bool done);
  void typeHeight(std::size_t position);
  void openMenu(std::size_t position, bool onGrip, const QPoint& at);
  std::vector<double> heights() const;  // full, in the units shown
  TrackGraph* graph_;
  PositionTable* positions_;
  QTableView* table_;
  QListWidget* findings_;
  QTabWidget* tabs_;
  QComboBox *what_, *against_;
  QCheckBox* showGrips_;
  Profile profile_;
  std::vector<std::size_t> grips_;
  bool ownGrips_ = false;  // added or removed by the user
  QPushButton *import_, *gps_, *clear_, *correct_, *export_;
  QLabel* summary_;
  Map map_;  // without its points
  std::vector<double> distance_;
  std::optional<Comparison> comparison_;
  std::vector<double> referenceHeight_, referenceHeading_;  // at the path's positions; empty without
  std::vector<std::pair<int, int>> places_;                 // of the findings
};

}  // namespace lio_sam_offline
