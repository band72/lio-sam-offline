#pragma once
#include <vtkActor.h>
#include <vtkSmartPointer.h>

#include <QElapsedTimer>
#include <QMainWindow>
#include <QPointer>
#include <functional>
#include <memory>
#include <optional>

#include "lio_sam_offline/las.hpp"
#include "system_picker.hpp"
#include "lio_sam_offline/bag_summary.hpp"
#include "lio_sam_offline/rebuild.hpp"
#include "lio_sam_offline/report.hpp"
#include "lio_sam_offline/seal.hpp"
#include "lio_sam_offline/adjustment.hpp"
#include "control_lines.hpp"
#include "localize.hpp"
#include "scene.hpp"
#include "shift.hpp"
#include "snap_landmark.hpp"
#include "trajectory_dialogs.hpp"

class QAction;
class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QProgressBar;
class QTimer;
class QToolButton;
class QVTKOpenGLNativeWidget;

class QDockWidget;
class QFrame;
class QSlider;

class QDialog;
class QPushButton;
class QTableWidget;
class QTabWidget;
class QTextBrowser;

namespace lio_sam_offline {

class AreaTool;

class AuditWindow;
class HelpWindow;
class LasLocalizeDialog;
class NodePanel;
class LandmarkPanel;
class MeasureOverlay;
class MeasurePanel;
class PathPanel;
class ReasonBar;
class ShiftOverlay;
class ShiftPanel;
enum class ShiftSince;
class SnapMarker;
class TrajectoryPanel;

class MainWindow : public QMainWindow {
  Q_OBJECT
 public:
  MainWindow();
  ~MainWindow() override;

  // Each ends in finished() or failed(), some after background work. Ignored while busy.
  void openMapAt(const QString& path);
  void importBagAt(const QString& bag, const QString& config);
  // With the settings kept for a sensor model, such as "livox/mid360", and the recording's own topics.
  void importBagFrom(const QString& bag, const QString& model);
  // What Import bag offers: the settings last used if there are any, the lidar models, one's own models, a settings file.
  QStringList importChoices() const;
  void importBagChoosing(const QString& bag, const QString& choice);             // one of importChoices(), not the settings file
  void importRecording(const QString& file, const QString& model, int columns);  // that was made here
  void runMapping();  // maps the imported bag; the result is shown but not saved
  // Reads the imported bag again and puts all its points on the path as it is now, into a new map in `folder`, which is then
  // open. See rebuildMap().
  void rebuildTo(const QString& folder, const RebuildOptions& options);
  void stopMapping();  // ends the run early, keeping the map so far
  // Puts the map in its place on Earth with the imported bag's GPS. `epsg` 0: the UTM zone. See georeference().
  void georeferenceMap(int epsg, const Eigen::Vector3d& antenna);
  void exportMapTo(const QString& path, const ElevationFilter& filter = {});  // .las, .ply or .pcd
  void exportReportTo(const QString& path, const ReportDetails& details);     // what is known here is filled in
  void nameSystem(int epsg);  // of control point coordinates; for files, it moves nothing
  // By extension, see writeTrack().
  void exportTrajectoryTo(const QString& path, const Sampling& sampling = {}, bool closed = false);
  // A trajectory to compare the path with. It stays until another is imported or it is cleared, also for other maps.
  void importReferenceFrom(const QString& path, const ReferenceSettings& settings = {});
  void useGpsAsReference();  // of the imported bag
  void clearReference();
  void correctPath(double sigma);  // to the reference. meters; 0: as it says itself. See correct()
  const std::optional<Comparison>& comparison() const { return comparison_; }
  void exportLandmarksTo(const QString& path);
  void exportControlLinesTo(const QString& path);  // see writeControlLines()
  void exportPointErrorsTo(const QString& path);   // of each pass by a surveyed point
  void saveMapTo(const QString& folder);           // new or empty. From then on, save() goes there
  // Draws the lines of a PLY file over the open map, in plugins/edges-and-lines. It stays until the map changes.
  void openLinesAt(const QString& path);
  std::size_t linesShown() const;
  // Checks a folder of submittals and writes reports and files into `out`. In plugins/certifying-map.
  void runCertifyingMapAt(const QString& in, const QString& out);
  void save();      // over the folder it was opened from or saved to; asks for one if there is none
  void closeMap();  // discards what is not saved. An imported bag stays

  // Places a landmark at a map point. An existing name gains another sighting.
  // Without `hasHeight`, only x and y of `surveyed` count.
  void addLandmark(std::size_t point, const QString& name, const std::optional<Eigen::Vector3d>& surveyed, bool hasHeight = true,
                   Units stated = Units::System);
  void setSurveyed(int landmark, const std::optional<Eigen::Vector3d>& surveyed, bool hasHeight = true,
                   Units stated = Units::System);
  void setCheck(int landmark, bool check);                          // Adjust ignores check points
  void setCorrections(int landmark, bool horizontal, bool height);  // what Adjust corrects there; neither: a check point
  void removeLandmark(int landmark);
  void zoomToLandmark(int landmark, bool next = false);  // `next`: where the path saw it another time
  // Surveyed coordinates from CSV, in this system and unit. See importControl().
  void importLandmarksFrom(const QString& path, int epsg = 0, Units units = Units::System);
  void moveWholeMap();  // the last step: onto the control points, without bending the path
  // Turns, shifts and if asked scales the finished map onto its surveyed points. In plugins/localize.
  void localizeMap(const LocalizeOptions& options);
  // The same for the LAS or LAZ file that is open, into a new file at `out`. In plugins/localize-las.
  void localizeLasTo(const QString& out);
  void chooseLocalizeLas();
  // The warnings of the run that made the map, and their export. In plugins/slam-log.
  void exportSlamLogTo(const QString& path);
  // Every error, of the viewer and the command line, with what was being done. In plugins/error-log.
  void showErrorLog();
  void exportErrorLogTo(const QString& path);
  std::size_t slamStretchesShown() const;
  // The vehicle and moving things taken out of the map. In plugins/clean-map.
  void cleanTheMap();
  // The steps from recording to report. In plugins/guide.
  void showGuide();
  void adjustMap();  // starts from the map before the last adjustment, with any path edits
  void resetMap();   // back to the map as opened, keeping the landmarks

  // Measures distances and areas from above, or with `solid` distances in 3D. In plugins/measure.
  void setMeasuring(bool on, bool solid = false);
  // Tools → Approved area, of plugins/approved-area: clicks in the top view add corners of the outline.
  void setDrawingArea(bool on);
  bool isDrawingArea() const { return drawingArea_; }
  AreaTool& approvedArea() { return *area_; }
  bool isMeasuring() const { return measuring_; }
  bool isMeasuring3d() const { return measuring_ && solid_; }
  std::vector<std::string> measureLabels() const;  // written beside the measurements
  // Whether measuring and placing landmarks go to building corners and the center of round things. In plugins/snap.
  void setSnapping(bool on);
  bool snapping() const;
  std::string snapShown() const;  // what the marker says a click would take; empty: nothing

  // Shows how a correction moved the path: guidelines at the keyframes, colored by how far. In plugins/shift.
  void setShift(bool on);
  bool isShifting() const { return shifting_; }
  const ShiftOverlay& shiftOverlay() const { return *shiftOverlay_; }
  bool saveViewTo(const QString& path);  // the picture of the map as it is on screen

  // Shows only the path with its nodes, the control points and a grid, to edit node by node.
  void setEditor(bool on);
  void selectNode(std::size_t node);
  void moveNode(std::size_t node, const Eigen::Vector3d& shift);  // meters; the nodes around it follow, see NodePanel::fade()
  void deleteNode();                                              // the selected one
  std::size_t selectedNode() const { return node_; }
  void selectScan(std::size_t scan);  // of map().scans: a tick in the editor
  void insertNodeThere();             // makes the chosen scan a node
  std::optional<std::size_t> selectedScan() const { return scan_; }
  void setView(View view);  // Top is 2D, which also limits what editPath() may change
  void setFlat(bool flat) { setView(flat ? View::Top : View::Perspective); }
  void selectStretch(std::size_t a, std::size_t b);
  void clearSelection();
  std::optional<Stretch> selection() const { return selection_; }
  void editPath(const PathChange& change, double fade);  // the selected stretch; in 2D only x, y and heading
  void deleteSelected();
  void smoothSelected(double meters);
  // Moves one path position to full coordinates in meters. The path follows, fading over `fade` meters on each side.
  void placePosition(std::size_t position, const Eigen::Vector3d& place, double fade);
  // Raises each path position by its entry of `rise`, in meters. `setTo`: see raiseHeights().
  void raiseProfile(const std::vector<double>& rise, const QString& setTo = {});
  void undo();
  void showHelp(const QString& place);  // see HelpWindow::open()

  // For the next run. Reads the bag again if a topic changed.
  void setConfig(const Config& config);
  const Config& config() const { return config_; }

  const Map& map() const { return map_; }

  // What was done to the map. Not part of what undo() takes back.
  const AuditTrail& trail() const { return trail_; }
  void giveReason(const QString& reason, const std::vector<std::size_t>& steps);
  void showTrail();
  void checkSavedFiles();
  void exportTrailTo(const QString& path);  // .html or .csv
  // Writes a signature file for these files and the page to sign, see sealFiles(). Needs no map.
  void sealTo(const QString& path, const Signer& signer, const QStringList& files);
  void checkSealAt(const QString& path);            // and says in a box what it found
  QStringList exports() const { return exports_; }  // files written from this map since it was opened, that are still there

  Scene& scene() { return scene_; }

 signals:
  void finished();
  void failed(const QString& message);
  void progressed(int scansRead, int scansTotal);

 protected:
  bool eventFilter(QObject* object, QEvent* event) override;
  void closeEvent(QCloseEvent* event) override;

  void keyPressEvent(QKeyEvent* event) override;

 private:
  struct PathBefore {
    std::vector<TrajectoryPoint> path;
    std::optional<Eigen::Vector3d> origin;
  };
  // Everything an edit can change. Maps share their points until one is edited.
  struct State {
    Map map, base;
    std::vector<LandmarkError> errors;
    std::optional<Doubt> doubt;
    bool adjusted, edited;
    std::optional<PathBefore> before;
    std::size_t steps;  // in the audit trail, before the one that this can undo
  };
  void remember();
  // Adds to the audit trail, after remember() and the change, or with nothing to compare if `path` is false.
  void note(const QString& step, const QString& details, std::vector<AuditFile> files = {}, bool path = true);
  // Adds what was written to the audit trail, also to that in the folder of a saved map. Returns what is left to do, for people.
  QString exported(const QString& details, const std::vector<std::string>& paths, std::vector<AuditFile> files,
                   const QString& step = "export");
  void chooseSeal();
  void chooseSealCheck();
  void trailChanged();
  Map withTrail() const;  // the map as it is to be saved
  void chooseTrailExport();
  void changePath(const QString& what, std::function<Map()> work, const QString& done, std::optional<Stretch> selected,
                  const QString& step, const QString& details, bool shapes = true);  // false: the path stays as it is
  void showSelection();
  void showNode();
  double secondsOf(std::size_t scan) const;  // from the first node
  void showScans();                          // the editor's ticks; no scan is chosen after it
  void showTies(const std::vector<TrajectoryPoint>& path);
  // Snapping in the trajectory editor: the marker on the node under the mouse, and the node that a dragged one lands on.
  void nodeHover(int x, int y);
  std::optional<std::size_t> nodeToLandOn(std::size_t dragged, const Eigen::Vector2d& at) const;
  void markNode(std::optional<std::size_t> node);
  void dragNode(std::size_t node, const Eigen::Vector2d& shift, bool done);
  void dragging(const PathChange& change, bool done);
  void showSlice();
  void followUnit();  // tells every panel the unit of the map
  void measureAt(int x, int y);
  std::optional<Snap> snapAt(int x, int y) const;
  std::optional<Snap> measure3At(int x, int y) const;           // what a click would take in 3D, with its height
  std::optional<Snap> snap3At(int x, int y) const;              // the same from the map alone. In plugins/snap
  double snapReach(int x, int y) const;                         // meters
  std::optional<SnappedLandmark> objectAt(int x, int y) const;  // that a landmark placed here would go to
  double pixelsPerMeter(const Eigen::Vector3d& place) const;    // across the line of sight. In plugins/snap
  void placeHover(int x, int y);
  // Whether a click gives a point to the dialog of plugins/localize-las, and that click.
  bool pickingLasPoint() const;
  void pickLasPoint(int x, int y);
  void placeLandmark(const std::function<Sighting()>& seen, const QString& name, const std::optional<Eigen::Vector3d>& surveyed,
                     bool hasHeight, Units stated);
  // Whether typing this landmark's coordinates (-1: a new one) also says the map's unit: nothing else has.
  bool mayStateUnit(int landmark) const;
  void measureHover(int x, int y);
  bool measureKey(int key);  // false if it means nothing there
  void drawMeasurements(const std::optional<Eigen::Vector2d>& cursor, std::optional<double> height = {});
  void makeSlamLogTool();  // once, with the other tools
  void showSlamLog(bool on);
  void placeSlamLog();   // the list and the colored stretches, or neither if the map is another
  void makeEdgesTool();  // once, with the other tools
  void showEdges(bool on);
  void placeEdges();  // drawn, or dropped if the map is another
  std::optional<Snap> lineEndAt(int x, int y, bool solid) const;
  void makeAreaTool();  // once, with the other tools
  bool areaKey(int key);
  void placeAreaTool();  // the outline's tool to where the map is and what it counts in
  void chooseAreaFile(bool save);
  void useFlatOnce();
  std::optional<PathShift> shiftSince(ShiftSince since) const;  // nothing if there is nothing to compare with
  void openShift(ShiftSince since);
  void closeShift();
  void showShift();  // after the map or what it is compared with changed
  void drawShift();
  void afterCorrection(ShiftSince since);
  void chooseShiftPicture();
  void showTime(const TrajectoryPoint& at);
  void chooseRecording();  // records an Ouster, then imports that
  void importWith(const QString& bag, std::function<Config()> settings, const QString& done);
  void makeMenu();  // in main_menu.cpp
  void showAbout();
  void chooseSettings(const QString& page);
  void showUnits();
  void runOrStop();
  void chooseCertifyingMap();
  void chooseLocalize();  // shows what localizing would do, before doing it
  void chooseMapFolder();
  void chooseMapFile();
  void chooseLas();
  void showLas();  // what a LAS or LAZ file changes: colors to choose from and the height slice
  void showLasInfo();
  void chooseBag();
  void chooseExport();
  void chooseGeoreference();
  void chooseReport();
  void choosePointErrorExport();
  void chooseControlLineExport();
  std::optional<Place> place() const;  // of the imported bag
  void useUnits(Units units);          // those its source gives the map; nothing moves
  LengthUnit unit() const { return unitOf(map_.units, map_.epsg); }
  bool askSystem();  // false if canceled
  void chooseTrajectoryExport();
  void chooseReference();
  void chooseCorrection();
  void setReference(Track track, const QString& name, const ReferenceSettings& settings, const QString& path);
  void showProfile();  // the heights of the path, those before, and those of the control points
  void dragProfile(const std::vector<double>& rise, const QString& setTo, bool done);
  void showReference();  // and what it says about the path
  void pointAt(int position);
  void chooseLandmarkExport();
  void chooseSave();
  void chooseRebuild();
  QString askNewFolder(const QString& title, const QString& ending);  // empty: canceled
  void chooseLandmarkImport();
  void clicked(int x, int y);
  void editLandmark(int landmark);
  bool canReset() const {  // inserting a node changes the path and nothing else that is compared here
    return adjusted_ || edited_ || map_.origin != original_.origin || map_.cloud != original_.cloud ||
           map_.trajectory.size() != original_.trajectory.size();
  }
  bool mayDiscard(bool landmarksStay = false);  // offers to save first, if anything would be lost
  void saved(const QString& folder, const QString& message);
  void showMap(bool frame);
  void showInfo();  // about the map, in the Display panel
  void showLandmarks();
  void setMap(Map map, const QString& title, bool unsaved);
  void showProgress();
  void changeLandmarks(const std::function<void(std::vector<Landmark>&)>& change, const QString& file = {});
  // Runs `work` on another thread, then `done` with its result on this one.
  template <class T>
  void inBackground(const QString& what, std::function<T()> work, std::function<void(T)> done);
  void setBusy(const QString& what);  // empty: idle
  void showGps();
  void redraw();
  void updateControls();

  Scene scene_;
  QVTKOpenGLNativeWidget* view_;
  QAction *import_, *record_, *run_, *rebuild_, *openFolder_, *openFile_, *openLas_, *export_, *exportTrajectory_,
      *exportLandmarks_, *exportErrors_, *exportLines_, *save_, *saveAs_, *closeMap_, *undoAction_, *georeference_, *report_,
      *view2d_, *view3d_;
  QWidget* viewBar_;             // over the top middle of the map
  QToolButton* viewButtons_[4];  // in the order of View
  PathPanel* path_;
  TrajectoryPanel* trajectory_;
  QDockWidget *trajectoryDock_, *pathDock_, *nodeDock_;
  NodePanel* nodes_;
  QAction *editorAction_, *sealAction_, *checkSealAction_, *measureAction_, *measure3Action_, *snapAction_, *shiftAction_,
      *localize_, *localizeLas_;
  QPointer<LasLocalizeDialog> lasLocalize_;
  QString lasPath_;  // of the LAS or LAZ file that is open
  MeasurePanel* measure_;
  QDockWidget* measureDock_;
  ShiftPanel* shiftPanel_;
  QDockWidget* shiftDock_;
  std::unique_ptr<ShiftOverlay> shiftOverlay_;
  std::optional<PathShift> shift_;
  bool shifting_ = false, shiftHid_ = false;  // the trajectory panel
  std::unique_ptr<MeasureOverlay> overlay_;
  std::unique_ptr<SnapMarker> snapMarker_;
  bool measuring_ = false, measureHid_ = false;  // the panel for stretches
  QAction* slamAction_ = nullptr;
  void updateGuide();
  void doGuideStep(const QString& action);
  QAction *cleanAction_ = nullptr, *guideAction_ = nullptr;
  QDialog* guideDialog_ = nullptr;
  QTableWidget* guideTable_ = nullptr;
  QPushButton* guideNext_ = nullptr;
  QDialog* slamDialog_ = nullptr;
  QTableWidget* slamTable_ = nullptr;
  vtkSmartPointer<vtkActor> slamActor_;
  std::size_t slamStretches_ = 0;
  MapCloud::Ptr slamOn_;
  QAction* edgesAction_ = nullptr;
  vtkSmartPointer<vtkActor> edgesActor_, gridActor_;
  std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> edges_;  // in the map's own frame
  std::vector<int> edgeKinds_;
  MapCloud::Ptr edgesOn_;
  AreaTool* area_ = nullptr;
  QDockWidget* areaDock_ = nullptr;
  QAction* areaAction_ = nullptr;
  bool drawingArea_ = false;
  bool solid_ = false;  // measuring in 3D
  MapCloud::Ptr measuredIn_;
  std::size_t node_ = 0;             // selected in the editor
  std::optional<std::size_t> scan_;  // chosen there
  std::vector<std::size_t> ticks_;   // the scan behind each tick
  std::vector<ControlTie> ties_;
  View viewBefore_ = View::Perspective;  // the editor
  bool editorHid_ = false;               // the panel for stretches
  std::size_t visit_ = 0;                // the sighting last zoomed to
  HelpWindow* help_ = nullptr;           // once opened
  AuditTrail trail_;
  QStringList exports_;
  AuditWindow* audit_ = nullptr;  // once opened
  ReasonBar* reasons_;
  QCheckBox* slice_;
  QComboBox* colorBox_;
  double sliceUnit_ = 1;  // meters in one of the slice's numbers
  bool lasSlice_ = false;
  QDoubleSpinBox *sliceFrom_, *sliceTo_;
  QCheckBox* layers_[kLayers];
  LandmarkPanel* landmarks_;
  QLabel *mapInfo_, *bagInfo_, *time_;
  QProgressBar* progress_;
  bool busy_ = false;
  QString doing_;  // what the work that just failed was doing, for the error log
  void logFailure(const QString& message);
  // The right-hand tabs: Landmarks, Topics and Logs.
  QTabWidget* rightTabs_;
  QTextBrowser* topicsView_;  // what the recording or file holds; plugins/ros-topics
  QString topicsKey_;         // what it shows, or is being read for
  QString openedPath_;        // the file or folder the map on screen was opened from; empty if none
  void updateTopics();        // reads again only if the recording, the file or the settings changed
  QTextBrowser* configView_;  // the settings of the map's run, or of the next; plugins/report-config
  std::string configKey_;
  void updateConfig();       // redraws only if the map or the settings changed
  QTableWidget* logsTable_;  // the error log, newest first; plugins/error-log
  QTextBrowser* slamView_;   // the SLAM warnings of the map on screen
  void updateLogs();
  Map map_;   // as shown
  Map base_;  // what Adjust starts from: as opened, plus path edits
  QLabel* unitSource_;
  std::vector<QAction*> settings_;  // the lines of the Settings menu
  void showRide();                  // the controls of the first person view
  void play(bool on);
  bool rideKey(int key);
  QFrame* rideBar_;
  QToolButton* play_;
  QSlider* rideSlider_;
  QLabel* rideAt_;
  QTimer* rideTimer_;
  QElapsedTimer rideClock_;
  Map original_;                      // as opened
  std::optional<PathBefore> before_;  // the last Adjust, also after edits that Map::unadjusted does not outlive
  std::vector<State> undo_;
  std::optional<Stretch> selection_;
  std::optional<std::size_t> firstEnd_;  // clicked, while the other end is still to come
  std::optional<Doubt> doubt_;           // from the last adjustment
  bool edited_ = false, choseView_ = false;
  QString title_, folder_;  // where save() writes; empty if the map is in no map folder
  QToolButton* saveButton_;
  std::vector<LandmarkError> errors_;  // from the last adjustment
  bool adjusted_ = false, unsaved_ = false;
  Eigen::Vector3d antenna_ = Eigen::Vector3d::Zero();
  // The reference, with Unix times and its time offset in them.
  std::optional<Track> reference_;
  QString gpsName() const;                 // of the bag, as a reference
  QString referenceName_, referencePath_;  // the file; empty for the GPS of the bag
  ReferenceSettings referenceSettings_;    // as last chosen
  // The reference in the map's coordinates. Kept while those stay the same: it can have a million positions.
  std::optional<Reference> placed_;
  std::optional<Eigen::Vector3d> placedOrigin_;
  int placedSystem_ = 0;
  std::pair<double, double> placedTimes_;
  std::optional<Comparison> comparison_;
  ReportDetails details_;  // as last typed
  std::optional<BagSummary> bag_;
  QString bagPath_;
  QString madeFrom_;          // the recording the map on screen was made from; empty if it was opened
  std::string madeTopics_;    // and its ROSTOPICS.md, with the settings it was made with
  Config config_, imported_;  // for the next run, and as read from the settings file
  struct Run;
  std::shared_ptr<Run> run_state_;  // shared with the mapping thread; empty when not mapping
  QTimer* poll_;
};

}  // namespace lio_sam_offline
