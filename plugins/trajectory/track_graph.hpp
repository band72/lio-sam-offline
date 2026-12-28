#pragma once
#include <QWidget>
#include <optional>
#include <vector>

namespace lio_sam_offline {

// Graphs of one or a few values along the path, one value per path position. Shows what it is given and reports what is
// pointed at, clicked and dragged over. The first of the values can have grips, to drag it up and down.
class TrackGraph : public QWidget {
  Q_OBJECT
 public:
  struct Series {
    QString name;
    std::vector<double> values;  // NaN: none here
    bool quiet = false;          // dashed and grey, below the others
  };
  // Where the first values should be at one position.
  struct Mark {
    int position;
    double value;
    QString name;
    bool holds;  // a grip dragged close to it goes there
  };
  static constexpr int kMostSeries = 3;  // as many colours as stay apart for everyone

  explicit TrackGraph(QWidget* parent = nullptr);

  // `along`: where each position is on the horizontal axis, never decreasing. Keeps the zoom if the axis stays the same.
  void setData(std::vector<double> along, const QString& alongLabel, std::vector<Series> series, const QString& unit,
               int decimals, const QString& nothing);
  void setSelection(std::optional<std::pair<int, int>> stretch);
  void setMarker(std::optional<int> position);
  void setGrips(std::vector<int> positions, std::vector<Mark> marks);  // setData() takes them away
  void setMovable(bool on);
  void setPreview(std::vector<double> values);  // in place of the first ones, on the same scale. Empty: none
  QString heldText() const;                     // what is written beside the grip being dragged
  bool isHeld() const { return held_.has_value(); }
  const std::vector<Series>& series() const { return series_; }
  const std::vector<Mark>& marks() const { return marks_; }
  double valueAt(double y) const;       // of the vertical axis, at this pixel
  QPointF pointOf(int position) const;  // of the first values, in pixels
  void showAll();
  std::pair<double, double> shown() const { return {from_, to_}; }  // of the horizontal axis
  int positionAt(int x) const;                                      // nearest to this pixel, or -1
  QSize sizeHint() const override { return {600, 180}; }
  QSize minimumSizeHint() const override { return {200, 60 + 4 * fontMetrics().height()}; }

 signals:
  void hovered(int position);  // -1: no longer
  void clicked(int position);
  void dragged(int from, int to);  // positions at both ends
  // A grip was moved by `change`. `mark`: the name of the one it is on, or empty. `done`: it was let go.
  void gripDragged(int position, double change, const QString& mark, bool done);
  void gripOpened(int position);  // by a double-click
  void menuRequested(int position, bool onGrip, const QPoint& at);

 protected:
  void paintEvent(QPaintEvent* event) override;
  void mousePressEvent(QMouseEvent* event) override;
  void mouseMoveEvent(QMouseEvent* event) override;
  void mouseReleaseEvent(QMouseEvent* event) override;
  void mouseDoubleClickEvent(QMouseEvent* event) override;
  void wheelEvent(QWheelEvent* event) override;
  void leaveEvent(QEvent* event) override;
  void contextMenuEvent(QContextMenuEvent* event) override;

 private:
  QRectF plot() const;
  double alongAt(double pixel) const;
  double pixelAt(double along) const;
  std::pair<std::size_t, std::size_t> visible() const;                          // first position to draw, and one after the last
  std::optional<std::pair<double, double>> range() const;                       // lowest and highest of the vertical axis
  double heightOf(double value, const std::pair<double, double>& range) const;  // in pixels
  int gripAt(const QPointF& at) const;                                          // its position, or -1
  void moveGrip(const QPointF& to, bool fine, bool done);
  struct Held {
    int position;
    std::pair<double, double> range;  // as it was, so that the scale does not move away under the mouse
    double y, change = 0;             // `change` before going to a mark
    double shown = 0;
    QString mark;
    bool moved = false;
  };
  std::optional<Held> held_;
  std::vector<int> grips_;
  std::vector<Mark> marks_;
  std::vector<double> preview_;
  bool movable_ = false;
  std::vector<double> along_;
  std::vector<Series> series_;
  QString alongLabel_, unit_, nothing_;
  int decimals_ = 2;
  double from_ = 0, to_ = 1;
  std::optional<std::pair<int, int>> selection_;
  std::optional<int> marker_;
  std::optional<int> pressed_;  // pixel
  int at_ = 0;
  bool dragging_ = false, touched_ = false;
};

}  // namespace lio_sam_offline
