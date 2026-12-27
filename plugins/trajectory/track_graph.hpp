#pragma once
#include <QWidget>
#include <optional>
#include <vector>

namespace lio_sam_offline {

// Graphs of one or a few values along the path, one value per path position. Shows what it is given and reports what is
// pointed at, clicked and dragged over.
class TrackGraph : public QWidget {
  Q_OBJECT
 public:
  struct Series {
    QString name;
    std::vector<double> values;  // NaN: none here
  };
  static constexpr int kMostSeries = 3;  // as many colours as stay apart for everyone

  explicit TrackGraph(QWidget* parent = nullptr);

  // `along`: where each position is on the horizontal axis, never decreasing. Keeps the zoom if the axis stays the same.
  void setData(std::vector<double> along, const QString& alongLabel, std::vector<Series> series, const QString& unit,
               int decimals, const QString& nothing);
  void setSelection(std::optional<std::pair<int, int>> stretch);
  void setMarker(std::optional<int> position);
  void showAll();
  std::pair<double, double> shown() const { return {from_, to_}; }  // of the horizontal axis
  int positionAt(int x) const;                                      // nearest to this pixel, or -1
  QSize sizeHint() const override { return {600, 180}; }
  QSize minimumSizeHint() const override { return {200, 100}; }

 signals:
  void hovered(int position);  // -1: no longer
  void clicked(int position);
  void dragged(int from, int to);  // positions at both ends

 protected:
  void paintEvent(QPaintEvent* event) override;
  void mousePressEvent(QMouseEvent* event) override;
  void mouseMoveEvent(QMouseEvent* event) override;
  void mouseReleaseEvent(QMouseEvent* event) override;
  void mouseDoubleClickEvent(QMouseEvent* event) override;
  void wheelEvent(QWheelEvent* event) override;
  void leaveEvent(QEvent* event) override;

 private:
  QRectF plot() const;
  double pixelOf(double along) const;
  double alongAt(double pixel) const;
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
