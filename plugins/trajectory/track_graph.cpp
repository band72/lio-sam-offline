#include "track_graph.hpp"

#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QWheelEvent>
#include <algorithm>
#include <cmath>
#include <limits>

namespace lio_sam_offline {
namespace {

constexpr int kDragPixels = 4;

// 1, 2 or 5 times a power of ten: the smallest that gives at most `most` steps.
double niceStep(double range, int most) {
  const double raw = range / std::max(1, most), power = std::pow(10, std::floor(std::log10(raw)));
  for (const double m : {1.0, 2.0, 5.0})
    if (m * power >= raw * 0.999) return m * power;
  return 10 * power;
}
int decimalsOf(double step) { return std::clamp(int(std::ceil(-std::log10(step) - 1e-9)), 0, 6); }

double xOf(const QMouseEvent* e) {
#if QT_VERSION >= QT_VERSION_CHECK(6, 0, 0)
  return e->position().x();
#else
  return e->localPos().x();
#endif
}

}  // namespace

TrackGraph::TrackGraph(QWidget* parent) : QWidget(parent) {
  setMouseTracking(true);
  setFocusPolicy(Qt::NoFocus);
}

void TrackGraph::setData(std::vector<double> along, const QString& alongLabel, std::vector<Series> series, const QString& unit,
                         int decimals, const QString& nothing) {
  const bool same = alongLabel == alongLabel_ && !along.empty() && !along_.empty() && along.front() == along_.front() &&
                    std::abs(along.back() - along_.back()) < 0.01 * (along.back() - along.front());
  along_ = std::move(along);
  series_ = std::move(series);
  if (series_.size() > std::size_t(kMostSeries)) series_.resize(kMostSeries);
  alongLabel_ = alongLabel, unit_ = unit, decimals_ = decimals, nothing_ = nothing;
  if (!same || !touched_) showAll();
  if (marker_ && *marker_ >= int(along_.size())) marker_.reset();
  if (selection_ && std::max(selection_->first, selection_->second) >= int(along_.size())) selection_.reset();
  update();
}

void TrackGraph::showAll() {
  touched_ = false;
  from_ = along_.empty() ? 0 : along_.front();
  to_ = along_.empty() ? 1 : along_.back();
  if (!(to_ > from_)) to_ = from_ + 1;
  update();
}

void TrackGraph::setSelection(std::optional<std::pair<int, int>> stretch) {
  selection_ = stretch;
  update();
}
void TrackGraph::setMarker(std::optional<int> position) {
  marker_ = position && *position >= 0 && *position < int(along_.size()) ? position : std::nullopt;
  update();
}

QRectF TrackGraph::plot() const {
  const QFontMetricsF m(font());
  const double left = m.horizontalAdvance("-0000.000") + 10, line = m.height();
  return QRectF(QPointF(left, line * 1.6), QPointF(width() - 12, height() - line * 1.5));
}
double TrackGraph::alongAt(double pixel) const { return from_ + (pixel - plot().left()) / plot().width() * (to_ - from_); }

int TrackGraph::positionAt(int x) const {
  if (along_.empty()) return -1;
  const double at = alongAt(std::clamp(double(x), plot().left(), plot().right()));
  const auto next = std::lower_bound(along_.begin(), along_.end(), at);
  if (next == along_.begin()) return 0;
  if (next == along_.end() || at - *(next - 1) < *next - at) return int(next - along_.begin()) - 1;
  return int(next - along_.begin());
}

void TrackGraph::paintEvent(QPaintEvent*) {
  QPainter p(this);
  p.setRenderHint(QPainter::Antialiasing);
  const bool dark = palette().base().color().lightness() < 128;
  const QColor surface(dark ? "#191919" : "#ffffff"), ink(dark ? "#efefef" : "#191919"), quiet(dark ? "#9c9c9c" : "#666666"),
      grid(dark ? "#333333" : "#e6e6e6");
  const QColor colours[kMostSeries] = {dark ? "#338ced" : "#257de0", dark ? "#e76624" : "#f47230", dark ? "#00a888" : "#00b894"};
  p.fillRect(rect(), surface);
  const QRectF area = plot();
  const QFontMetricsF m(font());
  const auto pixelOf = [&](double along) { return area.left() + (along - from_) / (to_ - from_) * area.width(); };

  double low = std::numeric_limits<double>::infinity(), high = -low;
  const auto begin = std::size_t(std::lower_bound(along_.begin(), along_.end(), from_) - along_.begin());
  const auto end = std::size_t(std::upper_bound(along_.begin(), along_.end(), to_) - along_.begin());
  const std::size_t first = begin > 0 ? begin - 1 : 0, last = std::min(end + 1, along_.size());  // one beyond each edge
  for (const auto& s : series_)
    for (std::size_t i = first; i < std::min(last, s.values.size()); ++i)
      if (std::isfinite(s.values[i])) low = std::min(low, s.values[i]), high = std::max(high, s.values[i]);
  const bool small = area.width() < 20 || area.height() < 20;
  if (!(low <= high) || small) {
    p.setPen(quiet);
    p.drawText(rect().adjusted(16, 8, -16, -8), Qt::AlignCenter | Qt::TextWordWrap,
               low <= high ? "Make this panel larger to see the graph." : nothing_);
    return;
  }
  const double least = std::pow(10, -decimals_) * 4;  // do not blow up what is only rounding
  if (high - low < least) low -= least / 2, high += least / 2;
  const double room = 0.06 * (high - low);
  low -= room, high += room;
  const auto y = [&](double v) { return area.bottom() - (v - low) / (high - low) * area.height(); };

  // The stretch below everything else.
  if (selection_ && !along_.empty()) {
    const auto [a, b] = std::minmax(selection_->first, selection_->second);
    const double left = std::max(area.left(), pixelOf(along_[std::size_t(a)]) - 1),
                 right = std::min(area.right(), pixelOf(along_[std::size_t(b)]) + 1);
    if (right > left)
      p.fillRect(QRectF(QPointF(left, area.top()), QPointF(right, area.bottom())), QColor(240, 200, 40, dark ? 60 : 70));
  }
  if (pressed_ && dragging_)
    p.fillRect(QRectF(QPointF(*pressed_, area.top()), QPointF(at_, area.bottom())), QColor(128, 128, 128, 60));

  const double stepX = niceStep(to_ - from_, std::max(2, int(area.width() / 90)));
  // At least two values, or the scale cannot be read.
  const auto lines = [&](double step) { return std::floor(high / step) - std::ceil(low / step) + 1; };
  int most = std::max(2, int(area.height() / (m.height() * 1.6)));
  while (most < 12 && lines(niceStep(high - low, most)) < 2) ++most;
  const double stepY = niceStep(high - low, most);
  for (double v = std::ceil(low / stepY) * stepY; v <= high; v += stepY) {
    p.setPen(QPen(std::abs(v) < stepY * 1e-6 ? quiet : grid, 1));
    p.drawLine(QPointF(area.left(), y(v)), QPointF(area.right(), y(v)));
    p.setPen(quiet);
    p.drawText(QRectF(0, y(v) - m.height(), area.left() - 6, 2 * m.height()), Qt::AlignRight | Qt::AlignVCenter,
               QString::number(std::abs(v) < stepY * 1e-6 ? 0 : v, 'f', decimalsOf(stepY)));
  }
  for (double v = std::ceil(from_ / stepX) * stepX; v <= to_; v += stepX)
    p.drawText(QRectF(pixelOf(v) - 60, area.bottom() + 2, 120, m.height()), Qt::AlignHCenter,
               QString::number(v, 'f', decimalsOf(stepX)));

  p.save();
  p.setClipRect(area.adjusted(0, -2, 0, 2));
  for (std::size_t n = 0; n < series_.size(); ++n) {
    const auto& v = series_[n].values;
    p.setPen(QPen(colours[n], 2, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    QPainterPath line;
    bool pen = false;
    // In pieces: Qt needs far longer for one path of thousands of lines than for the same lines in short ones.
    const auto drawPiece = [&] {
      const QPointF at = line.currentPosition();
      p.drawPath(line);
      line = QPainterPath(at);
    };
    // Where several positions share a pixel, their lowest and highest are enough.
    const bool dense = last - first > std::size_t(3 * area.width());
    for (std::size_t i = first; i < std::min(last, v.size());) {
      if (!std::isfinite(v[i])) {
        pen = false, ++i;
        continue;
      }
      double lowest = v[i], highest = v[i];
      const double x = pixelOf(along_[i]);
      for (++i; dense && i < std::min(last, v.size()) && std::isfinite(v[i]) && pixelOf(along_[i]) < x + 1; ++i)
        lowest = std::min(lowest, v[i]), highest = std::max(highest, v[i]);
      pen ? line.lineTo(x, y(lowest)) : line.moveTo(x, y(lowest));
      if (highest > lowest) line.lineTo(x, y(highest));
      pen = true;
      if (line.elementCount() > 6) drawPiece();
    }
    p.drawPath(line);
  }
  p.restore();

  // The names stand above the plot, with the values of the marked position.
  double x = area.left();
  const auto text = [&](const QString& words, const QColor& colour) {
    p.setPen(colour);
    p.drawText(QPointF(x, m.ascent() + 4), words);
    x += m.horizontalAdvance(words);
  };
  const int at = marker_.value_or(-1);
  for (std::size_t n = 0; n < series_.size(); ++n) {
    p.setPen(QPen(colours[n], 2, Qt::SolidLine, Qt::RoundCap));
    p.drawLine(QPointF(x, m.height() / 2 + 4), QPointF(x + 14, m.height() / 2 + 4));
    x += 19;
    text(series_[n].name, ink);
    if (at >= 0 && std::size_t(at) < series_[n].values.size() && std::isfinite(series_[n].values[std::size_t(at)]))
      text(" " + QString::number(series_[n].values[std::size_t(at)], 'f', decimals_), ink);
    x += 18;
  }
  text(unit_, quiet);
  const QString where =
      at >= 0 ? QString("position %1, %2 %3").arg(at).arg(along_[std::size_t(at)], 0, 'f', 1).arg(alongLabel_) : alongLabel_;
  p.setPen(quiet);
  p.drawText(QRectF(x, 4, area.right() - x, m.height()), Qt::AlignRight, where);

  if (at >= 0) {
    const double here = pixelOf(along_[std::size_t(at)]);
    if (here >= area.left() - 1 && here <= area.right() + 1) {
      p.setPen(QPen(quiet, 1));
      p.drawLine(QPointF(here, area.top()), QPointF(here, area.bottom()));
      for (std::size_t n = 0; n < series_.size(); ++n) {
        if (std::size_t(at) >= series_[n].values.size() || !std::isfinite(series_[n].values[std::size_t(at)])) continue;
        p.setPen(QPen(surface, 2));
        p.setBrush(colours[n]);
        p.drawEllipse(QPointF(here, y(series_[n].values[std::size_t(at)])), 5, 5);
      }
    }
  }
}

void TrackGraph::mousePressEvent(QMouseEvent* event) {
  if (event->button() != Qt::LeftButton || along_.empty()) return;
  pressed_ = at_ = int(xOf(event));
  dragging_ = false;
}
void TrackGraph::mouseMoveEvent(QMouseEvent* event) {
  if (along_.empty()) return;
  at_ = int(std::clamp(xOf(event), plot().left(), plot().right()));
  if (pressed_ && std::abs(at_ - *pressed_) > kDragPixels) dragging_ = true;
  setMarker(positionAt(at_));
  emit hovered(*marker_);
}
void TrackGraph::mouseReleaseEvent(QMouseEvent* event) {
  if (event->button() != Qt::LeftButton || !pressed_) return;
  const int from = positionAt(*pressed_), to = positionAt(int(xOf(event)));
  const bool drag = dragging_;
  pressed_.reset();
  dragging_ = false;
  update();
  drag ? emit dragged(from, to) : emit clicked(to);
}
void TrackGraph::mouseDoubleClickEvent(QMouseEvent*) { showAll(); }

void TrackGraph::wheelEvent(QWheelEvent* event) {
  if (along_.size() < 2 || !(along_.back() > along_.front())) return;
  const double whole = along_.back() - along_.front(),
               at = alongAt(std::clamp(event->position().x(), plot().left(), plot().right()));
  const double scale = std::pow(0.8, event->angleDelta().y() / 120.0);
  const double range = std::clamp((to_ - from_) * scale, whole * 1e-4, whole);
  from_ = std::clamp(at - (at - from_) / (to_ - from_) * range, along_.front(), along_.back() - range);
  to_ = from_ + range;
  touched_ = range < whole;
  update();
  event->accept();
}
void TrackGraph::leaveEvent(QEvent*) {
  setMarker({});
  emit hovered(-1);
}

}  // namespace lio_sam_offline
