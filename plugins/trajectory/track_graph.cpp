#include "track_graph.hpp"

#include <QContextMenuEvent>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QWheelEvent>
#include <algorithm>
#include <cmath>
#include <limits>

namespace lio_sam_offline {
namespace {

constexpr int kDragPixels = 4, kGripPixels = 8, kMarkPixels = 6;

// 1, 2 or 5 times a power of ten: the smallest that gives at most `most` steps.
double niceStep(double range, int most) {
  const double raw = range / std::max(1, most), power = std::pow(10, std::floor(std::log10(raw)));
  for (const double m : {1.0, 2.0, 5.0})
    if (m * power >= raw * 0.999) return m * power;
  return 10 * power;
}
int decimalsOf(double step) { return std::clamp(int(std::ceil(-std::log10(step) - 1e-9)), 0, 6); }

QPointF placeOf(const QMouseEvent* e) {
#if QT_VERSION >= QT_VERSION_CHECK(6, 0, 0)
  return e->position();
#else
  return e->localPos();
#endif
}
double xOf(const QMouseEvent* e) { return placeOf(e).x(); }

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
  grips_.clear(), marks_.clear(), preview_.clear(), held_.reset();
  alongLabel_ = alongLabel, unit_ = unit, decimals_ = decimals, nothing_ = nothing;
  if (!same || !touched_) showAll();
  if (marker_ && *marker_ >= int(along_.size())) marker_.reset();
  if (selection_ && std::max(selection_->first, selection_->second) >= int(along_.size())) selection_.reset();
  update();
}

void TrackGraph::setGrips(std::vector<int> positions, std::vector<Mark> marks) {
  const auto known = [&](int k) { return k >= 0 && k < int(along_.size()); };
  grips_.clear(), marks_.clear();
  std::copy_if(positions.begin(), positions.end(), std::back_inserter(grips_), known);
  std::copy_if(marks.begin(), marks.end(), std::back_inserter(marks_), [&](const Mark& m) { return known(m.position); });
  update();
}
void TrackGraph::setMovable(bool on) {
  movable_ = on;
  if (!on) held_.reset(), unsetCursor();
  update();
}
void TrackGraph::setPreview(std::vector<double> values) {
  preview_ = std::move(values);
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

double TrackGraph::pixelAt(double along) const { return plot().left() + (along - from_) / (to_ - from_) * plot().width(); }

std::pair<std::size_t, std::size_t> TrackGraph::visible() const {
  const auto begin = std::size_t(std::lower_bound(along_.begin(), along_.end(), from_) - along_.begin());
  const auto end = std::size_t(std::upper_bound(along_.begin(), along_.end(), to_) - along_.begin());
  return {begin > 0 ? begin - 1 : 0, std::min(end + 1, along_.size())};  // one beyond each edge
}

std::optional<std::pair<double, double>> TrackGraph::range() const {
  if (held_) return held_->range;
  double low = std::numeric_limits<double>::infinity(), high = -low;
  const auto [first, last] = visible();
  for (const auto& s : series_)
    for (std::size_t i = first; i < std::min(last, s.values.size()); ++i)
      if (std::isfinite(s.values[i])) low = std::min(low, s.values[i]), high = std::max(high, s.values[i]);
  if (!(low <= high)) return std::nullopt;
  const double least = std::pow(10, -decimals_) * 4;  // do not blow up what is only rounding
  // Marks count too, unless they are so far off that they would press the lines flat: a mistyped height.
  const double reach = std::max(high - low, 100 * least), bottom = low - reach, top = high + reach;
  for (const auto& m : marks_)
    if (std::size_t(m.position) >= first && std::size_t(m.position) < last && m.value >= bottom && m.value <= top)
      low = std::min(low, m.value), high = std::max(high, m.value);
  if (high - low < least) low -= least / 2, high += least / 2;
  const double room = 0.06 * (high - low);
  return std::pair{low - room, high + room};
}

double TrackGraph::heightOf(double value, const std::pair<double, double>& r) const {
  return plot().bottom() - (value - r.first) / (r.second - r.first) * plot().height();
}

double TrackGraph::valueAt(double y) const {
  const auto r = range().value_or(std::pair{0.0, 1.0});
  return r.first + (plot().bottom() - y) / plot().height() * (r.second - r.first);
}

QString TrackGraph::heldText() const {
  if (!held_) return {};
  const auto number = [&](double v) { return (v < 0 ? "" : "+") + QString::number(v, 'f', decimals_); };
  QString text = number(held_->shown) + " " + unit_;
  const double now = series_[0].values.at(std::size_t(held_->position)) + held_->shown;
  for (const auto& mark : marks_)
    if (mark.position == held_->position)
      text += mark.name == held_->mark
                  ? ", at " + mark.name
                  : QString(", %1 from %2%3").arg(number(now - mark.value), mark.name, mark.holds ? "" : " (check)");
  return text;
}

QPointF TrackGraph::pointOf(int position) const {
  const auto r = range();
  if (!r || position < 0 || position >= int(along_.size()) || series_.empty()) return {-1, -1};
  return {pixelAt(along_[std::size_t(position)]), heightOf(series_[0].values.at(std::size_t(position)), *r)};
}

int TrackGraph::gripAt(const QPointF& at) const {
  if (!movable_) return -1;
  int best = -1;
  double nearest = kGripPixels;
  for (const int g : grips_) {
    const QPointF p = pointOf(g);
    if (p.x() < plot().left() - 1 || p.x() > plot().right() + 1) continue;
    if (const double d = std::max(std::abs(p.x() - at.x()), std::abs(p.y() - at.y())); d <= nearest) best = g, nearest = d;
  }
  return best;
}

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
  const auto pixelOf = [&](double along) { return pixelAt(along); };

  const auto shown = range();
  const std::size_t first = visible().first, last = visible().second;
  const bool small = area.width() < 20 || area.height() < 20;
  if (!shown || small) {
    p.setPen(quiet);
    p.drawText(rect().adjusted(16, 8, -16, -8), Qt::AlignCenter | Qt::TextWordWrap,
               shown ? "Make this panel larger to see the graph." : nothing_);
    return;
  }
  const double low = shown->first, high = shown->second;
  const auto y = [&](double v) { return heightOf(v, *shown); };
  const auto valuesOf = [&](std::size_t n) -> const std::vector<double>& {
    return n == 0 && !preview_.empty() ? preview_ : series_[n].values;
  };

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
  std::vector<std::size_t> order;
  for (const bool quietOnes : {true, false})
    for (std::size_t n = 0; n < series_.size(); ++n)
      if (series_[n].quiet == quietOnes) order.push_back(n);
  const auto penOf = [&](std::size_t n) {
    return series_[n].quiet ? QPen(quiet, 1.5, Qt::DashLine, Qt::FlatCap)
                            : QPen(colours[n], 2, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
  };
  for (const std::size_t n : order) {
    const auto& v = valuesOf(n);
    p.setPen(penOf(n));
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
      if (line.elementCount() > (series_[n].quiet ? 200 : 6)) drawPiece();  // dashes start again with each piece
    }
    p.drawPath(line);
  }
  p.restore();

  // Marks: where the first line should be. Filled ones hold a grip.
  const QColor green(dark ? "#3ecf6e" : "#138a3e");
  for (const auto& mark : marks_) {
    const double x = pixelOf(along_[std::size_t(mark.position)]), at = y(mark.value);
    if (x < area.left() - 1 || x > area.right() + 1) continue;
    p.setPen(QPen(green, 2));
    p.setBrush(mark.holds ? QBrush(green) : QBrush(surface));
    const bool above = at<area.top() - 1, below = at> area.bottom() + 1;
    const double edge = std::clamp(at, area.top() + 5, area.bottom() - 5);
    if (above || below)  // outside: an arrow points there
      p.drawPolygon(QPolygonF(
          QVector<QPointF>{{x, edge + (above ? -5 : 5)}, {x - 5, edge + (above ? 4 : -4)}, {x + 5, edge + (above ? 4 : -4)}}));
    else
      p.drawPolygon(QPolygonF(QVector<QPointF>{{x, at - 6}, {x + 6, at}, {x, at + 6}, {x - 6, at}}));
    p.setPen(ink);
    const double wide = m.horizontalAdvance(mark.name);
    const double left = std::clamp(x - wide / 2, area.left(), std::max(area.left(), area.right() - wide));
    // Above the mark, or below it at the top edge: beside it, the line would run through the name.
    const double under = edge - 11 - m.ascent() < area.top() ? edge + 11 + m.ascent() : edge - 11;
    p.drawText(QPointF(left, under), mark.name);
  }
  for (const int g : grips_) {
    const double x = pixelOf(along_[std::size_t(g)]), v = valuesOf(0).at(std::size_t(g));
    if (x < area.left() - 1 || x > area.right() + 1 || !std::isfinite(v)) continue;
    const bool held = held_ && held_->position == g;
    p.setPen(QPen(movable_ ? colours[0] : quiet, 2));
    p.setBrush(held ? colours[0] : surface);
    p.drawRect(QRectF(x - 4, y(v) - 4, 8, 8));
  }
  if (held_ && held_->moved) {  // above the grips and names around it
    const double x = pixelOf(along_[std::size_t(held_->position)]), v = valuesOf(0).at(std::size_t(held_->position));
    const auto text = heldText();
    QRectF box(0, 0, m.horizontalAdvance(text) + 10, m.height() + 4);
    box.moveTopLeft({x + 12 + box.width() > area.right() ? x - 12 - box.width() : x + 12,
                     std::clamp(y(v) - box.height() - 6, area.top(), std::max(area.top(), area.bottom() - box.height()))});
    p.setPen(QPen(colours[0], 1));
    p.setBrush(surface);
    p.drawRect(box);
    p.setPen(ink);
    p.drawText(box, Qt::AlignCenter, text);
  }

  // The names stand above the plot, with the values of the marked position.
  double x = area.left();
  const auto text = [&](const QString& words, const QColor& colour) {
    p.setPen(colour);
    p.drawText(QPointF(x, m.ascent() + 4), words);
    x += m.horizontalAdvance(words);
  };
  const int at = marker_.value_or(-1);
  for (std::size_t n = 0; n < series_.size(); ++n) {
    p.setPen(penOf(n));
    p.drawLine(QPointF(x, m.height() / 2 + 4), QPointF(x + 14, m.height() / 2 + 4));
    x += 19;
    text(series_[n].name, ink);
    if (at >= 0 && std::size_t(at) < valuesOf(n).size() && std::isfinite(valuesOf(n)[std::size_t(at)]))
      text(" " + QString::number(valuesOf(n)[std::size_t(at)], 'f', decimals_), ink);
    x += 18;
  }
  text(unit_, quiet);
  const QString where =
      at >= 0 ? QString("position %1, %2 %3").arg(at).arg(along_[std::size_t(at)], 0, 'f', 1).arg(alongLabel_) : alongLabel_;
  p.setPen(quiet);
  x += 12;
  if (area.right() - x > 40)
    p.drawText(QRectF(x, 4, area.right() - x, m.height()), Qt::AlignRight, m.elidedText(where, Qt::ElideRight, area.right() - x));

  if (at >= 0) {
    const double here = pixelOf(along_[std::size_t(at)]);
    if (here >= area.left() - 1 && here <= area.right() + 1) {
      p.setPen(QPen(quiet, 1));
      p.drawLine(QPointF(here, area.top()), QPointF(here, area.bottom()));
      for (std::size_t n = 0; n < series_.size(); ++n) {
        if (std::size_t(at) >= valuesOf(n).size() || !std::isfinite(valuesOf(n)[std::size_t(at)])) continue;
        if ((n == 0 || series_[n].quiet) && std::count(grips_.begin(), grips_.end(), at)) continue;  // would cover the grip
        p.setPen(QPen(surface, 2));
        p.setBrush(series_[n].quiet ? quiet : colours[n]);
        p.drawEllipse(QPointF(here, y(valuesOf(n)[std::size_t(at)])), 5, 5);
      }
    }
  }
}

void TrackGraph::mousePressEvent(QMouseEvent* event) {
  if (event->button() != Qt::LeftButton || along_.empty()) return;
  if (const int grip = gripAt(placeOf(event)); grip >= 0) {
    held_ = Held{grip, *range(), placeOf(event).y(), 0, 0, {}, false};
    setMarker(grip);
    return;
  }
  pressed_ = at_ = int(xOf(event));
  dragging_ = false;
}

void TrackGraph::moveGrip(const QPointF& to, bool fine, bool done) {
  Held& h = *held_;
  if (!h.moved) {
    if (std::abs(to.y() - h.y) <= kDragPixels) return;
    h.moved = true;
  }
  const double perPixel = (h.range.second - h.range.first) / plot().height(), was = h.shown;
  h.change += (h.y - to.y()) * perPixel * (fine ? 0.1 : 1);
  h.y = to.y();
  h.shown = h.change;
  h.mark.clear();
  double nearest = kMarkPixels * perPixel;
  const double value = series_[0].values.at(std::size_t(h.position));
  for (const auto& m : marks_)
    if (const double off = std::abs(m.value - value - h.change); !fine && m.holds && m.position == h.position && off < nearest)
      nearest = off, h.shown = m.value - value, h.mark = m.name;
  if (!done && h.shown != was) emit gripDragged(h.position, h.shown, h.mark, false);
}
void TrackGraph::mouseMoveEvent(QMouseEvent* event) {
  if (along_.empty()) return;
  if (held_) return moveGrip(placeOf(event), event->modifiers() & Qt::ShiftModifier, false);
  if (!pressed_) gripAt(placeOf(event)) >= 0 ? setCursor(Qt::SizeVerCursor) : unsetCursor();
  at_ = int(std::clamp(xOf(event), plot().left(), plot().right()));
  if (pressed_ && std::abs(at_ - *pressed_) > kDragPixels) dragging_ = true;
  setMarker(positionAt(at_));
  emit hovered(*marker_);
}
void TrackGraph::mouseReleaseEvent(QMouseEvent* event) {
  if (event->button() == Qt::LeftButton && held_) {
    moveGrip(placeOf(event), event->modifiers() & Qt::ShiftModifier, true);
    const Held h = *held_;
    if (!h.moved) held_.reset();
    h.moved ? emit gripDragged(h.position, h.shown, h.mark, true) : emit clicked(h.position);
    held_.reset();  // only now: what is shown until the change is made keeps its scale
    update();
    return;
  }
  if (event->button() != Qt::LeftButton || !pressed_) return;
  const int from = positionAt(*pressed_), to = positionAt(int(xOf(event)));
  const bool drag = dragging_;
  pressed_.reset();
  dragging_ = false;
  update();
  drag ? emit dragged(from, to) : emit clicked(to);
}
void TrackGraph::mouseDoubleClickEvent(QMouseEvent* event) {
  const int grip = gripAt(placeOf(event));
  grip >= 0 ? emit gripOpened(grip) : showAll();
}
void TrackGraph::contextMenuEvent(QContextMenuEvent* event) {
  if (!movable_ || grips_.empty() || held_) return;
  const int grip = gripAt(event->pos());
  emit menuRequested(grip >= 0 ? grip : positionAt(event->pos().x()), grip >= 0, event->globalPos());
}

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
