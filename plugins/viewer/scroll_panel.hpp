#pragma once
#include <QAbstractSpinBox>
#include <QComboBox>
#include <QEvent>
#include <QScrollArea>
#include <QScrollBar>

namespace lio_sam_offline {

// A side panel that scrolls up and down when the window is too low for it, so that it never makes the window higher than
// the screen. It is always wide enough for what it holds.
class ScrollPanel : public QScrollArea {
 public:
  explicit ScrollPanel(QWidget* content) {
    setFrameShape(QFrame::NoFrame);
    setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    setWidgetResizable(true);
    setWidget(content);
    // Turning the wheel to scroll must not change a value that happens to pass under the mouse.
    for (auto* box : content->findChildren<QWidget*>())
      if (qobject_cast<QAbstractSpinBox*>(box) || qobject_cast<QComboBox*>(box)) {
        box->setFocusPolicy(Qt::StrongFocus);
        box->installEventFilter(this);
      }
  }
  QSize sizeHint() const override { return {width(widget()->sizeHint()), widget()->sizeHint().height()}; }
  QSize minimumSizeHint() const override { return {width(widget()->minimumSizeHint()), 100}; }

 protected:
  bool eventFilter(QObject* object, QEvent* event) override {
    if (event->type() == QEvent::Wheel && object != widget() && object != viewport()) {
      auto* box = qobject_cast<QWidget*>(object);
      if (box && !box->hasFocus()) return event->ignore(), true;  // goes on to the panel
    }
    if (object == widget() && event->type() == QEvent::LayoutRequest) updateGeometry();
    return QScrollArea::eventFilter(object, event);
  }

 private:
  int width(const QSize& content) const {
    return std::max(content.width(), widget()->minimumWidth()) + verticalScrollBar()->sizeHint().width();
  }
};

}  // namespace lio_sam_offline
