#include "help_window.hpp"

#include <QDesktopServices>
#include <QFile>
#include <QHBoxLayout>
#include <QPushButton>
#include <QScrollBar>
#include <QTextBlock>
#include <QTextBrowser>
#include <QTimer>
#include <QUrl>
#include <QVBoxLayout>

static void loadGuide() { Q_INIT_RESOURCE(guide); }  // from a static library, and not in a namespace

namespace lio_sam_offline {
namespace {

const QUrl kGuide("qrc:/docs/guide/");
constexpr const char* kProject = "https://github.com/band72/lio-sam-offline/blob/main";

// The name that GitHub gives a heading in links, as the guide uses them.
QString anchorOf(const QString& heading) {
  QString out;
  for (const QChar c : heading.trimmed().toLower())
    if (c.isLetterOrNumber() || c == '-' || c == '_')
      out += c;
    else if (c == ' ')
      out += '-';
  return out;
}

}  // namespace

HelpWindow::HelpWindow(QWidget* parent) : QDialog(parent, Qt::Window) {
  loadGuide();
  setWindowTitle("User guide");
  resize(QSize(900, 750).boundedTo(parent ? parent->window()->size() : QSize(900, 750)));
  auto* column = new QVBoxLayout(this);
  auto* row = new QHBoxLayout;
  text_ = new QTextBrowser;
  text_->setObjectName("guide");
  text_->setOpenLinks(false);
  const auto button = [&](const QString& name) {
    auto* b = new QPushButton(name);
    b->setAutoDefault(false);
    row->addWidget(b);
    return b;
  };
  connect(button("Contents"), &QPushButton::clicked, this, [this] { open("README.md"); });
  auto* back = button("Back");
  back->setEnabled(false);
  connect(back, &QPushButton::clicked, text_, &QTextBrowser::backward);
  connect(text_, &QTextBrowser::backwardAvailable, back, &QWidget::setEnabled);
  row->addStretch();
  column->addLayout(row);
  column->addWidget(text_);
  connect(text_, &QTextBrowser::anchorClicked, this, &HelpWindow::follow);
}

void HelpWindow::open(const QString& page) {
  show();
  raise();
  activateWindow();
  follow(kGuide.resolved(QUrl(page)));
}

void HelpWindow::follow(const QUrl& link) {
  const QUrl to = text_->source().isEmpty() ? link : text_->source().resolved(link);
  const bool page = to.scheme() == "qrc" && to.path().endsWith(".md") && QFile::exists(":" + to.path());
  if (!page) {  // a place in the source code, or on the internet
    QDesktopServices::openUrl(to.scheme() == "qrc" ? QUrl(kProject + to.path()) : to);
    return;
  }
  if (to.adjusted(QUrl::RemoveFragment) != text_->source().adjusted(QUrl::RemoveFragment) || !to.hasFragment())
    text_->setSource(to);
  if (to.hasFragment()) scrollTo(to.fragment());
}

void HelpWindow::scrollTo(const QString& heading) {
  for (auto b = text_->document()->begin(); b.isValid(); b = b.next()) {
    if (b.blockFormat().headingLevel() == 0 || anchorOf(b.text()) != heading) continue;
    text_->setTextCursor(QTextCursor(b));
    // Once the page has been laid out: a window that has only just opened does not know its size yet.
    QTimer::singleShot(0, text_, [this] {
      text_->verticalScrollBar()->setValue(text_->verticalScrollBar()->value() + text_->cursorRect().top());
    });
    return;
  }
}

}  // namespace lio_sam_offline
