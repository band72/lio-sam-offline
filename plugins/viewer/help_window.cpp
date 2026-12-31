#include "help_window.hpp"

#include <QAbstractTextDocumentLayout>
#include <QAction>
#include <QFile>
#include <QHBoxLayout>
#include <QLineEdit>
#include <QRegularExpression>
#include <QScrollBar>
#include <QSignalBlocker>
#include <QSplitter>
#include <QTextBlock>
#include <QTextBrowser>
#include <QTextTable>
#include <QToolBar>
#include <QTreeWidget>
#include <QUrl>
#include <QVBoxLayout>
#include <algorithm>

static void loadGuide() { Q_INIT_RESOURCE(guide); }  // must stand outside a namespace

namespace lio_sam_offline {
namespace {

constexpr int kPlace = Qt::UserRole, kWords = Qt::UserRole + 1, kFound = Qt::UserRole + 2;
constexpr const char* kOnTheWeb = "https://github.com/band72/lio-sam-offline/blob/main/docs/guide/";

QString markdown(const QString& page) {
  QFile file(":/guide/" + page + ".md");
  return file.open(QIODevice::ReadOnly) ? QString::fromUtf8(file.readAll()) : QString();
}

// The name that GitHub gives a heading in links.
QString slug(const QString& heading) {
  QString out;
  for (const QChar c : heading.trimmed().toLower()) {
    if (c == ' ') out += '-';
    if (c.isLetterOrNumber() || c == '-' || c == '_') out += c;
  }
  return out;
}

QString plain(QString text) {
  static const QRegularExpression link("\\[([^\\]]*)\\]\\([^)]*\\)"), marks("[*`]");
  return text.replace(link, "\\1").remove(marks);
}

struct Section {
  QString title, text;  // empty title: what stands before the first heading
};

std::vector<Section> sections(const QString& page) {
  std::vector<Section> out(1);
  bool code = false;
  for (const QString& line : markdown(page).split('\n')) {
    if (line.trimmed().startsWith("```")) code = !code;
    if (!code && line.startsWith("## ")) out.push_back({plain(line.mid(3)).trimmed(), {}});
    out.back().text += plain(line) + '\n';
  }
  return out;
}

QStringList wordsOf(const QString& text) {
  static const QRegularExpression space("\\s+");
  return text.toLower().split(space, Qt::SkipEmptyParts);
}

// Qt shows Markdown rather bare.
void dress(QTextDocument& doc, const QPalette& colors) {
  QColor line = colors.color(QPalette::Text), shade = line;
  line.setAlpha(70);
  shade.setAlpha(20);
  const auto each = [&](const auto& change) {
    for (QTextBlock b = doc.begin(); b.isValid(); b = b.next()) change(b, QTextCursor(b));
  };
  each([&](const QTextBlock& b, QTextCursor at) {
    QTextBlockFormat f = b.blockFormat();
    if (at.currentTable()) return;
    if (const int level = f.headingLevel()) {
      f.setTopMargin(level == 1 ? 4 : level == 2 ? 26 : 16);
      f.setBottomMargin(8);
    } else if (f.hasProperty(QTextFormat::BlockCodeFence) || f.hasProperty(QTextFormat::BlockCodeLanguage) ||
               f.nonBreakableLines()) {
      f.setBackground(shade);
      f.setLeftMargin(12);
    } else if (f.hasProperty(QTextFormat::BlockQuoteLevel)) {
      f.setBackground(shade);
      f.setLeftMargin(16);
      f.setBottomMargin(8);
    } else {
      f.setLineHeight(120, QTextBlockFormat::ProportionalHeight);
      f.setBottomMargin(b.textList() ? 3 : 8);
    }
    at.setBlockFormat(f);
  });
  for (auto* frame : doc.rootFrame()->childFrames()) {
    auto* table = qobject_cast<QTextTable*>(frame);
    if (!table) continue;
    QTextTableFormat f = table->format();
    f.setBorder(1);
    f.setBorderBrush(line);
    f.setBorderStyle(QTextFrameFormat::BorderStyle_Solid);
    f.setBorderCollapse(true);
    f.setCellSpacing(0);
    f.setCellPadding(5);
    f.setTopMargin(6);
    f.setBottomMargin(12);
    table->setFormat(f);
    for (int c = 0; c < table->columns(); ++c) {
      auto cell = table->cellAt(0, c);
      auto head = cell.format();
      head.setBackground(shade);
      cell.setFormat(head);
    }
  }
}

}  // namespace

const std::vector<HelpGroup>& helpGroups() {
  static const std::vector<HelpGroup> groups{
      {"Start here",
       {{kStepByStep, "Step-by-step guide"},
        {"example-project", "Example project"},
        {"quick-start", "Quick start"},
        {"install", "Install"}}},
      {"Making a map",
       {{"recordings", "Recordings"},
        {"sensors", "Sensors and IMU mounting"},
        {"settings", "Settings"},
        {"viewer", "The viewer"}}},
      {"Correcting it",
       {{"georeference", "Georeferencing, units and LAS"},
        {"trajectory", "Trajectory"},
        {"control-points", "Control points"},
        {"editing", "Editing the path"},
        {"localize", "Localize: the last step"}}},
      {"Results",
       {{"report", "Survey report"},
        {"audit", "Audit trail"},
        {"methodology", "Method and mathematics"},
        {"files", "Files and export"}}},
      {"Board review",
       {{"submittals", "What to submit"},
        {"submittals-files", "Making each file"},
        {"submittals-review", "How it is checked"},
        {"certifying-map", "Checking automatically"},
        {"certifying-map-example", "Example: certifying a map"}}},
      {"Reference", {{"troubleshooting", "Troubleshooting"}, {"command-line", "Command line"}, {"README", "All pages"}}},
  };
  return groups;
}

HelpWindow::HelpWindow(QWidget* parent) : QWidget(parent, Qt::Window) {
  loadGuide();
  setWindowTitle("LIO-SAM Offline Help");
  resize(1200, 760);  // wide enough for the longest equation

  auto* bar = new QToolBar;
  const auto button = [&](const char* name, const QString& text, QKeySequence::StandardKey key) {
    auto* a = bar->addAction(text);
    a->setObjectName(name);
    a->setShortcuts(key);
    return a;
  };
  back_ = button("helpBack", "Back", QKeySequence::Back);
  forward_ = button("helpForward", "Forward", QKeySequence::Forward);
  connect(back_, &QAction::triggered, this, [this] { step(before_, after_); });
  connect(forward_, &QAction::triggered, this, [this] { step(after_, before_); });
  bar->addSeparator();
  connect(button("helpSmaller", "Smaller text", QKeySequence::ZoomOut), &QAction::triggered, this, [this] { text_->zoomOut(); });
  connect(button("helpLarger", "Larger text", QKeySequence::ZoomIn), &QAction::triggered, this, [this] { text_->zoomIn(); });

  search_ = new QLineEdit;
  search_->setObjectName("helpSearch");
  search_->setPlaceholderText("Search the guide");
  search_->setClearButtonEnabled(true);
  auto* find = new QAction(this);
  find->setShortcuts(QKeySequence::Find);
  connect(find, &QAction::triggered, this, [this] { search_->setFocus(), search_->selectAll(); });
  addAction(find);

  contents_ = new QTreeWidget;
  contents_->setObjectName("helpContents");
  contents_->setHeaderHidden(true);
  for (const auto& group : helpGroups()) {
    auto* top = new QTreeWidgetItem(contents_, {group.title});
    QFont bold = top->font(0);
    bold.setBold(true);
    top->setFont(0, bold);
    top->setFlags(Qt::ItemIsEnabled);
    top->setExpanded(true);
    for (const auto& topic : group.topics) {
      auto* page = new QTreeWidgetItem(top, {topic.title});
      page->setData(0, kPlace, topic.page);
      for (const auto& s : sections(topic.page)) {
        auto* item = s.title.isEmpty() ? page : new QTreeWidgetItem(page, {s.title});
        if (item != page) item->setData(0, kPlace, QString(topic.page) + '#' + slug(s.title));
        item->setData(0, kWords, (QString(topic.title) + '\n' + s.text).toLower());
        item->setToolTip(0, item->text(0));
      }
      page->setExpanded(topic.page == QString(kStepByStep));
    }
  }

  text_ = new QTextBrowser;
  text_->setObjectName("helpText");
  text_->setOpenLinks(false);
  text_->document()->setDocumentMargin(18);

  auto* left = new QWidget;
  auto* column = new QVBoxLayout(left);
  column->setContentsMargins(0, 0, 0, 0);
  column->addWidget(search_);
  column->addWidget(contents_);
  auto* split = new QSplitter;
  split->addWidget(left);
  split->addWidget(text_);
  split->setStretchFactor(1, 1);
  split->setSizes({340, 710});
  auto* all = new QVBoxLayout(this);
  all->addWidget(bar);
  all->addWidget(split, 1);

  connect(text_, &QTextBrowser::anchorClicked, this, &HelpWindow::follow);
  connect(search_, &QLineEdit::textChanged, this, &HelpWindow::search);
  connect(search_, &QLineEdit::returnPressed, this, [this] {  // the first part found
    for (QTreeWidgetItemIterator it(contents_, QTreeWidgetItemIterator::NotHidden); *it; ++it)
      if ((*it)->data(0, kPlace).isValid() && (*it)->data(0, kFound).toBool()) return contents_->setCurrentItem(*it);
  });
  const auto go = [this](QTreeWidgetItem* item) {
    if (!item || !item->data(0, kPlace).isValid()) return;
    open(item->data(0, kPlace).toString());
    markWord();
  };
  connect(contents_, &QTreeWidget::currentItemChanged, this, go);
  connect(contents_, &QTreeWidget::itemClicked, this, go);  // also the one that is current already
  open(kStepByStep);
}

void HelpWindow::open(const QString& place) {
  if (place == here_.place) return display(here_, false);
  if (!here_.place.isEmpty()) before_.push_back({here_.place, text_->verticalScrollBar()->value()});
  after_.clear();
  display({place, 0}, false);
}

void HelpWindow::step(std::vector<Visit>& from, std::vector<Visit>& to) {
  if (from.empty()) return;
  to.push_back({here_.place, text_->verticalScrollBar()->value()});
  const Visit visit = from.back();
  from.pop_back();
  display(visit, true);
}

void HelpWindow::display(const Visit& visit, bool returning) {
  here_ = visit;
  const QString page = visit.place.section('#', 0, 0), heading = visit.place.section('#', 1);
  if (page != page_) {
    page_ = page;
    text_->setMarkdown(markdown(page).replace("](../images/", "](qrc:/images/"));
    dress(*text_->document(), palette());
  }
  found_ = heading.isEmpty();
  int down = 0;
  for (QTextBlock b = text_->document()->begin(); b.isValid() && !found_; b = b.next())
    if (b.blockFormat().headingLevel() > 0 && slug(b.text()) == heading) {
      found_ = true;
      down = int(text_->document()->documentLayout()->blockBoundingRect(b).top()) - 8;
    }
  text_->setTextCursor(QTextCursor(text_->document()));
  text_->verticalScrollBar()->setValue(returning ? visit.scrolled : down);
  back_->setEnabled(!before_.empty());
  forward_->setEnabled(!after_.empty());

  const QSignalBlocker quiet(contents_);
  QTreeWidgetItem* best = nullptr;  // a smaller heading is not in the contents: then its page
  for (QTreeWidgetItemIterator it(contents_); *it; ++it) {
    const auto of = (*it)->data(0, kPlace).toString();
    if (of == visit.place || (!best && of == page)) best = *it;
  }
  contents_->setCurrentItem(best);
}

void HelpWindow::follow(const QUrl& link) {
  if (!link.scheme().isEmpty()) return emit webRequested(link);
  const QString page = link.path().isEmpty() ? page_ : link.path().section(".md", 0, 0);
  const QString heading = link.fragment(QUrl::FullyDecoded);
  if (QFile::exists(":/guide/" + page + ".md") && (link.path().isEmpty() || link.path().endsWith(".md")))
    open(page + (heading.isEmpty() ? "" : "#" + heading));
  else
    emit webRequested(QUrl(kOnTheWeb).resolved(link));
}

void HelpWindow::search(const QString& typed) {
  if (search_->text() != typed) return search_->setText(typed);  // comes back here
  const QStringList words = wordsOf(typed);
  const auto has = [&](const QTreeWidgetItem* item) {
    const QString text = item->data(0, kWords).toString();
    return std::all_of(words.begin(), words.end(), [&](const QString& w) { return text.contains(w); });
  };
  for (int g = 0; g < contents_->topLevelItemCount(); ++g) {
    auto* group = contents_->topLevelItem(g);
    bool any = false;
    for (int p = 0; p < group->childCount(); ++p) {
      auto* page = group->child(p);
      bool below = false;
      for (int s = 0; s < page->childCount(); ++s) {
        auto* item = page->child(s);
        const bool found = has(item);
        item->setData(0, kFound, found);
        item->setHidden(!found);
        below = below || found;
      }
      const bool found = has(page);
      page->setData(0, kFound, found);
      page->setHidden(!found && !below);
      page->setExpanded(words.isEmpty() ? page->data(0, kPlace).toString() == kStepByStep : below);
      any = any || found || below;
    }
    group->setHidden(!any);
  }
}

// Shows where the first word searched for stands, from the heading on.
void HelpWindow::markWord() {
  const QStringList words = wordsOf(search_->text());
  if (words.isEmpty()) return;
  QTextCursor from(text_->document());
  const QString heading = here_.place.section('#', 1);
  for (QTextBlock b = text_->document()->begin(); b.isValid() && !heading.isEmpty(); b = b.next())
    if (b.blockFormat().headingLevel() > 0 && slug(b.text()) == heading) {
      from.setPosition(b.position());
      break;
    }
  const QTextCursor at = text_->document()->find(words.first(), from);
  if (!at.isNull()) text_->setTextCursor(at), text_->ensureCursorVisible();
}

}  // namespace lio_sam_offline
