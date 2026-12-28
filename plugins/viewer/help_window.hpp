#pragma once
#include <QWidget>
#include <vector>

class QAction;
class QLineEdit;
class QTextBrowser;
class QTreeWidget;
class QTreeWidgetItem;

namespace lio_sam_offline {

struct HelpTopic {
  const char *page, *title;  // of a file in docs/guide, without ".md"
};
struct HelpGroup {
  const char* title;
  std::vector<HelpTopic> topics;
};
// The pages of docs/guide that are built into the viewer, as the Help menu and the contents show them.
const std::vector<HelpGroup>& helpGroups();
constexpr const char* kStepByStep = "step-by-step";

// The guide, with its contents at the left. Works without the internet.
class HelpWindow : public QWidget {
  Q_OBJECT
 public:
  explicit HelpWindow(QWidget* parent = nullptr);
  // `place` is a page, or a page and a heading as in a link on GitHub: "viewer#mouse".
  void open(const QString& place);
  QString place() const { return here_.place; }
  bool atHeading() const { return found_; }  // whether the heading was there
  void search(const QString& words);         // leaves only the parts with all of them in the contents

 signals:
  void webRequested(const QUrl& url);  // a link that leads out of the guide

 private:
  struct Visit {
    QString place;
    int scrolled = 0;
  };
  void display(const Visit& visit, bool returning);
  void follow(const QUrl& link);
  void step(std::vector<Visit>& from, std::vector<Visit>& to);
  void markWord();

  QLineEdit* search_;
  QTreeWidget* contents_;
  QTextBrowser* text_;
  QAction *back_, *forward_;
  std::vector<Visit> before_, after_;
  Visit here_;
  QString page_;  // the one shown
  bool found_ = false;
};

}  // namespace lio_sam_offline
