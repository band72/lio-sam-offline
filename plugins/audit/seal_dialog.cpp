#include "seal_dialog.hpp"

#include <QDialogButtonBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QPushButton>
#include <QSettings>
#include <QVBoxLayout>

namespace lio_sam_offline {
namespace {

QSettings settings() { return QSettings(QSettings::IniFormat, QSettings::UserScope, "lio-sam-offline", "viewer"); }

}  // namespace

SealDialog::SealDialog(const QStringList& files, const QString& surveyor, QWidget* parent) : QDialog(parent) {
  setObjectName("sealDialog");
  setWindowTitle("Seal files");
  auto* all = new QVBoxLayout(this);
  auto* about = new QLabel(
      "Makes a signature file that lists these files with their hashes, and a page with the hash of the signature file. "
      "<b>The files are sealed only once you print that page, and sign, date and seal it by hand.</b> This is the way of Florida's "
      "Rule 5J-17.062(4); ask your board if you work elsewhere.");
  about->setWordWrap(true);
  all->addWidget(about);
  list_ = new QListWidget;
  list_->setObjectName("sealFiles");
  list_->setSelectionMode(QAbstractItemView::ExtendedSelection);
  list_->setTextElideMode(Qt::ElideLeft);
  all->addWidget(list_, 1);
  auto* row = new QHBoxLayout;
  auto* add = new QPushButton("Add files…");
  remove_ = new QPushButton("Remove from list");
  remove_->setObjectName("sealRemove");
  row->addWidget(add), row->addWidget(remove_), row->addStretch(1);
  all->addLayout(row);

  auto* form = new QFormLayout;
  QSettings kept = settings();
  const auto field = [&](const char* name, const QString& label, const QString& text, const QString& hint) {
    auto* edit = new QLineEdit(text);
    edit->setObjectName(name);
    edit->setPlaceholderText(hint);
    form->addRow(label, edit);
    connect(edit, &QLineEdit::textChanged, this, [this] { update(); });
    return edit;
  };
  name_ = field("sealName", "Surveyor and mapper", kept.value("seal/name", surveyor).toString(), "Who signs and seals");
  psm_ = field("sealPsm", "PSM number", kept.value("seal/psm").toString(), "License number");
  business_ = field("sealBusiness", "Business", kept.value("seal/business").toString(),
                    "Optional: name, certificate of authorization number, address");
  description_ =
      field("sealDescription", "Description", "", "Of the documents, brief: Topographic survey of the north dock, June 2026");
  all->addLayout(form);
  missing_ = new QLabel;
  missing_->setObjectName("sealMissing");
  all->addWidget(missing_);
  auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
  make_ = buttons->button(QDialogButtonBox::Ok);
  make_->setText("Make signature file…");
  all->addWidget(buttons);
  add->setAutoDefault(false), remove_->setAutoDefault(false);

  connect(add, &QPushButton::clicked, this,
          [this] { addFiles(QFileDialog::getOpenFileNames(this, "Choose the files to seal", {}, "All files (*)")); });
  connect(remove_, &QPushButton::clicked, this, [this] {
    qDeleteAll(list_->selectedItems());
    update();
  });
  connect(list_, &QListWidget::itemSelectionChanged, this, [this] { update(); });
  connect(buttons, &QDialogButtonBox::accepted, this, &SealDialog::accept);
  connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
  addFiles(files);
  resize(760, 480);
}

void SealDialog::addFiles(const QStringList& files) {
  const QStringList had = this->files();
  for (const auto& f : files)
    if (!had.contains(f) && QFileInfo(f).isFile()) {
      auto* item = new QListWidgetItem(f, list_);
      item->setToolTip(f);
    }
  update();
}

void SealDialog::update() {
  remove_->setEnabled(!list_->selectedItems().isEmpty());
  QStringList missing;
  if (list_->count() == 0) missing << "a file";
  if (name_->text().trimmed().isEmpty()) missing << "the surveyor's name";
  if (psm_->text().trimmed().isEmpty()) missing << "the PSM number";
  if (description_->text().trimmed().isEmpty()) missing << "a description";
  missing_->setText(missing.isEmpty() ? "" : "Still needed: " + missing.join(", "));
  make_->setEnabled(missing.isEmpty());
}

Signer SealDialog::signer() const {
  const auto text = [](const QLineEdit* e) { return e->text().trimmed().toStdString(); };
  return {text(name_), text(psm_), text(description_), text(business_)};
}

QStringList SealDialog::files() const {
  QStringList out;
  for (int i = 0; i < list_->count(); ++i) out << list_->item(i)->text();
  return out;
}

void SealDialog::accept() {
  QSettings kept = settings();
  kept.setValue("seal/name", name_->text().trimmed());
  kept.setValue("seal/psm", psm_->text().trimmed());
  kept.setValue("seal/business", business_->text().trimmed());
  QDialog::accept();
}

}  // namespace lio_sam_offline
