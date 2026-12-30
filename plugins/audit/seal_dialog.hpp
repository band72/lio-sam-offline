#pragma once
#include <QDialog>

#include "lio_sam_offline/seal.hpp"

class QLabel;
class QLineEdit;
class QListWidget;
class QPushButton;

namespace lio_sam_offline {

// Asks which files a signature file is to list, and who signs. The name, number and business are kept for the next time.
class SealDialog : public QDialog {
  Q_OBJECT
 public:
  SealDialog(const QStringList& files, const QString& surveyor, QWidget* parent = nullptr);
  void addFiles(const QStringList& files);
  Signer signer() const;
  QStringList files() const;  // with their folders
  void accept() override;

 private:
  void update();
  QListWidget* list_;
  QLineEdit *name_, *psm_, *business_, *description_;
  QLabel* missing_;
  QPushButton *remove_, *make_;
};

}  // namespace lio_sam_offline
