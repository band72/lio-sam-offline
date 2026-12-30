#pragma once
#include <QDialog>

#include "coordinates.hpp"
#include "lio_sam_offline/bag_summary.hpp"
#include "lio_sam_offline/rebuild.hpp"

class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QRadioButton;

namespace lio_sam_offline {

// Asks how many of the recording's points the rebuilt map should keep.
class RebuildDialog : public QDialog {
  Q_OBJECT
 public:
  RebuildDialog(const Map& map, const QString& recording, const BagSummary& bag, QWidget* parent = nullptr);
  RebuildOptions options() const;

 private:
  void update();
  LengthUnit unit_;
  std::size_t recorded_;
  QComboBox* usual_;
  QDoubleSpinBox* spacing_;
  QRadioButton *every_, *keyframes_;
  QLabel* about_;
};

}  // namespace lio_sam_offline
