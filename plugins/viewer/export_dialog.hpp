#pragma once
#include <QDialog>

#include "lio_sam_offline/las.hpp"

class QCheckBox;
class QDoubleSpinBox;

namespace lio_sam_offline {

// Asks which elevations to export. `map` must outlive it.
class ExportDialog : public QDialog {
  Q_OBJECT
 public:
  explicit ExportDialog(const Map& map, QWidget* parent = nullptr);
  ElevationFilter filter() const;

 private:
  struct Row {
    QCheckBox* on;
    QDoubleSpinBox *low, *high;
  };
  std::optional<ElevationRange> range(const Row& row) const;
  Row only_, without_;
};

}  // namespace lio_sam_offline
