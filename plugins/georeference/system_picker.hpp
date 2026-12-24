#pragma once
#include <QWidget>
#include <optional>

#include "coordinates.hpp"

class QCheckBox;
class QComboBox;
class QLabel;

namespace lio_sam_offline {

struct Place {
  double latitude, longitude;
};

// A drop-down of units, for wherever they are chosen.
class UnitsBox : public QWidget {
  Q_OBJECT
 public:
  explicit UnitsBox(QWidget* parent = nullptr);
  Units units() const;
  void setUnits(Units units);  // without `changed`

 signals:
  void changed(Units units);

 private:
  QComboBox* box_;
};

// A drop-down of all coordinate systems. Typing searches names and codes. With `place`, starts with those made for it.
class SystemPicker : public QWidget {
  Q_OBJECT
 public:
  // `none` is the text of the first choice, code 0.
  SystemPicker(int epsg, const std::optional<Place>& place, const QString& none, QWidget* parent = nullptr);
  std::optional<int> epsg() const;  // nothing while the text is not one of the systems

 signals:
  void changed();

 private:
  void fill();
  void describe();
  std::optional<Place> place_;
  QString none_;
  int start_;
  QComboBox* list_;
  QCheckBox* near_;
  QLabel* about_;
};

}  // namespace lio_sam_offline
