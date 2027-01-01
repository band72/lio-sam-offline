#include "lio_sam_offline/misclosure.hpp"

#include "text_file.hpp"

namespace lio_sam_offline {

std::string ratioOf(double error, double length) {
  if (error < 0.0005 || length <= 0) return "closed";
  return format("1:%.0f", length / error);
}

std::string describe(const Misclosure& m, const LengthUnit& unit) {
  const auto amount = [&](const Eigen::Vector3d& v) { return format("%.3f %s", v.norm() / unit.meters, unit.label); };
  std::string out;
  if (m.measured())
    out = "Misclosure " + amount(m.error) + " (" + ratioOf(m.error.norm(), m.length) + ")" +
          (m.how == Misclosure::WeakMatch ? ", from a weak match." : ".");
  else if (m.how == Misclosure::NoMatch)
    out = "Misclosure not measured: the end does not look like the start.";
  if (m.corrected.isZero()) return out;
  if (!out.empty()) out += " ";
  out += amount(m.corrected) + " spread along the path";
  return out + (m.measured() ? ": " + amount(m.left()) + " left." : ".");
}

std::string describeGap(const Misclosure& m, double apart, const LengthUnit& unit) {
  if (m.how != Misclosure::ClearMatch || m.left().norm() >= 0.05 || !(apart >= 0.5)) return "";
  return format("The loop is closed. The recording ended %.2f %s from its start, so that gap in the path is real.",
                apart / unit.meters, unit.label);
}

}  // namespace lio_sam_offline
