#pragma once
#include <string>

#include "submittal.hpp"

namespace lio_sam_offline {

inline constexpr char kSummaryHeader[] =
    "submittal,result,check_points,unmeasured_check_points,rmse_h_cm,rmse_v_cm,asprs_class_h_cm,asprs_class_v_cm,nssda_h_cm,nssda_v_cm,missing,"
    "deficiencies,map_unit,rmse_h_in_map_unit,rmse_v_in_map_unit";

// Pages that need no other files.
std::string boardReport(const Result& result);
std::string summaryHtml(const Summary& summary);
std::string summaryCsv(const Summary& summary);  // kSummaryHeader, then one line for each submittal

}  // namespace lio_sam_offline
