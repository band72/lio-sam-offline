#pragma once
#include <string>

namespace lio_sam_offline {

// The unit of coordinates and lengths that people see: on screen, in files for other programs and in reports.
// Inside the program, and in map folders, everything is in metres.
enum class Units { System, Metres, UsSurveyFeet };  // System: that of the coordinate system, or metres without one

constexpr double kUsSurveyFoot = 1200.0 / 3937;  // metres, by definition

// "system", "metres" or "us-survey-feet". Throws std::runtime_error for anything else.
Units unitsFrom(const std::string& text);
const char* textOf(Units units);

}  // namespace lio_sam_offline
