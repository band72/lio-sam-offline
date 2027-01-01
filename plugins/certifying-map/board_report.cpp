#include "board_report.hpp"

#include <algorithm>
#include <cstdio>

#include "area.hpp"

namespace lio_sam_offline {
namespace {

std::string safe(const std::string& text) {
  std::string out;
  for (const char c : text) {
    if (c == '&')
      out += "&amp;";
    else if (c == '<')
      out += "&lt;";
    else if (c == '>')
      out += "&gt;";
    else
      out += c;
  }
  return out;
}

// For a link: what a folder's name may hold that a link may not.
std::string link(const std::string& name) {
  std::string out;
  for (const unsigned char c : name)
    if (c <= ' ' || c == '"' || c == '#' || c == '%' || c == '?' || c == '<' || c == '>') {
      char code[4];
      std::snprintf(code, sizeof code, "%%%02X", c);
      out += code;
    } else {
      out += char(c);
    }
  return out;
}

std::string cm(double meters) {
  char text[32];
  std::snprintf(text, sizeof text, "%.1f", 100 * meters);
  return text;
}

// A measured length, with its unit: centimeters for a map in meters, as the standards write them.
std::string inUnit(double meters, const LengthUnit& unit) {
  char text[32];
  std::snprintf(text, sizeof text, "%.3f", meters / unit.meters);
  return text;
}

std::string measured(double meters, const LengthUnit& unit) {
  if (unit.meters == 1) return cm(meters) + " cm";
  char text[32];
  std::snprintf(text, sizeof text, "%.3f %s", meters / unit.meters, unit.label);
  return text;
}

const char* verdictOf(const Result& r);

// As the summaries give it: a point cloud's check points are only said to be independent.
std::string resultOf(const Result& r) {
  std::string area;
  if (!r.failed() && !r.criteria.area.empty()) {
    area = "; within the approved area only";
    if (const LeftOut left = leftOut(r.verification.points); left.points > 0)
      area += " (" + std::to_string(left.points) + " points outside not counted)";
  }
  return verdictOf(r) + area + (r.fromCloud && !r.failed() ? "; independence declared, not verified" : "");
}

const char* verdictOf(const Result& r) {
  if (r.failed()) return "failed";
  if (r.verification.heightOnly) switch (r.verification.verdict) {
      case Verdict::Meets: return "meets the target (height only)";
      case Verdict::Misses: return "does not meet the target (height only)";
      case Verdict::Measured: return "measured (height only); no target given";
      case Verdict::NotVerified: return "not verified";
    }
  switch (r.verification.verdict) {
    case Verdict::Meets: return "meets the target";
    case Verdict::Misses: return "does not meet the target";
    case Verdict::Measured: return "measured; no target given";
    case Verdict::NotVerified: break;
  }
  return "not verified";
}

std::size_t missing(const Result& r) {
  return std::size_t(std::count_if(r.items.begin(), r.items.end(), [](const Item& i) { return i.found.empty(); }));
}

std::string page(const std::string& title, const std::string& body) {
  return "<!DOCTYPE html>\n<html><head><meta charset=\"utf-8\"><title>" + safe(title) +
         "</title><style>body{font:14px/1.4 sans-serif;max-width:60em;margin:2em auto;padding:0 1em;color:#111}"
         "table{border-collapse:collapse;margin:1em 0}td,th{border:1px solid #bbb;padding:3px 8px;text-align:left;"
         "vertical-align:top}.verdict{font-size:1.3em;font-weight:bold}</style></head><body>\n" +
         body + "</body></html>\n";
}

std::string row(const std::vector<std::string>& cells, const char* tag = "td") {
  std::string out = "<tr>";
  for (const auto& c : cells) out += "<" + std::string(tag) + ">" + c + "</" + tag + ">";
  return out + "</tr>\n";
}

}  // namespace

std::string boardReport(const Result& r) {
  const std::string title = "Certifying map: " + (r.project.empty() ? r.name : r.project);
  std::string out = "<h1>" + safe(title) + "</h1>\n<p>Submittal: " + safe(r.name) +
                    (r.surveyor.empty() ? "" : "<br>Surveyor: " + safe(r.surveyor)) +
                    (r.map.empty() ? "" : (r.fromCloud ? "<br>Point cloud checked: " : "<br>Map checked: ") + safe(r.map)) +
                    "<br>Criteria: ASPRS Positional Accuracy Standards, Edition 2, Version 2 (2024), and NSSDA</p>\n"
                    "<p class=verdict>Result: " +
                    verdictOf(r) + "</p>\n";
  if (!r.failed() && !r.criteria.area.empty()) {
    char share[16];
    std::snprintf(share, sizeof share, "%.0f", 100 * shareInside(r.site, r.criteria.area));
    out += std::string("<p><b>") +
           (r.verification.verdict == Verdict::Meets ? "Certified only within the outline"
                                                     : "Only the area within the outline was judged") +
           "</b> (dotted in the plan): " + r.areaSize + ", about " + share +
           "% of the ground the scan reached. The scan reaches " + std::to_string(int(100 * r.areaScanned + 0.5)) +
           "% of the outline. Nothing is said of what lies outside it.</p>\n";
    if (const LeftOut left = leftOut(r.verification.points); left.points > 0)
      out += "<p><b>" + std::to_string(left.points) +
             " check points outside it were not counted; the largest error among them is " + measured(left.worst, r.unit) +
             ".</b></p>\n";
    out += planSvg(r.site, r.criteria.area, r.verification.points);
    if (!r.fromCloud) out += "<p>survey-report.html covers the whole map, not only the approved area.</p>\n";
  }
  if (r.failed()) out += "<p>It could not be checked: " + safe(r.error) + "</p>\n";
  if (r.fromCloud)
    out +=
        "<p><b>Independence of the check points is declared by the submitter, not verified.</b> Heights are of the ground "
        "around each point. x and y are tested only at the points that certifying-map.yaml lists as building corners or "
        "poles.</p>\n";
  for (const auto& p : r.problems) out += "<p>" + safe(p) + "</p>\n";

  const Verification& v = r.verification;
  if (!r.failed() && v.check.points > 0) {
    out += "<h2>Accuracy, from " + std::to_string(v.check.points) + (r.fromCloud ? " declared" : " independent") +
           " check points</h2>\n<table>" + row({"", "Horizontal", "Vertical"}, "th");
    const bool flat = v.check.horizontals > 0, up = v.check.heights > 0;
    const auto target = [&](double t) { return t > 0 ? measured(t, r.unit) : std::string("not given"); };
    out += row({"RMSE", flat ? measured(v.check.horizontal, r.unit) : "–", up ? measured(v.check.height, r.unit) : "–"});
    out += row({"ASPRS accuracy class",
                v.classH       ? std::to_string(*v.classH) + " cm"
                : v.heightOnly ? "not tested"
                               : "not stated",
                v.classV ? std::to_string(*v.classV) + " cm" : "not stated"});
    out += row({"NSSDA, 95% confidence", flat ? measured(v.nssdaH, r.unit) : "–", up ? measured(v.nssdaV, r.unit) : "–"});
    out += row({"Target (RMSE)", target(r.criteria.targetH), target(r.criteria.targetV)}) + "</table>\n";
    if (v.classH || v.classV) {
      Accuracy stated = v.check;
      if (!v.classH) stated.horizontals = 0;
      out += asprsStatements(stated, r.criteria.surveyH, r.criteria.surveyV, r.unit);
    }
  }

  out += "<h2>Deficiencies and recommendations</h2>\n";
  if (r.failed())
    out += "<p>Resubmit with a map folder that opens in the program, or a LAS or LAZ file that can be read.</p>\n";
  else if (v.deficiencies.empty())
    out += "<p>None found in the map.</p>\n";
  else {
    out += "<table>" + row({"Deficiency", "Where", "Recommendation"}, "th");
    for (const auto& d : v.deficiencies) out += row({safe(d.what), safe(d.where), safe(d.advice)});
    out += "</table>\n";
  }

  out += "<h2>What was handed in</h2>\n<table>" + row({"Required item", "Found"}, "th");
  for (const auto& i : r.items) out += row({safe(i.name), i.found.empty() ? "<b>missing</b>" : safe(i.found)});
  out += "</table>\n<p>Imagery, certifications and statements are only looked for, not judged.</p>\n";

  if (!v.points.empty()) {
    out += "<h2>Surveyed points</h2>\n<table>" + row({"Point", "Use", "Δ east", "Δ north", "Δ height", "Note"}, "th");
    for (const auto& p : v.points) {
      const auto d = [&](int axis) {
        return p.offset && (axis < 2 ? p.hasFlat : p.hasHeight) ? measured((*p.offset)[axis], r.unit) : "–";
      };
      out += row({safe(p.name), p.check ? "check" : "control", d(0), d(1), d(2), safe(p.note)});
    }
    out += "</table>\n<p>Δ is map minus survey.</p>\n";
  }

  if (!r.made.empty()) {
    out += "<h2>Files made for review</h2>\n<ul>";
    for (const auto& f : r.made) out += "<li><a href=\"" + f + "\">" + f + "</a></li>";
    out +=
        "</ul>\n<p>These were made by the program from the map for the review; they are not part of what was handed in. The "
        "lines are only those that the points support.</p>\n";
  }
  return page(title, out);
}

std::string summaryCsv(const Summary& summary) {
  std::string out = std::string(kSummaryHeader) + "\n";
  for (const auto& r : summary.results) {
    std::string name = r.name;
    std::replace(name.begin(), name.end(), ',', ' ');
    const Verification& v = r.verification;
    const bool flat = v.check.horizontals > 0, up = v.check.heights > 0;
    out += name + "," + resultOf(r) + ",";
    if (r.failed()) {
      out += ",,,,,,,,,,,,\n";
      continue;
    }
    std::string result = std::to_string(v.check.points) + "," + std::to_string(v.unmeasured) + "," +
                         (flat ? cm(v.check.horizontal) : "") + "," + (up ? cm(v.check.height) : "") + "," +
                         (v.classH ? std::to_string(*v.classH) : "") + "," + (v.classV ? std::to_string(*v.classV) : "") + "," +
                         (flat ? cm(v.nssdaH) : "") + "," + (up ? cm(v.nssdaV) : "") + "," + std::to_string(missing(r)) + "," +
                         std::to_string(v.deficiencies.size()) + "," + r.unit.name + "," +
                         (flat ? inUnit(v.check.horizontal, r.unit) : "") + "," + (up ? inUnit(v.check.height, r.unit) : "");
    out += result + "\n";
  }
  return out;
}

std::string summaryHtml(const Summary& summary) {
  std::string out =
      "<h1>Certifying map</h1>\n<table>" +
      row({"Submittal", "Result", "Check points", "ASPRS H / V", "NSSDA 95% H / V", "Missing items", "Deficiencies"}, "th");
  for (const auto& r : summary.results) {
    const Verification& v = r.verification;
    const std::string report = "<a href=\"" + link(r.name) + "/board-report.html\">" + safe(r.name) + "</a>";
    if (r.failed()) {
      out += row({report, "failed: " + safe(r.error), "", "", "", "", ""});
      continue;
    }
    out += row(
        {report, resultOf(r),
         std::to_string(v.check.points) + (v.unmeasured ? " (" + std::to_string(v.unmeasured) + " not measured)" : ""),
         (v.classH ? std::to_string(*v.classH) + " cm" : "–") + " / " + (v.classV ? std::to_string(*v.classV) + " cm" : "–"),
         (v.check.horizontals ? measured(v.nssdaH, r.unit) : "–") + " / " + (v.check.heights ? measured(v.nssdaV, r.unit) : "–"),
         std::to_string(missing(r)), std::to_string(v.deficiencies.size())});
  }
  return page("Certifying map", out + "</table>\n");
}

}  // namespace lio_sam_offline
