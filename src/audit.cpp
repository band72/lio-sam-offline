#include "lio_sam_offline/audit.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>

#include "html.hpp"
#include "lio_sam_offline/bag_reader.hpp"
#include "lio_sam_offline/map_io.hpp"
#include "platform.hpp"
#include "text_file.hpp"

namespace lio_sam_offline {
namespace {

namespace fs = std::filesystem;
using Eigen::Vector3d;

// FIPS 180-4.
class Sha256 {
 public:
  void add(const void* data, std::size_t size) {
    const auto* p = static_cast<const std::uint8_t*>(data);
    length_ += size;
    if (held_ > 0) {
      const std::size_t part = std::min(size, sizeof block_ - held_);
      std::copy(p, p + part, block_ + held_);
      held_ += part, p += part, size -= part;
      if (held_ < sizeof block_) return;
      mix(block_);
      held_ = 0;
    }
    for (; size >= sizeof block_; p += sizeof block_, size -= sizeof block_) mix(p);
    std::copy(p, p + size, block_);
    held_ = size;
  }
  std::string finish() {
    const std::uint64_t bits = length_ * 8;
    const std::uint8_t one = 0x80, zero = 0;
    add(&one, 1);
    while (held_ != 56) add(&zero, 1);
    std::uint8_t end[8];
    for (int i = 0; i < 8; ++i) end[i] = std::uint8_t(bits >> (56 - 8 * i));
    add(end, 8);
    std::string out;
    for (const std::uint32_t h : state_) out += format("%08x", h);
    return out;
  }

 private:
  static std::uint32_t turn(std::uint32_t x, int n) { return x >> n | x << (32 - n); }
  void mix(const std::uint8_t* p) {
    static constexpr std::uint32_t k[64] = {
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01,
        0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc,
        0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147,
        0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
        0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116, 0x1e376c08,
        0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208,
        0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2};
    std::uint32_t w[64];
    for (int i = 0; i < 16; ++i)
      w[i] = std::uint32_t(p[4 * i]) << 24 | std::uint32_t(p[4 * i + 1]) << 16 | std::uint32_t(p[4 * i + 2]) << 8 | p[4 * i + 3];
    for (int i = 16; i < 64; ++i)
      w[i] = w[i - 16] + (turn(w[i - 15], 7) ^ turn(w[i - 15], 18) ^ w[i - 15] >> 3) + w[i - 7] +
             (turn(w[i - 2], 17) ^ turn(w[i - 2], 19) ^ w[i - 2] >> 10);
    auto [a, b, c, d, e, f, g, h] = state_;
    for (int i = 0; i < 64; ++i) {
      const std::uint32_t t1 = h + (turn(e, 6) ^ turn(e, 11) ^ turn(e, 25)) + ((e & f) ^ (~e & g)) + k[i] + w[i];
      const std::uint32_t t2 = (turn(a, 2) ^ turn(a, 13) ^ turn(a, 22)) + ((a & b) ^ (a & c) ^ (b & c));
      h = g, g = f, f = e, e = d + t1, d = c, c = b, b = a, a = t1 + t2;
    }
    const std::uint32_t add[8] = {a, b, c, d, e, f, g, h};
    for (int i = 0; i < 8; ++i) state_[i] += add[i];
  }
  std::array<std::uint32_t, 8> state_{0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
                                      0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
  std::uint8_t block_[64];
  std::size_t held_ = 0;
  std::uint64_t length_ = 0;
};

const char* const kHeading =
    "number,time_utc,step,details,reason,about,by,program,from_position,to_position,from_time_s,to_time_s,largest_horizontal_m,"
    "largest_height_m,points,files,previous_sha256,sha256";
constexpr std::size_t kCells = 18;

// A cell on one line, in quotes if it needs them.
std::string cell(const std::string& text) {
  std::string out;
  bool quotes = false;
  for (const char c : text) {
    if (c == '\n' || c == '\r' || c == '\t') {
      if (!out.empty() && out.back() != ' ') out += ' ';
      continue;
    }
    quotes = quotes || c == ',' || c == '"';
    out += c == '"' ? "\"\"" : std::string(1, c);
  }
  return quotes ? '"' + out + '"' : out;
}
std::vector<std::string> cellsOf(const std::string& line) {
  std::vector<std::string> out(1);
  bool quoted = false;
  for (std::size_t i = 0; i < line.size(); ++i) {
    const char c = line[i];
    if (c == '"' && quoted && i + 1 < line.size() && line[i + 1] == '"')
      out.back() += c, ++i;
    else if (c == '"')
      quoted = !quoted;
    else if (c == ',' && !quoted)
      out.emplace_back();
    else
      out.back() += c;
  }
  return out;
}

std::string textOf(const std::vector<AuditFile>& files) {
  std::string out;
  for (const auto& f : files) {
    std::string name = f.name;
    std::replace_if(name.begin(), name.end(), [](char c) { return c == ';' || c == '|'; }, '_');
    out += (out.empty() ? "" : "; ") + name + "|" + std::to_string(f.bytes) + "|" + f.sha256;
  }
  return out;
}
std::vector<AuditFile> filesFrom(const std::string& text) {
  std::vector<AuditFile> out;
  std::istringstream all(text);
  for (std::string one; std::getline(all, one, ';');) {
    if (!one.empty() && one[0] == ' ') one.erase(0, 1);
    const auto a = one.find('|'), b = one.rfind('|');
    if (a == std::string::npos || a == b) continue;
    out.push_back({one.substr(0, a), std::strtoull(one.c_str() + a + 1, nullptr, 10), one.substr(b + 1)});
  }
  return out;
}
std::string textOf(const std::vector<std::size_t>& numbers) {
  std::string out;
  for (const auto n : numbers) out += (out.empty() ? "" : " ") + std::to_string(n);
  return out;
}

AuditStep parse(const std::string& line) {
  auto c = cellsOf(line);
  c.resize(kCells);
  AuditStep s;
  s.number = std::strtoull(c[0].c_str(), nullptr, 10);
  s.time = c[1], s.step = c[2], s.details = c[3], s.reason = c[4];
  std::istringstream about(c[5]);
  for (std::size_t n; about >> n;) s.about.push_back(n);
  s.by = c[6], s.program = c[7], s.from = c[8], s.to = c[9], s.fromTime = c[10], s.toTime = c[11], s.horizontal = c[12],
  s.height = c[13], s.points = c[14], s.files = filesFrom(c[15]), s.previous = c[16], s.sha256 = c[17];
  return s;
}

std::string now() {
  const std::time_t t = std::time(nullptr);
  std::tm parts{};
  platform::utcTime(&t, &parts);
  char text[40];
  std::strftime(text, sizeof text, "%Y-%m-%dT%H:%M:%SZ", &parts);
  return text;
}

std::int64_t timeOf(const TrajectoryPoint& p) { return p.timeNs != 0 ? p.timeNs : std::llround(p.time * 1e9); }
std::string seconds(std::int64_t ns) { return format("%lld.%09lld", (long long)(ns / 1000000000), (long long)(ns % 1000000000)); }

std::string offsetText(const Map& map, const Landmark& l) {
  const auto off = surveyOffset(map, l);
  if (!off) return "not known";
  return format("E %+.4f N %+.4f", off->x(), off->y()) + (l.hasHeight ? format(" H %+.4f", off->z()) : "");
}

// Where the path moved between the two maps, and what that did at surveyed points.
void compare(const Map& before, const Map& after, AuditStep& s) {
  constexpr double kMoved = 1e-4, kTurned = 1e-5;  // meters, radians
  const auto &a = before.trajectory, &b = after.trajectory;
  const auto stretch = [&](std::size_t first, std::size_t last) {
    s.from = std::to_string(first), s.to = std::to_string(last);
    s.fromTime = seconds(timeOf(a[first])), s.toTime = seconds(timeOf(a[last]));
  };
  if (b.size() < a.size()) {
    std::size_t first = 0;
    while (first < b.size() && timeOf(a[first]) == timeOf(b[first])) ++first;
    stretch(first, first + (a.size() - b.size()) - 1);
  } else if (a.size() == b.size() && !a.empty() && before.origin.has_value() == after.origin.has_value()) {
    const Vector3d shift = after.origin.value_or(Vector3d::Zero()) - before.origin.value_or(Vector3d::Zero());
    std::size_t first = a.size(), last = 0;
    double flat = 0, up = 0;
    for (std::size_t k = 0; k < a.size(); ++k) {
      const Vector3d move = b[k].position - a[k].position + shift;
      const double turn =
          Eigen::AngleAxisd(Eigen::Matrix3d(a[k].transform().linear().transpose() * b[k].transform().linear())).angle();
      if (move.norm() <= kMoved && std::abs(turn) <= kTurned) continue;
      first = std::min(first, k), last = k;
      flat = std::max(flat, move.head<2>().norm());
      if (std::abs(move.z()) > std::abs(up)) up = move.z();
    }
    if (first > last) return;
    stretch(first, last);
    s.horizontal = format("%.4f", flat), s.height = format("%+.4f", up);
  } else {
    return;  // it now has other coordinates, or is another path
  }
  for (const auto& l : before.landmarks) {
    const auto same =
        std::find_if(after.landmarks.begin(), after.landmarks.end(), [&](const Landmark& o) { return o.name == l.name; });
    if (!l.surveyed || l.seen.empty() || same == after.landmarks.end()) continue;
    const std::string was = offsetText(before, l), is = offsetText(after, *same);
    if (was != is) s.points += (s.points.empty() ? "" : "; ") + l.name + " (" + useOf(l) + "): " + was + " -> " + is;
  }
}

void append(AuditTrail& trail, AuditStep s, const std::string& name) {
  s.number = trail.lines.size() + 1;
  s.previous = trail.empty() ? "" : trail.fingerprint();
  const std::string login = platform::loginName();
  const std::string cells[] = {std::to_string(s.number),
                               now(),
                               s.step,
                               s.details,
                               s.reason,
                               textOf(s.about),
                               name.empty() ? login : name + " (" + login + ")",
                               programVersion(),
                               s.from,
                               s.to,
                               s.fromTime,
                               s.toTime,
                               s.horizontal,
                               s.height,
                               s.points,
                               textOf(s.files),
                               s.previous};
  std::string line;
  for (const auto& c : cells) line += (&c == cells ? "" : ",") + cell(c);
  trail.lines.push_back(line + "," + sha256(line));
}

std::string surveyText(const Landmark& l) {
  if (!l.surveyed) return "no surveyed coordinates";
  return format("surveyed at E %.4f N %.4f", l.surveyed->x(), l.surveyed->y()) +
         (l.hasHeight ? format(" H %.4f", l.surveyed->z()) : ", no height") + ", as " + useOf(l);
}
std::string seenText(const Map& map, const Sighting& s) {
  const Vector3d at = positionOf(map, s) + map.origin.value_or(Vector3d::Zero());
  return format("in the map at %.3f, %.3f, %.3f, seen from position %zu", at.x(), at.y(), at.z(), s.keyframe);
}

}  // namespace

std::string sha256(const std::string& text) {
  Sha256 hash;
  hash.add(text.data(), text.size());
  return hash.finish();
}

AuditFile fingerprintFile(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) throw std::runtime_error(path + ": could not be read");
  AuditFile out{fs::path(path).filename().string(), 0, ""};
  Sha256 hash;
  std::vector<char> part(1 << 20);
  while (in.read(part.data(), std::streamsize(part.size())), in.gcount() > 0) {
    hash.add(part.data(), std::size_t(in.gcount()));
    out.bytes += std::uint64_t(in.gcount());
  }
  if (in.bad()) throw std::runtime_error(path + ": could not be read");
  out.sha256 = hash.finish();
  return out;
}

std::vector<AuditFile> fingerprint(const std::string& path) {
  std::vector<fs::path> files;
  if (!fs::is_directory(path)) {
    const std::string end = fs::path(path).extension().string();
    if (end != ".bag" && end != ".db3" && end != ".mcap") return {fingerprintFile(path)};
    std::vector<AuditFile> out;
    for (const auto& f : recordingFiles(path)) out.push_back(fingerprintFile(f));
    return out;
  }
  for (const auto& e : fs::directory_iterator(path))
    if (e.is_regular_file()) files.push_back(e.path());
  std::sort(files.begin(), files.end());
  std::vector<AuditFile> out;
  for (const auto& f : files) out.push_back(fingerprintFile(f.string()));
  return out;
}

bool isByHand(const AuditStep& s) { return s.step == "edit" || s.step == "heights" || s.step == "smooth" || s.step == "delete"; }

std::string titleOf(const AuditStep& s) {
  static const std::map<std::string, std::string> titles = {{"start", "Trail begins"},
                                                            {"run", "Mapping run"},
                                                            {"rebuild", "Points rebuilt"},
                                                            {"gps", "Placed by GPS"},
                                                            {"landmarks", "Landmarks changed"},
                                                            {"clean", "Map cleaned"},
                                                            {"merge", "Maps merged"},
                                                            {"adjust", "Adjust map"},
                                                            {"move-whole", "Whole map moved to control"},
                                                            {"localize", "Localized"},
                                                            {"reference", "Corrected to a reference"},
                                                            {"edit", "Path moved by hand"},
                                                            {"heights", "Heights changed by hand"},
                                                            {"smooth", "Path smoothed by hand"},
                                                            {"delete", "Part of the path deleted by hand"},
                                                            {"insert", "Node inserted"},
                                                            {"remove-node", "Inserted node removed"},
                                                            {"undo", "Undone"},
                                                            {"reset", "Reset to the map as opened"},
                                                            {"system", "Coordinate system named"},
                                                            {"units", "Units changed"},
                                                            {"reason", "Reason given"},
                                                            {"outside", "Changed outside the program"},
                                                            {"export", "Exported"},
                                                            {"seal", "Signature file made"},
                                                            {"save", "Saved"}};
  const auto it = titles.find(s.step);
  return it == titles.end() ? s.step : it->second;
}

std::vector<AuditStep> AuditTrail::steps() const {
  std::vector<AuditStep> out;
  for (const auto& l : lines) out.push_back(parse(l));
  return out;
}
std::string AuditTrail::fingerprint() const { return lines.empty() ? "" : parse(lines.back()).sha256; }

void record(AuditTrail& trail, const AuditNote& note, const Map* before, const Map* after) {
  if (trail.empty() && note.step != "run" && note.step != "start") {
    AuditStep start;
    start.step = "start";
    start.details = "This map had no audit trail. What was done to it before is not known";
    append(trail, start, note.by);
  }
  AuditStep s;
  s.step = note.step, s.details = note.details, s.reason = note.reason, s.files = note.files, s.about = note.about;
  if (before && after) compare(*before, *after, s);
  append(trail, s, note.by);
}

std::string describeLandmarkChange(const Map& before, const Map& after) {
  const auto find = [](const Map& m, const std::string& name) -> const Landmark* {
    for (const auto& l : m.landmarks)
      if (l.name == name) return &l;
    return nullptr;
  };
  std::string out;
  const auto say = [&](const std::string& text) { out += (out.empty() ? "" : ". ") + text; };
  for (const auto& l : after.landmarks) {
    const Landmark* was = find(before, l.name);
    if (!was) {
      std::string text = "Added " + l.name + ", " + surveyText(l);
      for (const auto& s : l.seen) text += ", " + seenText(after, s);
      say(text);
      continue;
    }
    if (surveyText(*was) != surveyText(l)) say(l.name + ": from " + surveyText(*was) + " to " + surveyText(l));
    for (std::size_t i = was->seen.size(); i < l.seen.size(); ++i)
      say("Placed " + l.name + " again, " + seenText(after, l.seen[i]));
    if (l.seen.size() < was->seen.size())
      say(l.name + ": " + std::to_string(was->seen.size() - l.seen.size()) + " of its places in the map removed");
  }
  for (const auto& l : before.landmarks)
    if (!find(after, l.name)) {
      std::string text = "Removed " + l.name + ", " + surveyText(l) + ", placed " + std::to_string(l.seen.size()) + " times";
      if (surveyOffset(before, l)) text += ", error " + offsetText(before, l);
      say(text);
    }
  return out.empty() ? "Nothing that the trail records" : out;
}

std::vector<std::size_t> withoutReason(const AuditTrail& trail) {
  std::vector<std::size_t> out;
  for (const auto& s : trail.steps()) {
    if (isByHand(s) && s.reason.empty()) out.push_back(s.number);
    if (s.step == "undo" || s.step == "reason")
      for (const auto n : s.about) out.erase(std::remove(out.begin(), out.end(), n), out.end());
  }
  return out;
}

std::vector<std::string> checkTrail(const AuditTrail& trail) {
  std::vector<std::string> out;
  std::string previous;
  for (std::size_t i = 0; i < trail.lines.size(); ++i) {
    const std::string& line = trail.lines[i];
    const AuditStep s = parse(line);
    const std::string step = "Step " + std::to_string(i + 1);
    const auto end = line.rfind(',');
    if (cellsOf(line).size() != kCells || sha256(line.substr(0, end)) != s.sha256)
      out.push_back(step + " of the audit trail was changed after it was written.");
    else if (s.previous != previous || s.number != i + 1)
      out.push_back(step + " of the audit trail does not follow the one before it: steps were changed, added or removed there.");
    previous = s.sha256;
  }
  return out;
}

std::vector<std::string> checkFiles(const AuditTrail& trail, const std::string& folder) {
  const auto steps = trail.steps();
  const auto save = std::find_if(steps.rbegin(), steps.rend(), [](const AuditStep& s) { return s.step == "save"; });
  if (save == steps.rend()) return {};
  std::vector<std::string> out;
  std::set<std::string> known;
  const std::string when = " since it was saved in step " + std::to_string(save->number) + ".";
  for (const auto& f : save->files) {
    known.insert(f.name);
    const fs::path at = fs::path(folder) / f.name;
    if (!fs::exists(at))
      out.push_back(f.name + " was removed" + when);
    else if (fs::file_size(at) != f.bytes || fingerprintFile(at.string()).sha256 != f.sha256)
      out.push_back(f.name + " was changed" + when);
  }
  for (const auto& name : mapFiles())
    if (!known.count(name) && fs::exists(fs::path(folder) / name)) out.push_back(name + " was added" + when);
  return out;
}

std::size_t stepWith(const AuditTrail& trail, const std::string& fingerprint) {
  for (const auto& s : trail.steps())
    if (s.sha256 == fingerprint) return s.number;
  return 0;
}

AuditTrail readTrail(const std::string& folder) {
  AuditTrail out;
  const fs::path path = fs::path(folder) / kAuditFile;
  if (!fs::exists(path)) return out;
  std::ifstream in(path, std::ios::binary);  // as it is: any change must show
  if (!in) throw std::runtime_error(path.string() + ": could not be read");
  bool first = true;
  for (std::string line; std::getline(in, line); first = false)
    if (!(first && line.rfind("number,", 0) == 0)) out.lines.push_back(line);
  return out;
}

void writeTrail(const AuditTrail& trail, const std::string& path) {
  std::string text = std::string(kHeading) + "\n";
  for (const auto& l : trail.lines) text += l + "\n";
  writeFile(path, text);
}

std::string addToFolder(const AuditTrail& trail, const std::string& folder) {
  try {
    const AuditTrail there = readTrail(folder);
    if (there.empty()) return "the map in its folder has no audit trail yet";
    if (there.lines.size() > trail.lines.size() || !std::equal(there.lines.begin(), there.lines.end(), trail.lines.begin()))
      return "the audit trail in the map's folder has other steps by now";
    writeTrail(trail, (fs::path(folder) / kAuditFile).string());
    return "";
  } catch (const std::exception& e) {
    return e.what();
  }
}

void recordForeignSteps(AuditTrail& trail, const std::string& folder) {
  const AuditTrail there = readTrail(folder);
  std::size_t same = 0;
  while (same < std::min(there.lines.size(), trail.lines.size()) && there.lines[same] == trail.lines[same]) ++same;
  if (same == there.lines.size()) return;
  AuditNote note;
  note.step = "outside";
  note.details = "The audit trail in the folder had steps that this one does not have:";
  for (const auto& s : there.steps()) {
    if (s.number <= same) continue;
    note.details +=
        " " + std::to_string(s.number) + " " + titleOf(s) + " (" + s.time + (s.details.empty() ? "" : ", " + s.details) + ").";
    if (s.step == "export" || s.step == "seal") note.files.insert(note.files.end(), s.files.begin(), s.files.end());
  }
  note.details += " Its fingerprint was " + there.fingerprint();
  record(trail, note);
}

std::string moveIn(const std::string& meters, const LengthUnit& unit) {
  if (unit.meters == 1) return meters;
  char* end = nullptr;
  const double value = std::strtod(meters.c_str(), &end);
  if (end == meters.c_str()) return meters;
  char text[48];
  std::snprintf(text, sizeof text, !meters.empty() && meters[0] == '+' ? "%+.4f" : "%.4f", value / unit.meters);
  return text;
}

std::string auditReport(const AuditTrail& trail, const std::string& map, const std::vector<std::string>& problems,
                        bool filesChecked, const LengthUnit& unit) {
  const auto steps = trail.steps();
  if (steps.empty()) throw std::runtime_error("this map has no audit trail");
  std::map<std::size_t, std::string> undone, reasons;
  for (const auto& s : steps)
    for (const auto n : s.about) {
      if (s.step == "undo") undone[n] = std::to_string(s.number);
      if (s.step == "reason")
        reasons[n] += (reasons[n].empty() ? "" : "<br>") + safe(s.reason) + " (given in step " + std::to_string(s.number) + ")";
    }
  const auto table = [](const std::vector<std::string>& head, const std::vector<std::vector<std::string>>& rows) {
    std::string out = "<table class=audit><thead><tr>";
    for (const auto& h : head) out += "<th>" + h + "</th>";
    out += "</tr></thead><tbody>\n";
    for (const auto& row : rows) {
      out += "<tr>";
      for (const auto& c : row) out += "<td>" + c + "</td>";
      out += "</tr>\n";
    }
    return out + "</tbody></table>\n";
  };
  const auto when = [](const AuditStep& s) {
    std::string t = s.time;
    std::replace(t.begin(), t.end(), 'T', ' ');
    if (!t.empty() && t.back() == 'Z') t.back() = ' ', t += "UTC";
    return safe(t);
  };
  const auto where = [&unit](const AuditStep& s) {
    if (s.from.empty()) return std::string();
    std::string out =
        "Positions " + safe(s.from) + " to " + safe(s.to) + ", recorded " + safe(s.fromTime) + " to " + safe(s.toTime) + " s";
    if (!s.horizontal.empty())
      out += "; at most " + safe(moveIn(s.horizontal, unit)) + " " + unit.label + " horizontally, " +
             safe(moveIn(s.height, unit)) + " " + unit.label + " in height";
    return out;
  };
  const auto reasonOf = [&](const AuditStep& s) {
    std::string out = safe(s.reason);
    if (const auto r = reasons.find(s.number); r != reasons.end()) out += (out.empty() ? "" : "<br>") + r->second;
    return out;
  };

  std::string out =
      "<!DOCTYPE html>\n<html lang=en><head><meta charset=utf-8><meta name=viewport content='width=device-width'><title>Audit trail" +
      (map.empty() ? "" : ": " + safe(map)) + "</title><style>" + kStyle +
      ".audit td,.audit th{text-align:left;vertical-align:top}.audit{font-size:12px}.audit td:nth-child(2){min-width:130px}code{overflow-wrap:anywhere;font-size:11px}"
      "</style></head><body>\n<h1>Audit trail</h1>\n";
  out += facts({{"Map", safe(map)},
                {"Steps", std::to_string(steps.size())},
                {"First step", when(steps.front())},
                {"Last step", when(steps.back())},
                {"Written", safe(now()) + ", " + safe(programVersion())},
                {"Fingerprint of the last step", "<code>" + safe(trail.fingerprint()) + "</code>"}});
  out +=
      "<p>What was done to the map, in order. Each entry states its unit. Times are those of the clock of the computer used.</p>\n";

  out += "<h2>Check</h2>\n";
  if (problems.empty())
    out += std::string("<p>The chain of hashes is whole") +
           (filesChecked ? ", and the files of the map are those that the program saved last."
                         : ". The files of the map were not checked.") +
           "</p>\n";
  for (const auto& p : problems) out += "<p class=warn>" + safe(p) + "</p>\n";
  for (const auto& s : steps)
    if (s.step == "outside" || s.step == "start")
      out += "<p class=warn>Step " + std::to_string(s.number) + ": " + safe(s.details) + "</p>\n";
  if (!filesChecked && !problems.empty()) out += "<p class=note>The files of the map were not checked.</p>\n";

  std::vector<std::vector<std::string>> rows;
  for (const auto& s : steps) {
    if (!isByHand(s)) continue;
    const auto u = undone.find(s.number);
    const std::string why = reasonOf(s);
    rows.push_back({std::to_string(s.number), when(s) + "<br>" + safe(s.by),
                    safe(titleOf(s)) + (u != undone.end() ? " <b>(undone in step " + u->second + ")</b>" : "") + "<br>" +
                        safe(s.details) + "<br>" + where(s),
                    s.points.empty() ? "None moved" : safe(s.points),
                    !why.empty()        ? why
                    : u != undone.end() ? ""
                                        : "<b>No reason was given</b>"});
  }
  out += "<h2>Edits by hand</h2>\n";
  if (rows.empty())
    out += "<p>None are recorded.</p>\n";
  else
    out +=
        "<p>Here the operator decided where the path goes, not a measurement. Errors are map minus survey, before and after the "
        "edit. A check point that is listed here was already placed when the path was moved under it.</p>\n" +
        table({"Step", "When, who", "What", "Surveyed points", "Reason"}, rows);

  rows.clear();
  for (const auto& s : steps)
    if (s.step == "export" || s.step == "seal")
      for (const auto& f : s.files)
        rows.push_back({std::to_string(s.number), when(s) + "<br>" + safe(titleOf(s)), safe(f.name), std::to_string(f.bytes),
                        "<code>" + safe(f.sha256) + "</code>"});
  if (!rows.empty())
    out +=
        "<h2>Files exported and sealed</h2>\n<p>As they were when they were written or sealed. A file is still that one if its "
        "SHA-256 is the same.</p>\n" +
        table({"Step", "When", "File", "Bytes", "SHA-256"}, rows);

  rows.clear();
  for (const auto& s : steps)
    if (s.step != "save" && s.step != "export" && s.step != "seal")
      for (const auto& f : s.files)
        rows.push_back({std::to_string(s.number), safe(titleOf(s)), safe(f.name), std::to_string(f.bytes),
                        "<code>" + safe(f.sha256) + "</code>"});
  const auto save = std::find_if(steps.rbegin(), steps.rend(), [](const AuditStep& s) { return s.step == "save"; });
  if (save != steps.rend())
    for (const auto& f : save->files)
      rows.push_back({std::to_string(save->number), "Saved last", safe(f.name), std::to_string(f.bytes),
                      "<code>" + safe(f.sha256) + "</code>"});
  if (!rows.empty())
    out += "<h2>Files read, and files of the map</h2>\n" + table({"Step", "For", "File", "Bytes", "SHA-256"}, rows);

  rows.clear();
  for (const auto& s : steps) {
    std::string what = "<b>" + safe(titleOf(s)) + "</b>";
    if (!s.about.empty()) what += ": step " + textOf(s.about);
    if (const auto u = undone.find(s.number); u != undone.end()) what += " (undone in step " + u->second + ")";
    for (const auto& part : {safe(s.details), where(s), safe(s.points)})
      if (!part.empty()) what += "<br>" + part;
    if (const auto why = s.step == "reason" ? safe(s.reason) : reasonOf(s); !why.empty())
      what += "<br><i>Reason: " + why + "</i>";
    what += "<br><code>" + safe(s.sha256) + "</code>";
    rows.push_back({std::to_string(s.number), when(s) + "<br>" + safe(s.by) + "<br>" + safe(s.program), what});
  }
  out += "<h2>Every step</h2>\n" + table({"Step", "When, who, version", "What, and the SHA-256 of the step"}, rows);

  out +=
      "<h2>What this shows, and what it does not</h2>\n<ul>\n"
      "<li>Each line of <code>audit-trail.csv</code> ends in the SHA-256 of what is before the last comma, which includes the hash of "
      "the line before. Any program that can compute SHA-256 can check this.</li>\n"
      "<li>So a change in the middle shows. That steps were cut off at the end, or that the whole trail was written anew, shows only if "
      "a fingerprint was also kept elsewhere at the time, for example in the survey report, and is compared with this trail.</li>\n"
      "<li>Names are those of the login, or were typed in. Reasons are what the operator wrote. The program cannot check either, nor the "
      "clock of the computer.</li>\n"
      "<li>Only what was done with this program is recorded. Work that was never saved is not.</li>\n</ul>\n</body></html>\n";
  return out;
}

void exportTrail(const AuditTrail& trail, const std::string& map, const std::vector<std::string>& problems, bool filesChecked,
                 const std::string& path, const LengthUnit& unit) {
  if (trail.empty()) throw std::runtime_error("this map has no audit trail");
  std::string end = fs::path(path).extension().string();
  std::transform(end.begin(), end.end(), end.begin(), [](unsigned char c) { return char(std::tolower(c)); });
  if (end == ".csv") return writeTrail(trail, path);
  writeFile(path, auditReport(trail, map, problems, filesChecked, unit));
}

std::string programVersion() {
  const std::string revision = LIO_SAM_REVISION;
  return "lio-sam-offline " LIO_SAM_VERSION + (revision.empty() ? "" : " (" + revision + ")");
}

}  // namespace lio_sam_offline
