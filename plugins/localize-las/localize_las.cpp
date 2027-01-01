#include "localize_las.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <lazperf/readers.hpp>
#include <limits>
#include <stdexcept>

#include "coordinates.hpp"
#include "las_read.hpp"
#include "lio_sam_offline/audit.hpp"
#include "lio_sam_offline/landmarks.hpp"

namespace lio_sam_offline {
namespace {

namespace fs = std::filesystem;
using Eigen::Vector3d;

constexpr double kOtherFrame = 100;  // meters: points that move further are taken to be in other coordinates
constexpr double kUsFoot = 1200.0 / 3937;

// Little-endian, like every computer this runs on.
template <class T>
T get(const std::string& from, std::size_t at) {
  T value;
  std::memcpy(&value, from.data() + at, sizeof value);
  return value;
}
template <class T>
void put(std::string& to, std::size_t at, T value) {
  std::memcpy(&to[at], &value, sizeof value);
}

std::string take(std::ifstream& in, std::uint64_t at, std::uint64_t length) {
  std::string out(std::size_t(length), '\0');
  in.seekg(std::streamoff(at));
  if (length > 0) in.read(&out[0], std::streamsize(length));
  if (!in) throw std::runtime_error("the file is cut short");
  return out;
}

bool userIs(const std::string& record, const char* user) { return record.compare(2, std::strlen(user), user) == 0; }

LasLocalizeOptions checked(const std::string& in, const std::string& out, const LasLocalizeOptions& options) {
  std::string extension = fs::path(out).extension().string();
  std::transform(extension.begin(), extension.end(), extension.begin(), [](unsigned char c) { return char(std::tolower(c)); });
  if (extension != ".las") throw std::runtime_error(out + ": the new file must be a .las file; LAZ cannot be written");
  std::error_code ec;
  if (fs::equivalent(in, out, ec)) throw std::runtime_error(out + " is the file to be read: name another one");
  return options;
}

// Reads `in` and writes all of it to `out` with its points moved. With `newSystem`, the coordinate system records are left
// out and `wkt`, if not empty, put in their place.
std::uint64_t rewrite(const std::string& in, std::ofstream& out, const LasFrame& frame, const LocalizeSolution& solution,
                      bool newSystem, const std::string& wkt) {
  std::ifstream file(in, std::ios::binary);
  const std::uint64_t size = fs::file_size(in);
  const std::string start = take(file, 0, std::min<std::uint64_t>(size, 375));
  const auto headerSize = get<std::uint16_t>(start, 94);
  const auto at = get<std::uint32_t>(start, 96);
  const int minor = static_cast<unsigned char>(start[25]);
  if (headerSize < 227 || headerSize > at || at > size) throw std::runtime_error("its header is damaged");
  std::string header = take(file, 0, headerSize);
  const auto format = static_cast<unsigned char>(header[104]);
  const bool compressed = (format & 0x80) != 0;
  const std::size_t record = get<std::uint16_t>(header, 105);
  std::uint64_t count = get<std::uint32_t>(header, 107);
  const bool newer = minor >= 4 && headerSize >= 375;
  if (newer && get<std::uint64_t>(header, 247) > 0) count = get<std::uint64_t>(header, 247);

  // The records before the points.
  std::string records;
  std::uint32_t kept = 0;
  std::uint64_t next = headerSize;
  for (std::uint32_t i = 0; i < get<std::uint32_t>(header, 100) && next + 54 <= at; ++i) {
    const std::string head = take(file, next, 54);
    const std::uint64_t length = 54 + std::uint64_t(get<std::uint16_t>(head, 20));
    if (next + length > at) break;
    const bool compression = userIs(head, "laszip encoded") && get<std::uint16_t>(head, 18) == 22204;
    if (!compression && !(newSystem && userIs(head, "LASF_Projection"))) records += take(file, next, length), ++kept;
    next += length;
  }
  if (!wkt.empty()) {
    if (wkt.size() + 1 > 65535) throw std::runtime_error("the description of that coordinate system is too long for LAS");
    std::string head(54, '\0');
    head.replace(2, 15, "LASF_Projection");
    put<std::uint16_t>(head, 18, 2112);
    put<std::uint16_t>(head, 20, std::uint16_t(wkt.size() + 1));
    records += head + wkt + '\0', ++kept;
    if (newer) put<std::uint16_t>(header, 6, get<std::uint16_t>(header, 6) | 0x10);  // the system is given as WKT
  }
  const std::string gap = take(file, next, at - next);  // some writers leave bytes there
  const std::uint64_t newAt = headerSize + records.size() + gap.size();
  if (newAt > std::numeric_limits<std::uint32_t>::max()) throw std::runtime_error("its header is damaged");
  put<std::uint32_t>(header, 96, std::uint32_t(newAt));
  put<std::uint32_t>(header, 100, kept);
  header[104] = char(format & 0x3F);

  const Vector3d unit(frame.horizontal, frame.horizontal, frame.vertical);
  Vector3d scale, offset;
  for (int k = 0; k < 3; ++k) scale[k] = get<double>(header, 131 + 8 * k), offset[k] = get<double>(header, 155 + 8 * k);
  const Vector3d newOffset = solution.apply(offset.cwiseProduct(unit)).cwiseQuotient(unit).array().floor().matrix();
  for (int k = 0; k < 3; ++k) put(header, 155 + 8 * k, newOffset[k]);

  out.write(header.data(), std::streamsize(header.size()));  // written again at the end, with the bounds
  out << records << gap;
  Vector3d low = Vector3d::Constant(std::numeric_limits<double>::max()), high = -low;
  const auto move = [&](char* p) {
    std::int32_t raw[3];
    std::memcpy(raw, p, sizeof raw);
    const Vector3d was = Vector3d(raw[0], raw[1], raw[2]).cwiseProduct(scale) + offset;
    const Vector3d is = solution.apply(was.cwiseProduct(unit)).cwiseQuotient(unit);
    for (int k = 0; k < 3; ++k) {
      const double stored = std::round((is[k] - newOffset[k]) / scale[k]);
      if (!(std::abs(stored) <= std::numeric_limits<std::int32_t>::max()))
        throw std::runtime_error("the new coordinates do not fit in the file at its precision");
      raw[k] = std::int32_t(stored);
      const double written = raw[k] * scale[k] + newOffset[k];
      low[k] = std::min(low[k], written), high[k] = std::max(high[k], written);
    }
    std::memcpy(p, raw, sizeof raw);
  };
  if (compressed) {
    lazperf::reader::named_file packed(in);
    std::vector<char> buffer(std::max<std::size_t>(record, 67));
    for (std::uint64_t i = 0; i < count; ++i) {
      packed.readPoint(buffer.data());
      move(buffer.data());
      out.write(buffer.data(), std::streamsize(record));
    }
  } else {
    std::vector<char> block(record * 100000);
    file.seekg(std::streamoff(at));
    for (std::uint64_t left = count; left > 0;) {
      const auto n = std::size_t(std::min<std::uint64_t>(left, 100000));
      file.read(block.data(), std::streamsize(n * record));
      if (!file) throw std::runtime_error("the file is cut short");
      for (std::size_t i = 0; i < n; ++i) move(block.data() + i * record);
      out.write(block.data(), std::streamsize(n * record));
      left -= n;
    }
  }

  // What follows the points: in LAS 1.4, records of any length. In a compressed file only those are not about compression.
  const std::uint64_t oldEnd = compressed ? 0 : at + count * record, newEnd = newAt + count * record;
  std::uint64_t waveform = minor >= 3 && headerSize >= 235 ? get<std::uint64_t>(header, 227) : 0;
  std::uint64_t extendedAt = newer ? get<std::uint64_t>(header, 235) : 0;
  std::uint32_t extended = newer ? get<std::uint32_t>(header, 243) : 0;
  const std::uint64_t firstExtended = extended > 0 && extendedAt >= at && extendedAt <= size ? extendedAt : size;
  std::uint64_t written = newEnd;
  if (!compressed && oldEnd < firstExtended) {
    const std::string between = take(file, oldEnd, firstExtended - oldEnd);
    out << between;
    if (waveform >= oldEnd && waveform < firstExtended) waveform = waveform - oldEnd + newEnd;
    written += between.size();
  }
  if (extended > 0) {
    std::uint64_t from = firstExtended;
    std::uint32_t copied = 0;
    const std::uint64_t newExtendedAt = written;
    for (std::uint32_t i = 0; i < extended && from + 60 <= size; ++i) {
      const std::string head = take(file, from, 60);
      const auto length = get<std::uint64_t>(head, 20);
      if (length > size - from - 60) break;
      if (!(newSystem && userIs(head, "LASF_Projection"))) {
        if (from == waveform) waveform = written;
        out << take(file, from, 60 + length);
        written += 60 + length, ++copied;
      }
      from += 60 + length;
    }
    put<std::uint64_t>(header, 235, copied > 0 ? newExtendedAt : 0);
    put<std::uint32_t>(header, 243, copied);
  }
  if (waveform != 0) put<std::uint64_t>(header, 227, waveform);
  for (int k = 0; k < 3; ++k) put(header, 179 + 16 * k, high[k]), put(header, 187 + 16 * k, low[k]);
  out.seekp(0);
  out.write(header.data(), std::streamsize(header.size()));
  return count;
}

}  // namespace

LengthUnit lasUnit(const LasFrame& frame) {
  return std::abs(frame.horizontal - kUsFoot) < 1e-10 ? LengthUnit{kUsFoot, "US ft", "US survey feet"}
                                                      : LengthUnit{1, "m", "meters"};
}

std::vector<Landmark> readLasPoints(const std::string& path, const LasFrame& frame) {
  auto out = readLandmarks(path, frame.horizontal);
  for (auto& l : out)
    if (l.surveyed) l.surveyed->z() *= frame.vertical / frame.horizontal;
  return out;
}

std::vector<LocalizePoint> lasPoints(const std::vector<Landmark>& now, const std::vector<Landmark>& targets,
                                     const std::string& from, std::vector<std::string>& notes) {
  std::vector<LocalizePoint> points;
  for (const Landmark& t : targets) {
    if (!t.surveyed) continue;
    const auto s = std::find_if(now.begin(), now.end(), [&](const Landmark& o) { return o.name == t.name && o.surveyed; });
    if (s == now.end()) {
      notes.push_back(t.name + " has no place in " + from + ", so it was left out");
      continue;
    }
    const bool horizontal = t.check || correctsHorizontal(t);
    const bool height = (t.check ? t.hasHeight : correctsHeight(t)) && s->hasHeight;
    if (horizontal || height) points.push_back({t.name, *s->surveyed, *t.surveyed, horizontal, height, t.check});
  }
  return points;
}

LasLocalized localizeLas(const std::string& in, const std::string& source, const std::string& target, const std::string& out,
                         const LasLocalizeOptions& options) {
  checked(in, out, options);
  const LasFrame frame = lasFrame(in);  // also checks the file, and refuses longitude and latitude
  const LengthUnit unit = lasUnit(frame);
  const bool feet = unit.meters != 1;

  std::vector<std::string> leftOut;
  LocalizePlan plan;
  const std::vector<LocalizePoint> points =
      lasPoints(readLasPoints(source, frame), readLasPoints(target, frame), fs::path(source).filename().string(), leftOut);
  plan.solution = solveLocalization(points, options.scale, unit);
  auto& notes = plan.solution.notes;
  notes.insert(notes.end(), leftOut.begin(), leftOut.end());

  double moved = 0;
  for (const auto& p : points)
    if (!p.check && p.horizontal) moved = std::max(moved, (plan.solution.apply(p.source) - p.source).head<2>().norm());
  std::string wkt;
  if (options.epsg != 0) {
    if (!feet && std::abs(frame.horizontal - 1) > 1e-10)
      throw std::runtime_error(in + ": its unit is neither meters nor US survey feet, so no system can be named for it");
    wkt = crsWkt(options.epsg, feet ? Units::UsSurveyFeet : Units::Meters);
  }
  const bool newSystem = options.epsg != 0 || moved > kOtherFrame;
  if (newSystem && options.epsg == 0 && !frame.system.empty())
    notes.push_back("the points move so far that the file's coordinate system (" + frame.system +
                    ") no longer names where they are: it was removed. Name the new one with --epsg");
  if (newSystem && std::abs(frame.vertical - frame.horizontal) > 1e-10)
    notes.push_back("heights are in another unit than x and y, and the new file may no longer say which");

  const std::string part = out + ".part";
  LasLocalized done;
  try {
    std::ofstream file(part, std::ios::binary);
    if (!file) throw std::runtime_error(out + ": cannot be written");
    done.points = rewrite(in, file, frame, plan.solution, newSystem, wkt);
    file.close();
    if (!file) throw std::runtime_error(out + ": could not be written completely");
    fs::rename(part, out);
  } catch (...) {
    std::error_code ec;
    fs::remove(part, ec);
    throw;
  }

  done.report = describeLocalization(plan, unit);
  if (options.epsg != 0)
    done.report += "coordinate system: " + crsName(options.epsg) + " (EPSG:" + std::to_string(options.epsg) + ")\n";
  done.report += "points written: " + std::to_string(done.points) + "\n";
  for (const auto& path : {in, source, target, out}) {
    const AuditFile f = fingerprintFile(path);
    done.report += f.name + ": " + std::to_string(f.bytes) + " bytes, sha256 " + f.sha256 + "\n";
  }
  const std::string report = fs::path(out).replace_extension(".txt").string();
  std::ofstream text(report, std::ios::binary);
  text << done.report;
  if (!text) throw std::runtime_error(report + ": cannot be written");
  return done;
}

}  // namespace lio_sam_offline
