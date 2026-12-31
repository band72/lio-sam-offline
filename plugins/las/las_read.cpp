#include "las_read.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <lazperf/readers.hpp>
#include <stdexcept>

#include "coordinates.hpp"

namespace lio_sam_offline {
namespace {

// Little-endian, like every computer this runs on.
template <class T>
T get(const char* from) {
  T value;
  std::memcpy(&value, from, sizeof value);
  return value;
}

struct Header {
  int format = 0;
  bool compressed = false;
  std::size_t record = 0;
  std::uint64_t points = 0, at = 0;
  Eigen::Vector3d scale, offset;
  std::string wkt, geoKeys;
};

constexpr std::size_t kShortest[] = {20, 28, 26, 34, 57, 63, 30, 36, 38, 59, 67};  // of each point format

Header headerOf(std::ifstream& in, std::uint64_t size) {
  std::string h(375, '\0');
  in.read(&h[0], std::streamsize(h.size()));
  const auto read = std::size_t(in.gcount());
  in.clear();
  if (read < 227 || h.compare(0, 4, "LASF") != 0) throw std::runtime_error("this is not a LAS or LAZ file");
  const int minor = static_cast<unsigned char>(h[25]);
  if (h[24] != 1 || minor > 4) throw std::runtime_error("only LAS 1.0 to 1.4 can be read");

  Header out;
  const auto format = static_cast<unsigned char>(h[104]);
  out.compressed = (format & 0x80) != 0;
  out.format = format & 0x3F;
  out.record = get<std::uint16_t>(&h[105]);
  out.at = get<std::uint32_t>(&h[96]);
  out.points = get<std::uint32_t>(&h[107]);
  if (minor >= 4 && read >= 375 && get<std::uint64_t>(&h[247]) > 0) out.points = get<std::uint64_t>(&h[247]);
  if (out.format > 10 || out.record < kShortest[out.format]) throw std::runtime_error("its point format is not one of LAS");
  if (out.compressed && !(out.format <= 3 || (out.format >= 6 && out.format <= 8)))
    throw std::runtime_error("it is compressed with point format " + std::to_string(out.format) +
                             ", which cannot be read; only 0 to 3 and 6 to 8 can");
  for (int k = 0; k < 3; ++k) {
    out.scale[k] = get<double>(&h[131 + 8 * k]), out.offset[k] = get<double>(&h[155 + 8 * k]);
  }
  if (out.points == 0) throw std::runtime_error("it holds no points");
  if (!out.scale.allFinite() || !out.offset.allFinite() || out.at >= size) throw std::runtime_error("its header is damaged");

  // The records that name the coordinate system, before the points or, in LAS 1.4, after them.
  const auto records = [&](std::uint64_t at, std::uint32_t count, bool extended) {
    const std::size_t head = extended ? 60 : 54;
    for (std::uint32_t i = 0; i < count && at + head <= size; ++i) {
      std::string v(head, '\0');
      in.seekg(std::streamoff(at));
      in.read(&v[0], std::streamsize(head));
      const std::uint64_t length = extended ? get<std::uint64_t>(&v[20]) : get<std::uint16_t>(&v[20]);
      if (!in || length > size - at - head) break;
      const int id = get<std::uint16_t>(&v[18]);
      if (v.compare(2, 15, "LASF_Projection") == 0 && (id == 2112 || id == 34735) && length < (1u << 20)) {
        std::string data(std::size_t(length), '\0');
        in.read(&data[0], std::streamsize(length));
        (id == 2112 ? out.wkt : out.geoKeys) = data;
      }
      at += head + length;
    }
    in.clear();
  };
  records(get<std::uint16_t>(&h[94]), get<std::uint32_t>(&h[100]), false);
  if (minor >= 4 && read >= 375) records(get<std::uint64_t>(&h[235]), get<std::uint32_t>(&h[243]), true);
  return out;
}

struct Frame {
  double horizontal = 1, vertical = 1;  // metres in one of the file's units
  Units units = Units::Metres;
  std::string system, note;
  bool verticalStated = false;
};

Frame frameOf(const Header& h) {
  std::optional<SystemUnits> found;
  if (!h.wkt.empty()) found = unitsOfSystem(h.wkt.c_str());  // up to its closing zero
  if (!found && h.geoKeys.size() >= 8) {
    const auto key = [&](int wanted) {
      for (std::size_t at = 8; at + 8 <= h.geoKeys.size(); at += 8)
        if (get<std::uint16_t>(&h.geoKeys[at]) == wanted && get<std::uint16_t>(&h.geoKeys[at + 2]) == 0)
          return int(get<std::uint16_t>(&h.geoKeys[at + 6]));
      return 0;
    };
    const auto metresOf = [](int code) {
      return code == 9001 ? 1.0 : code == 9002 ? 0.3048 : code == 9003 ? kUsSurveyFoot : 0.0;
    };
    if (const int epsg = key(3072); epsg > 0 && epsg < 32767) found = unitsOfSystem("EPSG:" + std::to_string(epsg));
    if (!found && key(1024) == 2) found = SystemUnits{1, 1, true, "", false};
    if (const double unit = metresOf(key(3076)); unit > 0) {
      if (!found) found = SystemUnits{unit, unit, false, "", false};
      found->horizontal = found->vertical = unit;
    }
    // The heights may say their own unit, or name a vertical system that has one.
    if (const double unit = metresOf(key(4099)); unit > 0 && found) {
      found->vertical = unit, found->verticalStated = true;
    } else if (const int epsg = key(4096); found && epsg > 0 && epsg < 32767) {
      if (const auto up = unitsOfSystem("EPSG:" + std::to_string(epsg)); up && !up->degrees)
        found->vertical = up->vertical, found->verticalStated = true;
    }
  }
  Frame out;
  if (!found) {
    out.note = "The file states no coordinate system: its numbers are taken as metres.";
    return out;
  }
  if (found->degrees)
    throw std::runtime_error("its points are in longitude and latitude; convert it to a projected system, such as UTM, first");
  out.horizontal = found->horizontal, out.vertical = found->vertical, out.system = found->name;
  out.verticalStated = found->verticalStated;
  if (std::abs(out.horizontal - kUsSurveyFoot) < 1e-10)
    out.units = Units::UsSurveyFeet;
  else if (std::abs(out.horizontal - 1) > 1e-12)
    out.note = "The file's unit is " + std::to_string(out.horizontal) + " m, which the program does not show: it shows metres.";
  if (std::abs(out.vertical - out.horizontal) > 1e-10) {
    const auto named = [](double metres) {
      return std::abs(metres - 1) < 1e-10               ? std::string("metres")
             : std::abs(metres - kUsSurveyFoot) < 1e-10 ? std::string("US survey feet")
                                                        : "a unit of " + std::to_string(metres) + " m";
    };
    out.note += std::string(out.note.empty() ? "" : "\n") + "Heights in the file are in " + named(out.vertical) + "; shown in " +
                (out.units == Units::UsSurveyFeet ? "US survey feet." : "metres.");
  }
  return out;
}

// Each point's record in turn. Checks first that the file can hold what its header says.
template <class Take>
void eachRecord(const std::string& path, const Header& h, std::ifstream& in, const Take& take) {
  if (h.compressed) {
    in.close();
    lazperf::reader::named_file file(path);
    std::vector<char> record(std::max<std::size_t>(h.record, 67));
    for (std::uint64_t i = 0; i < h.points; ++i) {
      file.readPoint(record.data());
      take(record.data());
    }
    return;
  }
  std::vector<char> block(h.record * 100000);
  in.seekg(std::streamoff(h.at));
  for (std::uint64_t left = h.points; left > 0;) {
    const auto n = std::size_t(std::min<std::uint64_t>(left, 100000));
    in.read(block.data(), std::streamsize(n * h.record));
    if (!in) throw std::runtime_error("the file is cut short");
    for (std::size_t i = 0; i < n; ++i) take(block.data() + i * h.record);
    left -= n;
  }
}

// Opens the file, reads its header and units, and gives them to `use`. Errors name the file.
template <class Use>
void withLas(const std::string& path, const Use& use) {
  const auto fail = [&](const std::string& why) { return std::runtime_error(path + ": " + why); };
  std::error_code ec;
  const std::uint64_t size = std::filesystem::file_size(path, ec);
  std::ifstream in(path, std::ios::binary);
  if (ec || !in) throw fail("cannot be read");
  try {
    const Header h = headerOf(in, size);
    const Frame frame = frameOf(h);
    if (!h.compressed && h.points > (size - h.at) / h.record) throw std::runtime_error("the file is cut short");
    // A file packs no point into less than about a byte; a count beyond that is damage, not a large file.
    if (h.compressed && h.points > size * 64) throw std::runtime_error("its header is damaged");
    use(h, frame, in);
  } catch (const std::bad_alloc&) {
    throw fail("there is not enough memory to read it");
  } catch (const std::exception& e) {
    throw fail(e.what());
  }
}

struct Place {
  Eigen::Vector3d at;
  std::uint8_t classOfPoint;
  bool leftOut;  // noise or withheld
};
Place placeOf(const char* p, const Header& h, const Frame& frame) {
  const auto flags = static_cast<unsigned char>(p[15]);
  const bool newer = h.format >= 6;
  const std::uint8_t kind = newer ? static_cast<unsigned char>(p[16]) : flags & 0x1F;
  const bool withheld = newer ? (flags & 0x04) != 0 : (flags & 0x80) != 0;
  return {{(get<std::int32_t>(p) * h.scale.x() + h.offset.x()) * frame.horizontal,
           (get<std::int32_t>(p + 4) * h.scale.y() + h.offset.y()) * frame.horizontal,
           (get<std::int32_t>(p + 8) * h.scale.z() + h.offset.z()) * frame.vertical},
          kind,
          withheld || kind == 7 || kind == 18};
}

}  // namespace

std::array<unsigned char, 3> colorOfClass(std::uint8_t classOfPoint) {
  switch (classOfPoint) {
    case 2: return {170, 130, 90};   // ground
    case 3: return {150, 200, 110};  // low, medium and high vegetation
    case 4: return {90, 170, 70};
    case 5: return {40, 130, 50};
    case 6: return {225, 90, 60};    // building
    case 9: return {70, 140, 230};   // water
    case 17: return {230, 200, 80};  // bridge
  }
  return {150, 150, 160};
}

LasFrame lasFrame(const std::string& path) {
  LasFrame out;
  withLas(path, [&](const Header&, const Frame& frame, std::ifstream&) {
    out = {frame.horizontal, frame.vertical, frame.system, frame.note, frame.verticalStated};
  });
  return out;
}

void forEachLasPoint(const std::string& path, const std::function<void(const Eigen::Vector3d&, std::uint8_t)>& point) {
  withLas(path, [&](const Header& h, const Frame& frame, std::ifstream& in) {
    eachRecord(path, h, in, [&](const char* record) {
      if (const Place p = placeOf(record, h, frame); !p.leftOut) point(p.at, p.classOfPoint);
    });
  });
}

Map openLas(const std::string& path, std::size_t mostPoints) {
  Map map;
  withLas(path, [&](const Header& h, const Frame& frame, std::ifstream& in) {
    auto info = std::make_shared<LasInfo>();
    info->total = h.points;
    info->every = std::size_t((h.points + std::max<std::size_t>(mostPoints, 1) - 1) / std::max<std::size_t>(mostPoints, 1));
    info->system = frame.system, info->note = frame.note, info->horizontal = frame.horizontal;

    map.units = frame.units;
    map.origin = Eigen::Vector3d::Zero();  // until the first point: the header's bounds are not always right
    map.cloud.reset(new MapCloud);
    map.cloud->reserve(std::size_t(h.points / info->every + 1));

    const std::size_t rgb = h.format == 2                                      ? 20
                            : h.format == 3 || h.format == 5                   ? 28
                            : h.format == 7 || h.format == 8 || h.format == 10 ? 30
                                                                               : 0;
    std::vector<std::array<std::uint16_t, 3>> colors;
    std::uint16_t brightest = 0;
    bool sorted = false;
    std::uint64_t index = 0;
    const auto take = [&](const char* p) {
      const Place place = placeOf(p, h, frame);
      const bool kept = index++ % info->every == 0;
      if (place.leftOut) {
        ++info->noise;
        return;
      }
      if (!kept) return;
      const double x = place.at.x(), y = place.at.y();
      const std::uint8_t kind = place.classOfPoint;
      if (map.cloud->empty()) map.origin = Eigen::Vector3d(std::floor(x), std::floor(y), 0);
      pcl::PointXYZI out;
      out.x = float(x - map.origin->x());
      out.y = float(y - map.origin->y());
      out.z = float(place.at.z());
      out.intensity = float(get<std::uint16_t>(p + 12));
      map.cloud->push_back(out);
      info->classes.push_back(kind);
      sorted = sorted || kind > 1;  // 0 and 1: not sorted
      if (rgb != 0) {
        colors.push_back({get<std::uint16_t>(p + rgb), get<std::uint16_t>(p + rgb + 2), get<std::uint16_t>(p + rgb + 4)});
        for (const auto v : colors.back()) brightest = std::max(brightest, v);
      }
    };

    eachRecord(path, h, in, take);
    if (map.cloud->empty()) throw std::runtime_error("it holds nothing but noise");
    if (!sorted) info->classes.clear();
    // 16 bits by the standard; some programs write 8.
    if (brightest > 0) {
      const int shift = brightest > 255 ? 8 : 0;
      for (const auto& c : colors)
        info->colors.push_back({std::uint8_t(c[0] >> shift), std::uint8_t(c[1] >> shift), std::uint8_t(c[2] >> shift)});
    }
    map.las = std::move(info);
  });
  return map;
}

}  // namespace lio_sam_offline
