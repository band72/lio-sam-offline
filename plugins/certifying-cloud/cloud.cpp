#include "cloud.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <map>
#include <set>

#include "area.hpp"
#include "las_read.hpp"
#include "snap_landmark.hpp"

namespace lio_sam_offline {
namespace {

using V = Eigen::Vector3d;

constexpr double kAround = 6.5;  // meters kept around a surveyed point: as far as a corner is looked for
constexpr double kBeside = 0.5;  // how far from its surveyed place a corner or pole may be
// Points kept for one surveyed point, and for all of them together; beyond, every second one is dropped.
constexpr std::size_t kMost = 300'000, kLeast = 20'000, kAll = 10'000'000;
constexpr double kAgree = 0.05;      // meters: how far apart the ground of two files may be
constexpr double kOneSpot = 1.0;     // meters: check points surveyed closer together than this test one spot
constexpr double kAbove = 1.0;       // meters: unsorted ground this far above the low ground around is not ground
constexpr std::size_t kSpread = 20;  // check points with a height that a pass needs

// What the files hold around one surveyed point. Places are from its x and y; z is the height itself.
struct Near {
  std::vector<Eigen::Vector3f> at;
  std::vector<std::uint8_t> classes;
  std::vector<std::uint16_t> files;  // which file each came from
  std::size_t every = 1, seen = 0, most = kMost;
  void add(const V& p, std::uint8_t cls, std::uint16_t file) {
    if (seen++ % every != 0) return;
    at.push_back(p.cast<float>()), classes.push_back(cls), files.push_back(file);
    if (at.size() < most) return;
    for (std::size_t i = 0; 2 * i < at.size(); ++i) at[i] = at[2 * i], classes[i] = classes[2 * i], files[i] = files[2 * i];
    at.resize((at.size() + 1) / 2), classes.resize(at.size()), files.resize(at.size());
    every *= 2;
  }
};

// A plane z = a x + b y + c through these points, given as (a, b, c), leaving out what lies off it. Nothing unless at least 5
// remain and lie on three sides of the middle.
std::optional<Eigen::Vector3d> planeAt(std::vector<Eigen::Vector3f> points) {
  Eigen::Vector3d plane;
  for (int round = 0; round < 8; ++round) {
    if (points.size() < 5) return std::nullopt;
    Eigen::Matrix3d a = Eigen::Matrix3d::Zero();
    Eigen::Vector3d b = Eigen::Vector3d::Zero();
    for (const auto& p : points) {
      const Eigen::Vector3d row(p.x(), p.y(), 1);
      a += row * row.transpose(), b += row * double(p.z());
    }
    plane = a.ldlt().solve(b);
    const auto off = [&](const Eigen::Vector3f& p) { return p.z() - (plane.x() * p.x() + plane.y() * p.y() + plane.z()); };
    double squares = 0;
    for (const auto& p : points) squares += off(p) * off(p);
    const double limit = std::max(0.05, 2.0 * std::sqrt(squares / double(points.size())));
    const std::size_t before = points.size();
    points.erase(std::remove_if(points.begin(), points.end(), [&](const auto& p) { return std::abs(off(p)) > limit; }),
                 points.end());
    if (points.size() == before) break;
  }
  if (points.size() < 5 || !plane.allFinite()) return std::nullopt;
  bool side[4] = {};
  for (const auto& p : points) side[(p.x() > 0) + 2 * (p.y() > 0)] = true;
  if (std::count(side, side + 4, true) < 3) return std::nullopt;
  return plane;
}

std::pair<int, int> cellOf(const Eigen::Vector3f& p) {  // 0.25 m
  return {int(std::floor(p.x() / 0.25f)), int(std::floor(p.y() / 0.25f))};
}

bool leftOut(std::uint8_t cls) {  // vegetation, building, water, bridge
  return (cls >= 3 && cls <= 6) || cls == 9 || cls == 17;
}

// The height of the low ground around (0, 0): a tenth of the meter squares within reach are lower. `file`: only that one,
// if not negative.
std::optional<double> lowGround(const Near& near, int file) {
  std::map<std::pair<int, int>, float> lowest;
  for (std::size_t i = 0; i < near.at.size(); ++i) {
    const auto& p = near.at[i];
    if (leftOut(near.classes[i]) || (file >= 0 && near.files[i] != file)) continue;
    const auto [it, first] = lowest.try_emplace({int(std::floor(p.x())), int(std::floor(p.y()))}, p.z());
    if (!first) it->second = std::min(it->second, p.z());
  }
  std::vector<float> heights;
  for (const auto& [cell, z] : lowest) heights.push_back(z);
  if (heights.empty()) return std::nullopt;
  std::nth_element(heights.begin(), heights.begin() + std::ptrdiff_t(heights.size() / 10), heights.end());
  return heights[heights.size() / 10];
}

// The ground at (0, 0) as the lowest surface, for a file that does not sort out its ground.
std::optional<double> lowestSurface(const Near& near, int file, double reach) {
  std::vector<Eigen::Vector3f> eligible;
  std::map<std::pair<int, int>, Eigen::Vector3f> lowest;  // in cells of 0.25 m
  for (std::size_t i = 0; i < near.at.size(); ++i) {
    const auto& p = near.at[i];
    if (p.head<2>().norm() > reach || leftOut(near.classes[i]) || (file >= 0 && near.files[i] != file)) continue;
    eligible.push_back(p);
    const auto [it, first] = lowest.try_emplace(cellOf(p), p);
    if (!first && p.z() < it->second.z()) it->second = p;
  }
  std::vector<float> heights;
  for (const auto& [cell, p] : lowest) heights.push_back(p.z());
  if (heights.size() < 5) return std::nullopt;
  std::nth_element(heights.begin(), heights.begin() + std::ptrdiff_t(heights.size() / 4), heights.end());
  // Far above the lower quarter is not ground: a roof or a car. The rest allows for a slope.
  const double highest = heights[heights.size() / 4] + 0.2 + 0.3 * reach;
  std::vector<Eigen::Vector3f> low;
  for (const auto& [cell, p] : lowest)
    if (p.z() <= highest) low.push_back(p);
  auto plane = planeAt(std::move(low));
  // The lowest points lie below the ground by the scanner's noise: fit again through all that is near that level.
  for (int round = 0; round < 2 && plane; ++round) {
    const auto above = [&](const Eigen::Vector3f& p) { return p.z() - (plane->x() * p.x() + plane->y() * p.y() + plane->z()); };
    // Where something rises from the ground, as a wall does, its foot is not ground. A roof or treetop leaves a gap.
    std::set<std::pair<int, int>> rising;
    for (const auto& p : eligible)
      if (const double up = above(p); up > 0.1 && up < 0.5) rising.insert(cellOf(p));
    std::vector<Eigen::Vector3f> level;
    for (const auto& p : eligible)
      if (std::abs(above(p)) <= 0.1 && !rising.count(cellOf(p))) level.push_back(p);
    plane = planeAt(std::move(level));
  }
  if (!plane) return std::nullopt;
  return plane->z();
}

// The height of the ground at (0, 0): from the points the file calls ground there, else, where it calls none ground, from
// the lowest surface. `file`: only that one, if not negative.
std::optional<double> groundAt(const Near& near, int file = -1) {
  std::size_t sortedOut = 0;
  for (const double reach : {1.0, 2.0}) {
    std::vector<Eigen::Vector3f> ground;
    for (std::size_t i = 0; i < near.at.size(); ++i)
      if (near.classes[i] == 2 && (file < 0 || near.files[i] == file) && near.at[i].head<2>().norm() <= reach)
        ground.push_back(near.at[i]);
    if (const auto plane = planeAt(std::move(ground))) return plane->z();
  }
  for (std::size_t i = 0; i < near.at.size(); ++i) sortedOut += near.classes[i] == 2 && (file < 0 || near.files[i] == file);
  if (sortedOut >= 5) return std::nullopt;  // there is ground around, but none here: what is here is something else
  const auto low = lowGround(near, file);
  for (const double reach : {1.0, 2.0})
    if (const auto height = lowestSurface(near, file, reach)) {
      if (low && *height > *low + kAbove) return std::nullopt;  // a roof, with nothing seen under it
      return height;
    }
  return std::nullopt;
}

// The building corner or pole within reach of (0, 0).
std::optional<Eigen::Vector2d> cornerAt(const Near& near) {
  if (near.at.empty()) return std::nullopt;
  Map map;
  map.las = std::make_shared<LasInfo>();
  map.cloud.reset(new MapCloud);
  map.cloud->reserve(near.at.size());
  const float base = near.at.front().z();
  for (const auto& p : near.at) {
    pcl::PointXYZI out;
    out.x = p.x(), out.y = p.y(), out.z = p.z() - base;
    map.cloud->push_back(out);
  }
  const auto found = snapLandmark(map, Eigen::Vector2d::Zero(), kBeside, [](std::size_t) { return true; });
  if (!found || found->at.head<2>().norm() > kBeside) return std::nullopt;
  return found->at.head<2>();
}

}  // namespace

namespace {

bool inFeet(const Map& map) { return unitOf(map.units, map.epsg).meters != 1; }

std::string folded(std::string name) {
  std::transform(name.begin(), name.end(), name.begin(), [](unsigned char c) { return char(std::tolower(c)); });
  return name;
}

std::string unitName(double meters) {
  if (std::abs(meters - 1) < 1e-10) return "meters";
  if (std::abs(meters - kUsSurveyFoot) < 1e-10) return "US survey feet";
  if (std::abs(meters - 0.3048) < 1e-10) return "feet";
  return "a unit of " + std::to_string(meters) + " m";
}

void append(std::string& list, const std::string& name) { list += (list.empty() ? "" : ", ") + name; }

// Check points that stand on one spot test it once: by the worst height and the worst position found among them, under the
// name of the one that is off the most. A height that could not be measured is the worst there is.
void judgeSpotsOnce(CloudMeasure& out, const std::function<bool(const Landmark&)>& outside) {
  struct Spot {
    std::vector<std::size_t> of;
  };
  std::vector<Spot> spots;
  for (std::size_t i = 0; i < out.points.size(); ++i) {
    const Landmark& l = out.points[i];
    const auto same = std::find_if(spots.begin(), spots.end(), [&](const Spot& s) {
      const Landmark& k = out.points[s.of.front()];
      return k.check && l.check && outside(k) == outside(l) && (k.surveyed->head<2>() - l.surveyed->head<2>()).norm() < kOneSpot;
    });
    if (same == spots.end())
      spots.push_back({{i}});
    else
      same->of.push_back(i);
  }

  const V origin = *out.map.origin;
  // Map minus survey, where it was measured.
  const auto off = [&](std::size_t i) { return V(out.map.landmarks[i].seen.at(0).local + origin - *out.points[i].surveyed); };
  std::vector<Landmark> points, landmarks;
  std::string together;
  for (const Spot& spot : spots) {
    if (spot.of.size() == 1) {
      points.push_back(out.points[spot.of[0]]), landmarks.push_back(out.map.landmarks[spot.of[0]]);
      continue;
    }
    std::optional<std::size_t> flat, up;  // the worst of each
    bool unmeasured = false;
    double worst = -1;
    std::size_t named = spot.of.front();
    std::string names;
    for (const std::size_t i : spot.of) {
      const Landmark& m = out.map.landmarks[i];
      append(names, out.points[i].name);
      double size = 0;
      if (m.horizontal) {
        size = off(i).head<2>().norm();
        if (!flat || size > off(*flat).head<2>().norm()) flat = i;
      }
      if (out.points[i].hasHeight && !m.vertical) {
        unmeasured = true, size = 1e300;
      } else if (m.vertical) {
        size = std::max(size, std::abs(off(i).z()));
        if (!up || std::abs(off(i).z()) > std::abs(off(*up).z())) up = i;
      }
      if (size > worst) worst = size, named = i;
    }
    Landmark point = out.points[named], landmark = out.map.landmarks[named];
    point.hasHeight = landmark.hasHeight = unmeasured || up.has_value() || point.hasHeight;
    landmark.horizontal = flat.has_value();
    landmark.vertical = !unmeasured && up.has_value();
    landmark.seen.clear();
    if (landmark.horizontal || landmark.vertical) {
      V at = *point.surveyed;
      if (flat) at.head<2>() += off(*flat).head<2>();
      if (landmark.vertical) {
        // The point that gives the name may itself have no height.
        if (!out.points[named].hasHeight) point.surveyed->z() = out.points[*up].surveyed->z();
        at.z() = point.surveyed->z() + off(*up).z();
      }
      landmark.surveyed = point.surveyed;
      landmark.seen = {{0, at - origin}};
    }
    points.push_back(std::move(point)), landmarks.push_back(std::move(landmark));
    together += (together.empty() ? "" : "; ") + names + " (as " + out.points[named].name + ")";
  }
  out.points = std::move(points);
  out.map.landmarks = std::move(landmarks);
  if (!together.empty())
    out.notes.push_back("Check points surveyed within " + std::string(inFeet(out.map) ? "3.28 US ft" : "1 m") +
                        " of another test the same spot and were counted once, by the worst of them: " + together + ".");
}

}  // namespace

CloudMeasure measureCloud(const std::vector<std::string>& files, const std::vector<Landmark>& surveyed,
                          const CloudOptions& options) {
  CloudMeasure out;
  const auto outside = [&](const Landmark& l) {
    return !options.area.empty() && !insideOutline(options.area, l.surveyed->head<2>());
  };
  for (const Landmark& l : surveyed)
    if (l.surveyed) out.points.push_back(l);
  const auto& points = out.points;

  // Which surveyed points are within reach of a place: those of its square and of the eight around it.
  const auto square = [](double v) { return std::int64_t(std::floor(v / kAround)); };
  std::map<std::pair<std::int64_t, std::int64_t>, std::vector<std::size_t>> squares;
  for (std::size_t i = 0; i < points.size(); ++i)
    squares[{square(points[i].surveyed->x()), square(points[i].surveyed->y())}].push_back(i);

  std::vector<Near> near(points.size());
  for (auto& n : near) n.most = std::clamp(kAll / std::max<std::size_t>(points.size(), 1), kLeast, kMost);

  auto& spread = out.spread;  // every `spreadEvery`th point, for how far the cloud reaches and for a plan
  std::size_t spreadEvery = 1, seen = 0;
  std::map<std::string, std::vector<std::string>> said;  // what is said of the files, and of which
  std::size_t withinEvery = 1, inArea = 0;
  Eigen::Vector2d areaLow = Eigen::Vector2d::Constant(1e300), areaHigh = -areaLow;
  for (const auto& c : options.area) areaLow = areaLow.cwiseMin(c), areaHigh = areaHigh.cwiseMax(c);
  std::string unstated;
  for (std::size_t file = 0; file < files.size(); ++file) {
    const LasFrame frame = lasFrame(files[file]);
    const std::string name = std::filesystem::path(files[file]).filename().string();
    double up = 1;  // by which the heights are still to be multiplied
    std::string how = "stated by the file";
    if (!frame.verticalStated) {
      if (options.heightUnit > 0)
        up = options.heightUnit / frame.vertical, how = "as certifying-map.yaml states";
      else
        how = "not stated by the file: taken as the unit of x and y";
      if (options.heightUnit <= 0 && std::abs(frame.horizontal - 1) > 1e-12) append(unstated, name);
    }
    if (!frame.note.empty()) said[frame.note].push_back(name);
    said["Coordinate system: " + (frame.system.empty() ? "none stated" : frame.system) + "; x and y in " +
         unitName(frame.horizontal) + "; heights in " + unitName(frame.vertical * up) + " (" + how + ")."]
        .push_back(name);
    if (!out.map.origin)
      out.map.units = std::abs(frame.horizontal - kUsSurveyFoot) < 1e-10 ? Units::UsSurveyFeet : Units::Meters,
      out.map.origin = V::Zero();
    forEachLasPoint(files[file], [&](const V& raw, std::uint8_t cls) {
      const V p(raw.x(), raw.y(), raw.z() * up);
      if (seen++ % spreadEvery == 0) {
        spread.push_back(p.head<2>());
        if (spread.size() >= 100'000) {
          for (std::size_t i = 0; 2 * i < spread.size(); ++i) spread[i] = spread[2 * i];
          spread.resize(spread.size() / 2);
          spreadEvery *= 2;
        }
      }
      if ((p.head<2>().array() >= areaLow.array()).all() && (p.head<2>().array() <= areaHigh.array()).all() &&
          inArea++ % withinEvery == 0) {
        out.within.push_back(p.head<2>());
        if (out.within.size() >= 200'000) {
          for (std::size_t i = 0; 2 * i < out.within.size(); ++i) out.within[i] = out.within[2 * i];
          out.within.resize(out.within.size() / 2);
          withinEvery *= 2;
        }
      }
      const auto x = square(p.x()), y = square(p.y());
      for (auto dx = -1; dx <= 1; ++dx)
        for (auto dy = -1; dy <= 1; ++dy) {
          const auto found = squares.find({x + dx, y + dy});
          if (found == squares.end()) continue;
          for (const std::size_t i : found->second) {
            const V from(p.x() - points[i].surveyed->x(), p.y() - points[i].surveyed->y(), p.z());
            if (from.head<2>().squaredNorm() <= kAround * kAround) near[i].add(from, cls, std::uint16_t(file));
          }
        }
    });
  }
  for (const auto& [text, of] : said)
    out.notes.push_back(of.front() + (of.size() > 1 ? " and " + std::to_string(of.size() - 1) + " more" : "") + ": " + text);
  for (int axis = 0; axis < 2 && !spread.empty(); ++axis) {
    std::vector<double> v;
    for (const auto& p : spread) v.push_back(p[axis]);
    std::sort(v.begin(), v.end());
    (axis == 0 ? out.extentX : out.extentY) = v[v.size() * 19 / 20] - v[v.size() / 20];
  }

  V origin = V::Zero();
  if (!points.empty()) origin = V(std::floor(points[0].surveyed->x()), std::floor(points[0].surveyed->y()), 0);
  out.map.origin = origin;
  out.map.las = std::make_shared<LasInfo>();
  out.map.cloud.reset(new MapCloud);
  out.map.trajectory = {{0, V::Zero(), V::Zero()}};  // where the sightings are counted from

  std::set<std::string> wanted;
  for (const auto& name : options.corners) wanted.insert(folded(name));
  std::string notFound, disagree;
  for (std::size_t i = 0; i < points.size(); ++i) {
    Landmark l = points[i];
    l.seen.clear();
    l.used = !l.check;
    const bool corner = wanted.erase(folded(l.name)) > 0 || options.allCorners;

    auto height = groundAt(near[i]);
    if (files.size() > 1) {
      double low = 0, high = 0;
      int found = 0;
      for (std::size_t file = 0; file < files.size(); ++file)
        if (const auto z = groundAt(near[i], int(file))) {
          low = found ? std::min(low, *z) : *z, high = found ? std::max(high, *z) : *z;
          ++found;
        }
      if (found > 1 && high - low > kAgree && !outside(l)) {
        char text[64];
        if (inFeet(out.map))
          std::snprintf(text, sizeof text, " (%.2f US ft)", (high - low) * 3937 / 1200);
        else
          std::snprintf(text, sizeof text, " (%.0f cm)", 100 * (high - low));
        append(disagree, l.name + text);
        out.why.emplace_back(l.name, "the files disagree about the ground here");
        height.reset();
      }
    }
    const auto flat = corner ? cornerAt(near[i]) : std::nullopt;
    if (corner && !flat) {
      out.why.emplace_back(
          l.name, std::string("listed as a corner or pole, but none found within ") + (inFeet(out.map) ? "1.64 US ft" : "0.5 m"));
      if (l.check && !outside(l)) append(notFound, l.name);
    }
    l.horizontal = flat.has_value();
    l.vertical = l.hasHeight && height.has_value();
    if (l.horizontal || l.vertical) {
      V at = *l.surveyed;
      if (flat) at.head<2>() += *flat;
      if (l.vertical) at.z() = *height;
      l.seen = {{0, at - origin}};
    }
    out.map.landmarks.push_back(std::move(l));
  }

  for (const auto& name : wanted) append(notFound, name + " (no such point)");
  if (!notFound.empty())
    out.blocks.push_back(
        {{std::string("Listed corners and poles that were not found in the point cloud within ") +
              (inFeet(out.map) ? "1.64 US ft" : "0.5 m") + " of where they were surveyed, so horizontal accuracy is not tested.",
          notFound,
          "Check the survey and the name of each, and that the scan shows it from the side. Do not take a "
          "point off the list because the cloud is off there."},
         true,
         false});
  if (!disagree.empty())
    out.blocks.push_back({{std::string("The files disagree about the ground by more than ") +
                               (inFeet(out.map) ? "0.16 US ft" : "5 cm") + ", so it was not measured there.",
                           disagree, "Submit one cloud, or find why its parts do not fit together."},
                          false,
                          true});
  if (!unstated.empty())
    out.blocks.push_back({{"A file does not state the unit of its heights, and x and y are not in meters.", unstated,
                           "State it in certifying-map.yaml, as height_unit: m, ft or us_survey_foot."},
                          true,
                          true});
  judgeSpotsOnce(out, outside);
  return out;
}

void judgeCloud(const CloudMeasure& measured, const Criteria&, Verification& result) {
  const auto block = [&](const Block& b) {
    if (result.verdict != Verdict::Misses) result.verdict = Verdict::NotVerified;
    if (b.flat) result.classH.reset();
    if (b.up) result.classV.reset();
    result.deficiencies.push_back(b.why);
  };
  for (const auto& b : measured.blocks) block(b);
  for (const auto& [name, why] : measured.why)
    for (auto& p : result.points)
      if (p.name == name) p.note += (p.note.empty() ? "" : "; ") + why;

  if (result.check.points == 0) return;  // said already
  if (result.check.heights < kSpread)
    block({{"Only " + std::to_string(result.check.heights) + " check points with a measured height; a pass needs at least 20.",
            "", "Survey more check points on open ground, spread over the whole site."},
           false,
           false});

  Eigen::Vector2d low = Eigen::Vector2d::Constant(1e300), high = Eigen::Vector2d::Constant(-1e300);
  for (const auto& p : result.points)
    if (p.counted && p.check)
      for (const auto& l : measured.points)
        if (l.name == p.name) low = low.cwiseMin(l.surveyed->head<2>()), high = high.cwiseMax(l.surveyed->head<2>());
  if (high.x() >= low.x() && high.x() - low.x() < measured.extentX / 3 && high.y() - low.y() < measured.extentY / 3)
    block({{"The check points are all in one part of the site, so they say nothing of the rest.", "",
            "Spread the check points over the whole area of the cloud."},
           false,
           false});
}

}  // namespace lio_sam_offline
