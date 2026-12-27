#include <gtest/gtest.h>

#include <cmath>

#include "lio_sam_offline/adjustment.hpp"
#include "lio_sam_offline/report.hpp"
#include "map_maker.hpp"
using namespace lio_sam_offline;
using Eigen::Vector3d;

namespace {

const Vector3d kPost{2, 1, 0.5};  // seen by every keyframe, relative to it

// Two laps of a 20 m circle, a step every metre. The measured path turns 0.05 degrees too much and climbs
// 5 mm per step, so its second lap does not land on the first.
struct Loop {
  std::vector<TrajectoryPoint> truth, measured;
  Map map;
  static constexpr int kLap = 126;
  Loop() {
    Eigen::Isometry3d t = Eigen::Isometry3d::Identity(), m = t;
    Eigen::Isometry3d step = Eigen::Translation3d(1, 0, 0) * Eigen::AngleAxisd(2 * M_PI / kLap, Vector3d::UnitZ());
    Eigen::Isometry3d wrong =
        Eigen::Translation3d(1, 0, 0.005) * Eigen::AngleAxisd(2 * M_PI / kLap + 0.05 * M_PI / 180, Vector3d::UnitZ());
    for (int i = 0; i < 2 * kLap; ++i) {
      truth.push_back(point(i, t));
      measured.push_back(point(i, m));
      t = t * step;
      m = m * wrong;
    }
    map = makeMap(measured, {kPost}, {{0, 3, 0}, {5, 0, 1}});
  }
  static TrajectoryPoint point(int i, const Eigen::Isometry3d& p) {
    const Eigen::Matrix3d r = p.linear();
    return {100.0 + i, p.translation(), {0, 0, std::atan2(r(1, 0), r(0, 0))}};
  }
  // The survey frame is turned and shifted from the true path's own frame.
  Eigen::Isometry3d survey = Eigen::Translation3d(500123.4, 4612345.6, 210.7) * Eigen::AngleAxisd(2.0, Vector3d::UnitZ());
  Vector3d surveyed(int keyframe) const { return survey * (truth[keyframe].transform() * kPost); }
  void mark(int keyframe) {
    map.landmarks.push_back({"P" + std::to_string(keyframe), {sightingOf(map, keyframe)}, surveyed(keyframe)});
  }
  // Largest distance between adjusted and true positions, over the whole path.
  double worst(const Map& m) const {
    double w = 0;
    for (std::size_t i = 0; i < truth.size(); ++i)
      w = std::max(w, (m.trajectory[i].position + m.origin.value() - survey * truth[i].position).norm());
    return w;
  }
};

std::string refusal(const Map& map) {
  try {
    adjust(map);
  } catch (const std::runtime_error& e) {
    return e.what();
  }
  return "";
}

}  // namespace

TEST(Adjustment, SurveyedLandmarksRemoveDrift) {
  Loop loop;
  for (int k : {0, 50, 100, 150, 200, 251}) loop.mark(k);
  const Adjustment a = adjust(loop.map);
  EXPECT_LT(loop.worst(a.map), 0.2);
  EXPECT_GT(a.largestMove, 0.3);
  ASSERT_EQ(a.errors.size(), 6u);
  double before = 0;
  for (const auto& e : a.errors) {
    before = std::max(before, e.before);
    EXPECT_LT(e.after, 0.05) << e.name;
  }
  EXPECT_GT(before, 0.3);
}
TEST(Adjustment, KeepsMillimetresInLargeCoordinates) {
  Loop loop;
  for (int k : {0, 60, 120, 251}) loop.mark(k);
  const Map m = adjust(loop.map).map;
  ASSERT_TRUE(m.origin);
  for (int i = 0; i < 3; ++i) EXPECT_LT(m.trajectory[0].position.cwiseAbs()[i], 1000);
  for (const auto& l : m.landmarks) EXPECT_LT(*surveyError(m, l), 0.05);
}
TEST(Adjustment, SmallSurveyCoordinatesNeedNoOrigin) {
  Loop loop;
  loop.survey.translation() = Vector3d(100, 200, 10);
  for (int k : {0, 60, 200}) loop.mark(k);
  EXPECT_EQ(adjust(loop.map).map.origin.value(), Vector3d::Zero());
}
TEST(Adjustment, OneLandmarkSeenTwiceClosesTheLoop) {
  Loop loop;
  // The same post, seen at the same true place one lap apart.
  loop.map.landmarks = {{"post", {sightingOf(loop.map, 0), sightingOf(loop.map, Loop::kLap)}, {}}};
  const auto gap = [](const Map& m) {
    const auto& s = m.landmarks[0].seen;
    return (positionOf(m, s[0]) - positionOf(m, s[1])).norm();
  };
  ASSERT_GT(gap(loop.map), 0.6);
  const Adjustment a = adjust(loop.map);
  EXPECT_LT(gap(a.map), 0.1);
  EXPECT_NEAR(a.errors[0].before, gap(loop.map) / 2, 1e-6);  // distance of each sighting from their middle
  EXPECT_FALSE(a.map.origin);
  EXPECT_LT((a.map.trajectory[0].position - loop.map.trajectory[0].position).norm(), 1e-3);  // the start stays put
}
TEST(Adjustment, MapPointsMoveWithTheirKeyframes) {
  Loop loop;
  for (int k : {0, 50, 100, 251}) loop.mark(k);
  const Map m = adjust(loop.map).map;
  ASSERT_EQ(m.cloud->size(), loop.map.cloud->size());
  for (std::size_t i = 0; i < m.cloud->size(); i += 7) {
    const Sighting was = sightingOf(loop.map, i), is = sightingOf(m, i);
    EXPECT_EQ(was.keyframe, is.keyframe);
    ASSERT_LT((was.local - is.local).norm(), 1e-3);
  }
  EXPECT_EQ((*m.cloud)[3].intensity, 1);
}
TEST(Adjustment, AdjustingAgainChangesAlmostNothing) {
  Loop loop;
  for (int k : {0, 50, 100, 150, 251}) loop.mark(k);
  const Map once = adjust(loop.map).map, twice = adjust(once).map;
  EXPECT_EQ(once.origin.value(), twice.origin.value());
  EXPECT_LT(loop.worst(twice), loop.worst(once) + 0.05);
}
TEST(Adjustment, LeavesTheInputAloneAndRepeats) {
  Loop loop;
  for (int k : {0, 100, 251}) loop.mark(k);
  const Vector3d last = loop.map.trajectory.back().position;
  const float x = loop.map.cloud->back().x;
  const Map a = adjust(loop.map).map, b = adjust(loop.map).map;
  EXPECT_EQ(loop.map.trajectory.back().position, last);
  EXPECT_EQ(loop.map.cloud->back().x, x);
  for (std::size_t i = 0; i < a.trajectory.size(); ++i) ASSERT_EQ(a.trajectory[i].position, b.trajectory[i].position);
}
TEST(Adjustment, SaysWhatIsMissing) {
  Loop loop;
  EXPECT_NE(refusal(loop.map).find("landmark"), std::string::npos);
  loop.mark(0);
  EXPECT_NE(refusal(loop.map).find("two"), std::string::npos);
  loop.map.landmarks.push_back({"not placed", {}, Vector3d(1, 2, 3)});
  EXPECT_NE(refusal(loop.map).find("two"), std::string::npos);
  loop.map.landmarks[1] = {"same spot", {sightingOf(loop.map, 0)}, loop.surveyed(0)};
  EXPECT_NE(refusal(loop.map).find("apart"), std::string::npos);
  loop.map.landmarks.pop_back();
  loop.mark(100);
  EXPECT_EQ(refusal(loop.map), "");
  loop.map.sizes.clear();
  EXPECT_NE(refusal(loop.map).find("process the bag again"), std::string::npos);
}

TEST(Adjustment, WithoutHeightsOnlyPlanChanges) {
  Loop loop;
  for (int k : {0, 50, 100, 150, 200, 251}) {
    loop.mark(k);
    loop.map.landmarks.back().surveyed->z() = 0;
    loop.map.landmarks.back().hasHeight = false;
  }
  const Adjustment a = adjust(loop.map);
  for (std::size_t i = 0; i < loop.truth.size(); ++i) {
    const Vector3d at = a.map.trajectory[i].position + *a.map.origin;
    EXPECT_LT((at - loop.survey * loop.truth[i].position).head<2>().norm(), 0.2);
    EXPECT_NEAR(at.z(), loop.measured[i].position.z(), 0.1);
  }
  for (const auto& e : a.errors) EXPECT_LT(e.after, 0.05) << e.name;
  EXPECT_LT(*surveyError(a.map, a.map.landmarks[0]), 0.05);
}
TEST(Adjustment, OneKnownHeightSetsTheLevel) {
  Loop loop;
  for (int k : {0, 100, 200}) {
    loop.mark(k);
    if (k != 100) loop.map.landmarks.back().surveyed->z() = 0, loop.map.landmarks.back().hasHeight = false;
  }
  const Map m = adjust(loop.map).map;
  EXPECT_NEAR(m.trajectory[100].position.z() + m.origin->z(), (loop.survey * loop.truth[100].position).z(), 0.1);
}
TEST(Adjustment, HorizontalOnlyLeavesTheHeightOut) {
  Loop loop;
  for (int k : {0, 50, 100, 150, 200, 251}) loop.mark(k);
  Landmark& l = loop.map.landmarks[2];
  l.surveyed->z() += 5;  // from another height system
  setCorrections(l, true, false);
  const Adjustment a = adjust(loop.map);
  EXPECT_LT(loop.worst(a.map), 0.2);
  EXPECT_LT(a.errors[2].after, 0.05);
  const Vector3d off = surveyOffset(a.map, a.map.landmarks[2]).value();
  EXPECT_LT(off.head<2>().norm(), 0.05);
  EXPECT_NEAR(off.z(), -5, 0.2);  // still told
  EXPECT_LT(*surveyError(a.map, a.map.landmarks[2]), 0.05);
  EXPECT_TRUE(a.map.landmarks[2].used);
  EXPECT_FALSE(doubtfulPoint(loop.map));
}
TEST(Adjustment, HeightOnlyLeavesXAndYOut) {
  Loop loop;
  for (int k : {0, 50, 100, 150, 200, 251}) loop.mark(k);
  loop.map.landmarks[2].surveyed->x() += 5;
  for (auto& l : loop.map.landmarks) setCorrections(l, true, false);
  setCorrections(loop.map.landmarks[2], false, true);  // the only height, and no say in x and y
  const Adjustment a = adjust(loop.map);
  for (std::size_t i = 0; i < loop.truth.size(); ++i)
    EXPECT_LT((a.map.trajectory[i].position + *a.map.origin - loop.survey * loop.truth[i].position).head<2>().norm(), 0.2) << i;
  EXPECT_NEAR(a.map.trajectory[100].position.z() + a.map.origin->z(), (loop.survey * loop.truth[100].position).z(), 0.1);
  EXPECT_LT(a.errors[2].after, 0.05);
  EXPECT_FALSE(doubtfulPoint(loop.map));  // nothing else says how high it should be
}
TEST(Adjustment, HeightsAloneNeedAPlacedMap) {
  Loop loop;
  for (int k : {0, 50, 100, 150, 200, 251}) loop.mark(k);
  Map placed = loop.map;
  for (auto& l : placed.landmarks) setCorrections(l, true, false);
  placed = adjust(placed).map;
  placed.unadjusted.clear();  // so this is where the next one starts
  for (auto* m : {&loop.map, &placed})
    for (auto& l : m->landmarks) l.surveyed->x() += 3, setCorrections(l, false, true);
  EXPECT_NE(refusal(loop.map).find("heights alone"), std::string::npos) << refusal(loop.map);
  const Adjustment a = adjust(placed);
  for (std::size_t i = 0; i < loop.truth.size(); ++i) {
    const Vector3d is = a.map.trajectory[i].position + *a.map.origin;
    EXPECT_NEAR(is.z(), (loop.survey * loop.truth[i].position).z(), 0.15) << i;
    EXPECT_LT((is - placed.trajectory[i].position - *placed.origin).head<2>().norm(), 0.05) << i;
  }
  for (const auto& e : a.errors) EXPECT_LT(e.after, 0.05) << e.name;
  EXPECT_TRUE(a.map.accuracy.empty());  // says nothing about x and y
  const auto& h = a.map.history;
  EXPECT_TRUE(h.placedBy.size() == 6 && !h.placedBy[0].hasHeight);  // still the ones that placed it
  EXPECT_TRUE(h.levelledBy.size() == 6 && h.levelledBy[0].hasHeight);
  EXPECT_NE(surveyReport(a.map, {}).find("6 control points; heights from 6 control points"), std::string::npos);
  Map gone = a.map;
  gone.landmarks[0].check = true, gone.landmarks[0].used = false, gone.history.lastAdjust.clear(), gone.history.landmarks.clear();
  gone.history.placedBy.clear();
  EXPECT_EQ(influenceOf(gone, gone.landmarks[0]), Influence::Placed);
  setCorrections(placed.landmarks[0], true, true);
  EXPECT_NE(refusal(placed).find("at least two"), std::string::npos);  // one point does not say which way it points
}
TEST(Advice, SaysWhichPartIsNotCorrected) {
  Loop loop;
  for (int k : {0, 60, 120, 190, 251}) loop.mark(k);
  EXPECT_TRUE(coverageAdvice(loop.map).empty());
  auto& all = loop.map.landmarks;
  const auto says = [&](const char* text) {
    for (const auto& a : coverageAdvice(loop.map))
      if (a.text.find(text) != std::string::npos) return true;
    return false;
  };
  for (auto& l : all) setCorrections(l, true, false);
  EXPECT_TRUE(says("V is not ticked"));
  EXPECT_FALSE(says("has a height"));
  for (int i : {1, 2, 3}) setCorrections(all[std::size_t(i)], false, true);
  EXPECT_TRUE(says("Only two control points correct horizontally"));
  EXPECT_TRUE(says("No horizontal control for 251 m of path between P0 and P251"));
  setCorrections(all[4], false, true);
  EXPECT_TRUE(says("it takes two to place the map"));
  setCorrections(all[0], false, true);
  EXPECT_TRUE(says("H is not ticked"));
}
TEST(Advice, NamesTheMistypedPoint) {
  Loop loop;
  for (int k : {0, 50, 100, 150, 200, 251}) loop.mark(k);
  EXPECT_FALSE(doubtfulPoint(loop.map));
  loop.map.landmarks[2].surveyed->x() += 2;
  const auto doubt = doubtfulPoint(loop.map);
  ASSERT_TRUE(doubt);
  EXPECT_EQ(doubt->name, "P100");
  EXPECT_NEAR(doubt->distance, 2, 0.5);
  loop.map.landmarks.resize(3);
  EXPECT_FALSE(doubtfulPoint(loop.map));  // too few to tell
}
TEST(Advice, NamesTheMistypedPointHoweverWrong) {
  // A point far off also bends the path for its neighbours, which must not be blamed.
  Loop loop;
  for (int k : {0, 50, 100, 150, 200, 251}) loop.mark(k);
  for (std::size_t i = 0; i < 6; ++i)
    for (const double off : {20., 200.})
      for (const int axis : {0, 2}) {
        Map map = loop.map;
        (*map.landmarks[i].surveyed)[axis] += off;
        const auto doubt = doubtfulPoint(map);
        ASSERT_TRUE(doubt) << map.landmarks[i].name << " off by " << off << " along " << axis;
        EXPECT_EQ(doubt->name, map.landmarks[i].name) << "off by " << off << " along " << axis;
      }
}
TEST(Advice, FindsLongStretchesWithoutControl) {
  Loop loop;                                      // 251 m
  EXPECT_TRUE(coverageAdvice(loop.map).empty());  // nothing placed yet: the panel already says what to do
  for (int k : {0, 40, 200}) loop.mark(k);
  auto advice = coverageAdvice(loop.map);
  ASSERT_EQ(advice.size(), 2u);
  EXPECT_NE(advice[0].text.find("160 m of path between P40 and P200"), std::string::npos) << advice[0].text;
  EXPECT_NEAR(double(advice[0].keyframe.value()), 120, 2);
  EXPECT_NE(advice[1].text.find("after P200"), std::string::npos);
  EXPECT_EQ(advice[1].keyframe.value(), 251u);
  for (int k : {120, 251}) loop.mark(k);
  EXPECT_TRUE(coverageAdvice(loop.map).empty());
  for (auto& l : loop.map.landmarks) l.hasHeight = false;
  EXPECT_NE(coverageAdvice(loop.map).at(0).text.find("height"), std::string::npos);
}
