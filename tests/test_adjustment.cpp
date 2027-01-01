#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>

#include "lio_sam_offline/adjustment.hpp"
#include "lio_sam_offline/map_io.hpp"
#include "lio_sam_offline/report.hpp"
#include "map_maker.hpp"
using namespace lio_sam_offline;
using Eigen::Vector3d;

namespace {

const Vector3d kPost{2, 1, 0.5};  // seen by every keyframe, relative to it

// Two laps of a 20 m circle, a step every meter. The measured path turns 0.05 degrees too much and climbs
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
TEST(Adjustment, KeepsMillimetersInLargeCoordinates) {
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
TEST(Adjustment, TheGlobalTestSeesWhetherTheControlFits) {
  Loop l;
  EXPECT_FALSE(globalTest(l.map));
  for (int k : {0, 60, 120, 200}) l.mark(k);
  const auto good = globalTest(adjust(l.map).map);
  ASSERT_TRUE(good);
  EXPECT_EQ(good->redundancy, 4 * 3 - 4);  // three numbers of each point, less the shift and turn of the map
  EXPECT_LT(good->sumOfSquares, good->high);
  // The 95% limits of chi-square with 8 degrees of freedom, from the tables.
  EXPECT_NEAR(good->low, 2.180, 0.001);
  EXPECT_NEAR(good->high, 17.535, 0.001);
  l.map.landmarks[1].vertical = false;
  EXPECT_EQ(globalTest(adjust(l.map).map)->redundancy, 4 * 3 - 4 - 1);
  l.map.landmarks[2].surveyed->x() += 20;  // mistyped
  const Map bad = adjust(l.map).map;
  EXPECT_GT(globalTest(bad)->sumOfSquares, globalTest(bad)->high);
  // Not once anything has changed since.
  Map changed = bad;
  changed.landmarks[2].surveyed->x() -= 20;
  EXPECT_FALSE(globalTest(changed));
  changed = bad;
  changed.unadjusted.clear();
  EXPECT_FALSE(globalTest(changed));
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
  EXPECT_TRUE(h.leveledBy.size() == 6 && h.leveledBy[0].hasHeight);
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
  // A point far off also bends the path for its neighbors, which must not be blamed.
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

namespace {

std::string moveRefusal(const Map& map) {
  try {
    moveToControl(map);
  } catch (const std::runtime_error& e) {
    return e.what();
  }
  return "";
}

// How far keyframes are from where a rigid copy of the other path has them, and its cloud points.
double bent(const Map& a, const Map& b) {
  const Eigen::Isometry3d move = b.trajectory[0].transform() * a.trajectory[0].transform().inverse();
  double w = 0;
  for (std::size_t i = 0; i < a.trajectory.size(); ++i)
    w = std::max(w, ((move * a.trajectory[i].transform()).matrix() - b.trajectory[i].transform().matrix()).cwiseAbs().maxCoeff());
  for (std::size_t i = 0; i < a.unadjusted.size(); ++i)
    w = std::max(w, ((move * a.unadjusted[i].transform()).matrix() - b.unadjusted[i].transform().matrix()).cwiseAbs().maxCoeff());
  for (std::size_t i = 0; i < a.cloud->size(); ++i)
    w = std::max(w,
                 (move * (*a.cloud)[i].getVector3fMap().cast<double>() - (*b.cloud)[i].getVector3fMap().cast<double>()).norm());
  return w;
}

// A map of the right shape, whose survey coordinates are off by a turn of 0.02 and a shift.
Loop misplaced() {
  Loop loop;
  loop.map = makeMap(loop.truth, {kPost}, {{0, 3, 0}, {5, 0, 1}});
  const Eigen::Isometry3d off = Eigen::Translation3d(0.4, -0.3, 0.2) * Eigen::AngleAxisd(0.02, Vector3d::UnitZ());
  for (auto& p : loop.map.trajectory) {
    p.position = off * p.position;
    p.rollPitchYaw.z() += 0.02;
  }
  for (auto& p : *loop.map.cloud) p.getVector3fMap() = (off * p.getVector3fMap().cast<double>()).cast<float>();
  return loop;
}

}  // namespace

TEST(MoveToControl, PutsAMapOfTheRightShapeInPlace) {
  Loop loop = misplaced();
  for (int k : {0, 40, 80}) loop.mark(k);
  const WholeMove first = moveToControl(loop.map);  // from its own coordinates
  EXPECT_LT(loop.worst(first.map), 1e-6);
  EXPECT_LT(bent(loop.map, first.map), 1e-4);  // the cloud is in single precision
  EXPECT_TRUE(first.turned);
  ASSERT_EQ(first.points.size(), 3u);
  EXPECT_FALSE(first.points[0].before);
  EXPECT_LT(first.points[0].after.norm(), 1e-6);

  Map off = first.map;  // now in survey coordinates, but turned and shifted
  const Eigen::Isometry3d wrong = Eigen::Translation3d(1, 2, -0.5) * Eigen::AngleAxisd(0.1, Vector3d::UnitZ());
  for (auto& p : off.trajectory) p.position = wrong * p.position, p.rollPitchYaw.z() += 0.1;
  for (auto& p : *off.cloud) p.getVector3fMap() = (wrong * p.getVector3fMap().cast<double>()).cast<float>();
  const WholeMove again = moveToControl(off);
  EXPECT_LT(loop.worst(again.map), 1e-6);
  EXPECT_NEAR(again.turn, -0.1, 1e-9);
  EXPECT_NEAR(again.shift.z(), 0.5, 1e-9);
  ASSERT_TRUE(again.points[0].before);
  EXPECT_NEAR(again.points[0].before->z(), -0.5, 1e-9);
  EXPECT_EQ(*again.map.origin, *off.origin);
}

TEST(MoveToControl, LeavesTheLeastSquaresAndDoesNotBend) {
  Loop loop;
  for (int k : {0, 50, 100, 150, 200, 251}) loop.mark(k);
  const Map before = adjust(loop.map).map;
  Map wrong = before;
  for (std::size_t i = 0; i < 6; ++i) wrong.landmarks[i].surveyed->x() += i % 2 ? 0.3 : -0.1;
  const WholeMove m = moveToControl(wrong);
  EXPECT_LT(bent(before, m.map), 1e-4);
  EXPECT_EQ(m.map.unadjusted.size(), before.trajectory.size());
  Vector3d sum = Vector3d::Zero();
  double cross = 0;
  for (std::size_t i = 0; i < 6; ++i) {
    const Vector3d r = m.points[i].after, at = *wrong.landmarks[i].surveyed - *wrong.landmarks[0].surveyed;
    sum += r;
    cross += at.x() * r.y() - at.y() * r.x();
  }
  EXPECT_LT(sum.norm(), 1e-6);       // no other shift
  EXPECT_LT(std::abs(cross), 1e-5);  // or turn would leave less
  // Adjusting again starts from the same path, now in the new place, and bends it as before.
  Map right = m.map;
  right.landmarks = before.landmarks;
  const Adjustment a = adjust(right);
  EXPECT_FALSE(a.map.history.movedWhole);
  EXPECT_LT(loop.worst(a.map), loop.worst(before) + 0.01);
}

TEST(MoveToControl, CheckPointsStayIndependent) {
  Loop loop = misplaced();
  for (int k : {0, 40, 80, 100}) loop.mark(k);
  loop.map.landmarks[3].check = true;
  loop.map.landmarks[3].surveyed->x() += 7;
  const WholeMove m = moveToControl(loop.map);
  EXPECT_LT(loop.worst(m.map), 1e-6);
  EXPECT_NEAR(m.points[3].after.x(), -7, 1e-6);
  EXPECT_FALSE(m.points[3].horizontal || m.points[3].height);
  EXPECT_EQ(influenceOf(m.map, m.map.landmarks[3]), Influence::None);
  EXPECT_FALSE(heldByWholeMove(m.map, m.map.landmarks[3]));
  Map now = m.map;
  EXPECT_TRUE(heldByWholeMove(now, now.landmarks[0]));
  now.landmarks[0].surveyed->y() += 0.01;  // corrected since
  EXPECT_FALSE(heldByWholeMove(now, now.landmarks[0]));
  now.landmarks[1].check = true;
  EXPECT_EQ(influenceOf(now, now.landmarks[1]), Influence::Placed);
}

TEST(MoveToControl, OnePointOnlyShifts) {
  Loop loop = misplaced();
  for (int k : {0, 40, 80}) loop.mark(k);
  Map placed = moveToControl(loop.map).map;
  for (int i : {1, 2}) placed.landmarks[i].check = true;
  *placed.landmarks[0].surveyed += Vector3d(1, 2, 3);
  const WholeMove m = moveToControl(placed);
  EXPECT_FALSE(m.turned);
  EXPECT_EQ(m.turn, 0);
  EXPECT_EQ(m.farEnd, 0);
  EXPECT_LT((m.shift - Vector3d(1, 2, 3)).norm(), 1e-6);
  for (std::size_t i = 0; i < loop.truth.size(); ++i)
    EXPECT_LT((m.map.trajectory[i].position - placed.trajectory[i].position - Vector3d(1, 2, 3)).norm(), 1e-6) << i;
  // The others still say which way it points, so they are no independent check.
  EXPECT_EQ(influenceOf(m.map, m.map.landmarks[1]), Influence::Placed);
  EXPECT_EQ(m.map.history.placedBy.size(), 3u);
}

TEST(MoveToControl, MovesOnlyThePartsThatCount) {
  Loop loop = misplaced();
  for (int k : {0, 40, 80}) loop.mark(k);
  const Map placed = moveToControl(loop.map).map;
  Map heights = placed, flat = placed;
  for (auto& l : heights.landmarks) *l.surveyed += Vector3d(5, 5, 2), setCorrections(l, false, true);
  for (auto& l : flat.landmarks) *l.surveyed += Vector3d(5, 5, 2), setCorrections(l, true, false);
  const WholeMove h = moveToControl(heights), f = moveToControl(flat);
  EXPECT_LT((h.shift - Vector3d(0, 0, 2)).norm(), 1e-6);
  EXPECT_LT((f.shift - Vector3d(5, 5, 0)).norm(), 1e-6);
  EXPECT_FALSE(h.turned);
  EXPECT_NEAR(f.turn, 0, 1e-7);
  EXPECT_EQ(h.map.history.placedBy.size(), 3u);
  EXPECT_FALSE(h.map.history.placedBy[0].hasHeight);
  EXPECT_EQ(h.map.history.leveledBy.size(), 3u);
  EXPECT_EQ(f.map.history.leveledBy.size(), 3u);  // the first move gave the heights
  EXPECT_FALSE(f.map.history.placedBy[0].hasHeight);
  EXPECT_TRUE(heldByWholeMove(h.map, h.map.landmarks[0]) && heldByWholeMove(f.map, f.map.landmarks[0]));
}

TEST(MoveToControl, SaysWhatIsMissing) {
  Loop loop = misplaced();
  EXPECT_NE(moveRefusal(loop.map).find("needs surveyed points"), std::string::npos);
  loop.mark(0);
  EXPECT_NE(moveRefusal(loop.map).find("at least two"), std::string::npos);
  loop.mark(Loop::kLap);  // the same place again
  EXPECT_NE(moveRefusal(loop.map).find("more than 1 m apart"), std::string::npos);
  loop.map.units = Units::UsSurveyFeet;
  EXPECT_NE(moveRefusal(loop.map).find("more than 3.28 US ft apart"), std::string::npos) << moveRefusal(loop.map);
  loop.map.units = Units::System;
  loop.mark(40);
  Map placed = moveToControl(loop.map).map;
  for (auto& l : placed.landmarks) l.surveyed->x() += 5000;
  EXPECT_EQ(moveRefusal(placed), "");  // its system is not known, so this may be right
  EXPECT_LT((moveToControl(placed).shift - Vector3d(5000, 0, 0)).norm(), 1e-5);
  placed.epsg = 32633;
  EXPECT_NE(moveRefusal(placed).find("another system"), std::string::npos);
}

TEST(MoveToControl, PointsCloseTogetherSayLittleFarAway) {
  std::vector<TrajectoryPoint> path;
  for (int i = 0; i <= 500; ++i) path.push_back({100.0 + i, {double(i), 0, 0}, Vector3d::Zero()});
  Map map = makeMap(path, {kPost}, {{0, 3, 0}, {5, 0, 1}});
  const auto mark = [&](int k) {
    map.landmarks.push_back({"P" + std::to_string(k), {sightingOf(map, k)}, Vector3d(path[k].position + kPost)});
  };
  mark(0), mark(10);
  EXPECT_GT(moveToControl(map).farEnd, 1);
  mark(500);
  EXPECT_LT(moveToControl(map).farEnd, kFarEndNoticeable);
}

TEST(MoveToControl, TheReportAndTheFilesSaySo) {
  Loop loop = misplaced();
  for (int k : {0, 40, 80}) loop.mark(k);
  const Map moved = moveToControl(loop.map).map;
  const auto has = [](const std::string& text, const char* part) { return text.find(part) != std::string::npos; };
  const std::string html = surveyReport(moved, {});
  EXPECT_TRUE(has(html, "Moving the whole map onto control"));
  EXPECT_TRUE(has(html, "then moved as a whole onto control points"));
  EXPECT_TRUE(has(html, "No independent check points"));
  EXPECT_FALSE(has(html, "has not been adjusted to"));
  EXPECT_FALSE(has(html, "<p>None"));
  EXPECT_FALSE(has(surveyReport(loop.map, {}), "moved as a whole"));
  Map typo = moved;
  typo.landmarks[1].surveyed->x() += 1;
  EXPECT_TRUE(has(surveyReport(typo, {}), "has not been adjusted to: P40"));

  const auto folder = (std::filesystem::temp_directory_path() / "lio_sam_moved_whole").string();
  std::filesystem::remove_all(folder);
  saveMap(moved, folder);
  const Map back = openMap(folder);
  EXPECT_TRUE(back.history.movedWhole);
  EXPECT_TRUE(heldByWholeMove(back, back.landmarks[0]));
  EXPECT_LT(loop.worst(back), 1e-3);
  saveMap(adjust(back).map, folder + "2");
  EXPECT_FALSE(openMap(folder + "2").history.movedWhole);
  std::filesystem::remove_all(folder);
  std::filesystem::remove_all(folder + "2");
}
