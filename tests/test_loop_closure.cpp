#include <gtest/gtest.h>
#include <pcl/common/transforms.h>

#include "lio_sam_offline/loop_closure.hpp"
#include "lio_sam_offline/mapper.hpp"
#include "synthetic.hpp"
using namespace lio_sam_offline;

namespace {

Keyframe at(double seconds, float x, float y = 0) {
  Pose p;
  p.x = x, p.y = y;
  return {std::llround(seconds * 1e9), p, MapCloud::Ptr(new MapCloud), MapCloud::Ptr(new MapCloud)};
}

// 100 m out and back along x, a keyframe every metre and second. The way back is 2 m to the side.
std::vector<Keyframe> outAndBack(int back) {
  std::vector<Keyframe> k;
  for (int i = 0; i <= 100; ++i) k.push_back(at(i, float(i)));
  for (int i = 1; i <= back; ++i) k.push_back(at(100 + i, float(100 - i), 2));
  return k;
}

MapCloud seen(double x, double y, double yaw = 0) {  // the box, in the map frame
  MapCloud c;
  const Eigen::Affine3f t = pcl::getTransformation(float(x), float(y), 0, 0, 0, float(yaw));
  for (const auto& p : boxScan(100, x, y, yaw).points) {
    pcl::PointXYZI q;
    q.getVector3fMap() = t * Eigen::Vector3f(p.x, p.y, p.z);
    q.intensity = 0;
    c.push_back(q);
  }
  return c;
}
MapCloud moved(const MapCloud& c, const Eigen::Affine3f& t) {
  MapCloud out;
  pcl::transformPointCloud(c, out, t);
  return out;
}

MappingInput scanAt(const Config& c, double t, double x, double y) {
  ImageProjection p(c);
  for (int i = -10; i <= 60; ++i) p.addImu(imuAt(t + i * 0.002));
  const auto scan = p.project(boxScan(t, x, y));
  return {scan->stampNs, extractFeatures(*scan, c), true, {0, 0, 0}, Pose{}};
}

// Maps the room, then loses its place: while blind, the prediction slips 2 m along x and 1 m along y.
// Then it sees the room again from where it really is.
std::vector<MappingResult> slip(MapOptimization& m, const Config& c) {
  std::vector<MappingResult> results;
  const auto add = [&](double t, double x, double y, double dx, double dy, bool blind) {
    auto in = scanAt(c, t, x, y);
    in.predicted->x = float(x + dx), in.predicted->y = float(y + dy);
    if (blind) in.features = {};
    if (const auto r = m.add(in)) results.push_back(*r);
  };
  for (int i = 0; i <= 20; ++i) add(100 + 0.1 * i, 0.1 * i, 0, 0, 0, false);
  for (int i = 1; i <= 10; ++i) add(140 + 0.1 * i, 2, 0, 0.2 * i, 0.1 * i, true);
  for (int i = 0; i <= 25; ++i) add(142 + 0.1 * i, 2 - 0.05 * i, 0, 2, 1, false);
  return results;
}
Config slipConfig() {
  Config c = boxConfig();
  c.surroundingKeyframeSearchRadius = 1;  // so that ordinary matching cannot see the old part of the map
  return c;
}

}  // namespace

TEST(LoopClosure, FindsTheNearestOldPlace) {
  const auto k = outAndBack(80);  // now at x = 20
  const auto loop = findLoop(k, {});
  ASSERT_TRUE(loop);
  EXPECT_EQ(loop->now, k.size() - 1);
  EXPECT_EQ(loop->before, 20u);
  ASSERT_FALSE(loop->beforeArea.empty());
  EXPECT_EQ(loop->beforeArea.front(), 0u);
  EXPECT_EQ(loop->beforeArea.back(), 45u);
}
TEST(LoopClosure, IgnoresRecentAndDistantPlaces) {
  EXPECT_FALSE(findLoop({}, {}));
  EXPECT_FALSE(findLoop(outAndBack(0), {}));
  Config c;
  c.historyKeyframeSearchTimeDiff = 90;
  EXPECT_FALSE(findLoop(outAndBack(30), c));
  c = {};
  c.historyKeyframeSearchRadius = 1.5;
  EXPECT_FALSE(findLoop(outAndBack(80), c));
}
TEST(LoopClosure, AreaNeverIncludesRecentKeyframes) {
  const auto k = outAndBack(25);  // turned round 25 s ago
  const auto loop = findLoop(k, {});
  ASSERT_TRUE(loop);
  for (const auto i : loop->beforeArea) EXPECT_GT(k.back().stampNs - k[i].stampNs, std::int64_t(30e9));
}
TEST(LoopClosure, AreaSpansTheSameGroundForDenseKeyframes) {
  std::vector<Keyframe> k;
  for (int i = 0; i <= 600; ++i) k.push_back(at(i * 0.1, i * 0.1f));
  k.push_back(at(200, 30));
  const auto loop = findLoop(k, {});
  ASSERT_TRUE(loop);
  EXPECT_EQ(loop->before, 300u);
  EXPECT_LE(loop->beforeArea.size(), 51u);
  EXPECT_LT(k[loop->beforeArea.front()].pose.x, 7);
  EXPECT_GT(k[loop->beforeArea.back()].pose.x, 53);
}

TEST(LoopClosure, RecoversAnOffset) {
  const auto area = seen(0, 0), scan = seen(1, 0.5, 0.2);
  const Eigen::Affine3f error = pcl::getTransformation(1.5f, -1, 0.2f, 0, 0, 0.05f);
  const auto fix = matchPlaces(moved(scan, error), area, {});
  ASSERT_TRUE(fix);
  const Eigen::Affine3f left = *fix * error;
  EXPECT_LT((left * Eigen::Vector3f(1, 0.5, 0) - Eigen::Vector3f(1, 0.5, 0)).norm(), 0.06);
  EXPECT_LT(Eigen::AngleAxisf(left.rotation()).angle(), 0.01);
}
TEST(LoopClosure, PartsNeverSeenBeforeDoNotSpoilAMatch) {
  auto scan = seen(0.5, 0);
  const std::size_t known = scan.size();
  for (std::size_t i = 0; i < known / 5; ++i) {  // a sixth of the scan is 20 m outside the old map
    auto p = scan[i];
    p.x += 30;
    scan.push_back(p);
  }
  EXPECT_TRUE(matchPlaces(scan, seen(0, 0), {}));
}
TEST(LoopClosure, RejectsADifferentPlace) {
  MapCloud corridor;  // long parallel walls 3 m apart
  for (int i = 0; i < 4000; ++i) {
    pcl::PointXYZI p;
    p.x = -20 + 0.01f * i, p.y = i % 2 ? 1.5f : -1.5f, p.z = 0.1f * (i % 20) - 1, p.intensity = 0;
    corridor.push_back(p);
  }
  EXPECT_FALSE(matchPlaces(corridor, seen(0, 0), {}));
  EXPECT_FALSE(matchPlaces(seen(0, 0), corridor, {}));
}
TEST(LoopClosure, RejectsACorridorThatLooksTheSameAllAlong) {
  MapCloud corridor;  // floor and two walls, 40 m long
  for (int i = 0; i <= 200; ++i)
    for (int j = 0; j < 30; ++j) {
      pcl::PointXYZI p;
      p.x = 0.2f * i,
      p.y = j < 10   ? -1.5f
            : j < 20 ? 1.5f
                     : -1.5f + 0.3f * (j - 20),
      p.z = j < 20 ? 0.25f * (j % 10) : 0, p.intensity = 0;
      corridor.push_back(p);
    }
  MapCloud part;
  for (const auto& p : corridor)
    if (p.x > 10 && p.x < 30) part.push_back(p);
  Config c;
  c.mappingSurfLeafSize = 0.1f;
  EXPECT_FALSE(matchPlaces(moved(part, Eigen::Affine3f(Eigen::Translation3f(3, 0.2f, 0))), corridor, c));
}
TEST(LoopClosure, RejectsTooFewPoints) {
  MapCloud few;
  for (int i = 0; i < 100; ++i) few.push_back(seen(0, 0)[i]);
  EXPECT_FALSE(matchPlaces(few, seen(0, 0), {}));
  EXPECT_FALSE(matchPlaces(seen(0, 0), few, {}));
  EXPECT_FALSE(matchPlaces({}, {}, {}));
}

TEST(LoopClosure, CorrectsTheMap) {
  auto c = slipConfig();
  c.loopClosureEnableFlag = false;
  MapOptimization off(c);
  slip(off, c);
  EXPECT_TRUE(off.loops().empty());
  EXPECT_NEAR(off.keyframes().back().pose.x - 2, 2 - 1.2, 0.3);  // the slip stays in the map

  c.loopClosureEnableFlag = true;
  MapOptimization on(c);
  slip(on, c);
  ASSERT_FALSE(on.loops().empty());
  const auto& last = on.keyframes().back();
  EXPECT_NEAR(last.pose.x, 2 - 0.5 * (last.stampNs / 1e9 - 142), 0.1);
  EXPECT_NEAR(last.pose.y, 0, 0.1);
  EXPECT_NEAR(on.keyframes().front().pose.x, 0, 0.02);  // the start stays put
}
TEST(LoopClosure, ScanMatchingOutputNeverJumps) {
  // IMU preintegration would mistake a jump for motion.
  auto c = slipConfig();
  MapOptimization on(c);
  const auto with = slip(on, c);
  c.loopClosureEnableFlag = false;
  MapOptimization off(c);
  const auto without = slip(off, c);
  ASSERT_FALSE(on.loops().empty());
  ASSERT_EQ(with.size(), without.size());
  const double corrected = without.back().pose.x - with.back().pose.x;
  EXPECT_GT(corrected, 1);
  // The correction bends the last few steps too, so the next scan settles by a small part of it.
  for (std::size_t i = 0; i < with.size(); ++i) {
    EXPECT_NEAR(with[i].incremental.x, without[i].incremental.x, 0.25 * corrected) << i;
    EXPECT_NEAR(with[i].incremental.y, without[i].incremental.y, 0.25 * corrected) << i;
  }
}
TEST(LoopClosure, ForcingClosesWhatTheSearchMisses) {
  auto c = slipConfig();
  c.historyKeyframeSearchTimeDiff = 10;
  c.loopClosureEnableFlag = false;
  MapOptimization m(c);
  slip(m, c);
  const auto forced = m.forceClosure();
  EXPECT_EQ(forced.how, ForcedClosure::ClearMatch) << describe(forced);
  EXPECT_NEAR(forced.moved, std::hypot(2, 1), 0.3);
  const auto& last = m.keyframes().back();
  EXPECT_NEAR(last.pose.x, 2 - 0.5 * (last.stampNs / 1e9 - 142), 0.1);
  EXPECT_NEAR(last.pose.y, 0, 0.1);
  EXPECT_NEAR(m.keyframes().front().pose.x, 0, 0.02);
  EXPECT_EQ(m.forceClosure().how, ForcedClosure::AlreadyClosed);  // once is enough
}
TEST(LoopClosure, ForcingUsesPositionsWhenScansDoNotMatch) {
  auto c = slipConfig();
  c.historyKeyframeSearchTimeDiff = 10;
  c.loopClosureEnableFlag = false;
  MapOptimization m(c);
  for (int i = 0; i <= 60; ++i) {  // sees the room at first, then nothing while it seems to drive 6 m away
    auto in = scanAt(c, 100 + i, 0, 0);
    in.predicted->x = float(0.1 * i), in.predicted->z = 0.01f * float(i);
    if (i > 5) in.features = {};
    m.add(in);
  }
  const auto was = m.keyframes().back().pose;
  ASSERT_GT(was.x, 4);
  const auto forced = m.forceClosure();
  EXPECT_EQ(forced.how, ForcedClosure::PositionOnly);
  const auto now = m.keyframes().back().pose, first = m.keyframes().front().pose;
  EXPECT_LT(std::hypot(now.x - first.x, now.y - first.y, now.z - first.z), 0.35 * was.x);
  EXPECT_NE(describe(forced).find("position only"), std::string::npos);
}
TEST(LoopClosure, ForcingNeedsALoopLongEnough) {
  auto c = slipConfig();
  MapOptimization m(c);
  EXPECT_EQ(m.forceClosure().how, ForcedClosure::TooShort);
  c.historyKeyframeSearchTimeDiff = 100;
  MapOptimization n(c);
  slip(n, c);
  EXPECT_EQ(n.forceClosure().how, ForcedClosure::TooShort);
}
TEST(LoopClosure, ForcesOnlyWhenAskedAndReadToTheEnd) {
  Config c = boxConfig();
  c.historyKeyframeSearchTimeDiff = 1;
  c.surroundingkeyframeAddingDistThreshold = 0.1f;
  const auto run = [&](bool force, bool complete) {
    c.loopClosureForce = force;
    c.loopClosureEnableFlag = false;
    Mapper m(c);
    for (int i = -50; i <= 1600; ++i) {  // out and back
      m.addImu(imuAt(100 + i * 0.002));
      if (i >= 0 && i % 50 == 0 && i < 1500) m.addScan(boxScan(100 + i * 0.002, 0.05 * (i < 750 ? i / 50 : 30 - i / 50), 0));
    }
    m.finish(complete);
    return m.forcedClosure().how;
  };
  EXPECT_EQ(run(true, true), ForcedClosure::ClearMatch);
  EXPECT_EQ(run(true, false), ForcedClosure::NotAsked);
  EXPECT_EQ(run(false, true), ForcedClosure::NotAsked);
}
TEST(Misclosure, MeasuresTheSlipWithoutChangingThePath) {
  auto c = slipConfig();
  c.historyKeyframeSearchTimeDiff = 10;
  c.loopClosureEnableFlag = false;
  MapOptimization m(c);
  slip(m, c);
  const auto was = m.keyframes();
  const auto found = m.misclosure();
  EXPECT_EQ(found.how, Misclosure::ClearMatch);
  const auto& last = was.back();
  EXPECT_NEAR(found.error.x(), last.pose.x - (2 - 0.5 * (last.stampNs / 1e9 - 142)), 0.1);
  EXPECT_NEAR(found.error.y(), last.pose.y, 0.1);
  EXPECT_NEAR(found.error.z(), 0, 0.05);
  EXPECT_GT(found.error.norm(), 2);
  for (std::size_t i = 0; i < was.size(); ++i) ASSERT_EQ(was[i].pose.x, m.keyframes()[i].pose.x);

  m.distribute(found.error);
  EXPECT_NEAR(m.keyframes().back().pose.x, 2 - 0.5 * (last.stampNs / 1e9 - 142), 0.1);  // where it really was
  EXPECT_NEAR(m.keyframes().back().pose.y, 0, 0.1);
}
TEST(Misclosure, IsSpreadByDistanceTravelled) {
  auto c = slipConfig();
  c.loopClosureEnableFlag = false;
  MapOptimization m(c);
  slip(m, c);
  const auto was = m.keyframes();
  const Eigen::Vector3d error(0.4, -0.2, 0.1);
  m.distribute(error);
  const auto& now = m.keyframes();
  double total = 0, way = 0;
  const auto step = [&](std::size_t i) {
    const Pose &a = was[i - 1].pose, &b = was[i].pose;
    return std::sqrt(std::pow(a.x - b.x, 2) + std::pow(a.y - b.y, 2) + std::pow(a.z - b.z, 2));
  };
  for (std::size_t i = 1; i < was.size(); ++i) total += step(i);
  for (std::size_t i = 0; i < was.size(); ++i) {
    if (i > 0) way += step(i);
    ASSERT_NEAR(was[i].pose.x - now[i].pose.x, error.x() * way / total, 1e-5) << i;
    ASSERT_NEAR(was[i].pose.y - now[i].pose.y, error.y() * way / total, 1e-5) << i;
    ASSERT_NEAR(was[i].pose.z - now[i].pose.z, error.z() * way / total, 1e-5) << i;
    ASSERT_EQ(was[i].pose.yaw, now[i].pose.yaw);
  }
}
TEST(Misclosure, IsNotClaimedWhereTheEndLooksDifferent) {
  auto c = slipConfig();
  c.historyKeyframeSearchTimeDiff = 10;
  c.loopClosureEnableFlag = false;
  MapOptimization m(c);
  EXPECT_EQ(m.misclosure().how, Misclosure::TooShort);
  for (int i = 0; i <= 60; ++i) {
    auto in = scanAt(c, 100 + i, 0, 0);
    in.predicted->x = float(0.1 * i);
    if (i > 5) in.features = {};
    m.add(in);
  }
  const auto found = m.misclosure();
  EXPECT_EQ(found.how, Misclosure::NoMatch);
  EXPECT_NEAR(found.error.x(), m.keyframes().back().pose.x - m.keyframes().front().pose.x, 1e-4);
}
TEST(Misclosure, IsNotClaimedForARecordingThatEndsElsewhere) {
  auto c = slipConfig();
  c.historyKeyframeSearchTimeDiff = 10;
  c.loopClosureEnableFlag = false;
  MapOptimization m(c);
  for (int i = 0; i <= 50; ++i) {  // 20 m on, in a room just like the first
    auto in = scanAt(c, 100 + i, 0, 0);
    in.predicted->x = float(0.4 * i);
    if (i > 2 && i < 50) in.features = {};
    m.add(in);
  }
  ASSERT_GT(m.keyframes().back().pose.x, 15);
  const auto found = m.misclosure();
  EXPECT_EQ(found.how, Misclosure::NoMatch) << found.error.transpose() << ", path " << found.length;
}
TEST(Misclosure, IsSpreadOnlyWhenAskedAndReadToTheEnd) {
  Config c = boxConfig();
  c.historyKeyframeSearchTimeDiff = 1;
  c.surroundingkeyframeAddingDistThreshold = 0.1f;
  c.loopClosureEnableFlag = false;
  c.misclosure = {0.3, 0, -0.1};
  const auto run = [&](bool distribute, bool complete) {
    c.misclosureDistribute = distribute;
    Mapper m(c);
    for (int i = -50; i <= 1600; ++i) {  // out and back
      m.addImu(imuAt(100 + i * 0.002));
      if (i >= 0 && i % 50 == 0 && i < 1500) m.addScan(boxScan(100 + i * 0.002, 0.05 * (i < 750 ? i / 50 : 30 - i / 50), 0));
    }
    m.finish(complete);
    return toMap(m);
  };
  const Map off = run(false, true), on = run(true, true), stopped = run(true, false);
  EXPECT_EQ(off.misclosure.how, Misclosure::ClearMatch);
  EXPECT_LT(off.misclosure.error.norm(), 0.05);
  EXPECT_TRUE(off.misclosure.corrected.isZero() && !off.misclosure.worthSpreading());
  EXPECT_LT((on.misclosure.corrected - c.misclosure).norm(), 1e-5);
  EXPECT_LT((off.trajectory.back().position - on.trajectory.back().position - c.misclosure).norm(), 1e-5);
  EXPECT_EQ(off.trajectory.front().position, on.trajectory.front().position);
  EXPECT_NE(off.cloud->back().x, on.cloud->back().x);  // the points go along
  EXPECT_EQ(stopped.misclosure.how, Misclosure::NotMeasured);
  EXPECT_TRUE(stopped.misclosure.corrected.isZero());
  EXPECT_EQ(off.trajectory.back().position, stopped.trajectory.back().position);
}
TEST(Misclosure, IsDescribedInTheMapsUnits) {
  Misclosure m;
  EXPECT_EQ(describe(m, unitOf(Units::Metres, 0)), "");
  m.how = Misclosure::ClearMatch, m.error = {0.3, 0, 0.4}, m.length = 850;
  EXPECT_EQ(describe(m, unitOf(Units::Metres, 0)), "Misclosure 0.500 m (1:1700).");
  EXPECT_TRUE(m.worthSpreading());
  m.corrected = {0.3, 0, 0.39};
  EXPECT_EQ(describe(m, unitOf(Units::UsSurveyFeet, 0)),
            "Misclosure 1.640 US ft (1:1700). 1.614 US ft spread along the path: 0.033 US ft left.");
}
TEST(Misclosure, SaysWhenTheGapIsReal) {
  const LengthUnit metres = unitOf(Units::Metres, 0);
  Misclosure m;
  EXPECT_EQ(describeGap(m, 7.7, metres), "");
  m.how = Misclosure::ClearMatch, m.error = {0.02, 0, 0.01}, m.length = 548;
  EXPECT_NE(describeGap(m, 7.715, metres).find("The recording ended 7.7"), std::string::npos);
  EXPECT_EQ(describeGap(m, 0.1, metres), "");  // back at the start
  m.error = {1, 0, 0};
  EXPECT_EQ(describeGap(m, 7.7, metres), "");  // drifted
  m.corrected = {1, 0, 0};
  EXPECT_NE(describeGap(m, 7.7, metres), "");
  m.how = Misclosure::WeakMatch;
  EXPECT_EQ(describeGap(m, 7.7, metres), "");  // not sure enough
}
TEST(LoopClosure, SearchesByRecordingTime) {
  auto c = slipConfig();
  c.loopClosureFrequency = 0.01f;  // every 100 s: the first search happens before there is a loop
  MapOptimization m(c);
  slip(m, c);
  EXPECT_TRUE(m.loops().empty());
}
TEST(LoopClosure, SameResultEveryRun) {
  auto c = slipConfig();
  MapOptimization a(c);
  c.numberOfCores = 1;
  MapOptimization b(c);
  slip(a, c);
  slip(b, c);
  ASSERT_EQ(a.loops().size(), b.loops().size());
  for (std::size_t i = 0; i < a.keyframes().size(); ++i) ASSERT_EQ(a.keyframes()[i].pose.x, b.keyframes()[i].pose.x);
}
TEST(LoopClosure, LongRecordings) {
  // Correcting the whole path recurses as deep as it is long, which needs more stack than programs get. And a start
  // held too loosely drowns in rounding errors, which GTSAM refuses to solve.
  Config c = boxConfig();
  c.loopClosureEnableFlag = false;
  MapOptimization m(c);
  constexpr int kCount = 6000, kStep = 20;
  const double radius = kCount * kStep / (2 * M_PI);  // once round, ending 5 m from the start
  for (int i = 0; i < kCount; ++i) {
    const double turn = 2 * M_PI * i / kCount;
    Pose p;
    p.x = float(radius * std::sin(turn) + 5.0 * i / kCount), p.y = float(radius * (1 - std::cos(turn))), p.yaw = float(turn);
    MappingInput in;
    in.stampNs = (1000LL + i) * 1000000000, in.imuAvailable = true, in.predicted = p;
    in.imuRollPitchYaw = {0, 0, float(turn)};
    m.add(in);
  }
  ASSERT_GT(m.keyframes().size(), std::size_t(kCount - 5));
  EXPECT_EQ(m.forceClosure().how, ForcedClosure::PositionOnly);
  EXPECT_NEAR(m.keyframes().back().pose.x, 0, 0.02);
  EXPECT_NEAR(m.keyframes().back().pose.y, 0, 0.02);
}
