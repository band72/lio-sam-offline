#include <gtest/gtest.h>

#include "measure.hpp"
using namespace lio_sam_offline;
using P = Eigen::Vector2d;

namespace {
const LengthUnit kMetres = unitOf(Units::Metres, 0), kFeet = unitOf(Units::UsSurveyFeet, 0);
}  // namespace

TEST(Measure, LengthIsTheSumOfTheLegs) {
  EXPECT_EQ(lengthOf({}), 0);
  EXPECT_EQ(lengthOf({MeasureKind::Distance, {P(1, 1)}}), 0);
  EXPECT_DOUBLE_EQ(lengthOf({MeasureKind::Distance, {P(1, 1), P(4, 5)}}), 5);
  EXPECT_DOUBLE_EQ(lengthOf({MeasureKind::Path, {P(0, 0), P(3, 4), P(3, 14)}}), 15);
}
TEST(Measure, AreaDoesNotDependOnDirection) {
  const std::vector<P> l{{0, 0}, {4, 0}, {4, 2}, {2, 2}, {2, 6}, {0, 6}};  // an L, so not convex
  EXPECT_DOUBLE_EQ(areaOf({MeasureKind::Area, l}), 16);
  EXPECT_DOUBLE_EQ(areaOf({MeasureKind::Area, {l.rbegin(), l.rend()}}), 16);
  EXPECT_DOUBLE_EQ(lengthOf({MeasureKind::Area, l}), 20);  // back to the start
  EXPECT_EQ(areaOf({MeasureKind::Area, {P(0, 0), P(1, 0)}}), 0);
  EXPECT_EQ(areaOf({MeasureKind::Path, l}), 0);
}
TEST(Measure, AreaKeepsItsPrecisionFarFromZero) {
  const P far(436500, 3352200);
  EXPECT_NEAR(areaOf({MeasureKind::Area, {far, far + P(0.1, 0), far + P(0.1, 0.1), far + P(0, 0.1)}}), 0.01, 1e-9);
}
TEST(Measure, SeesAnOutlineThatCrossesItself) {
  EXPECT_FALSE(crossesItself({MeasureKind::Area, {P(0, 0), P(1, 0), P(1, 1), P(0, 1)}}));
  EXPECT_TRUE(crossesItself({MeasureKind::Area, {P(0, 0), P(1, 1), P(1, 0), P(0, 1)}}));
  EXPECT_FALSE(crossesItself({MeasureKind::Path, {P(0, 0), P(1, 1), P(1, 0), P(0, 1)}}));  // which a path may
}
TEST(Measure, AzimuthIsClockwiseFromNorth) {
  EXPECT_DOUBLE_EQ(azimuth({0, 0}, {0, 1}), 0);
  EXPECT_DOUBLE_EQ(azimuth({0, 0}, {1, 0}), 90);
  EXPECT_DOUBLE_EQ(azimuth({0, 0}, {0, -1}), 180);
  EXPECT_DOUBLE_EQ(azimuth({0, 0}, {-1, 1}), 315);
}
TEST(Measure, TextHasTheUnit) {
  EXPECT_EQ(lengthText(12.345678, kMetres), "12.35 m");
  EXPECT_EQ(lengthText(1200.0 / 3937 * 100, kFeet), "100.00 US ft");
  EXPECT_EQ(areaText(250, kMetres), "250.00 m²");
  EXPECT_EQ(areaText(25000, kMetres), "25000.00 m² (2.500 ha)");
  const double foot = 1200.0 / 3937;
  EXPECT_EQ(areaText(100 * foot * foot, kFeet), "100.00 US ft²");
  EXPECT_EQ(areaText(43560 * foot * foot, kFeet), "43560.00 US ft² (1.000 acres)");
}
TEST(Measure, TableHasFullCoordinates) {
  const std::vector<Measurement> all{{MeasureKind::Distance, {P(0, 0), P(3, 4)}, true},
                                     {MeasureKind::Area, {P(0, 0), P(2, 0), P(2, 2)}, true}};
  EXPECT_EQ(measurementTable(all, {436500, 3352200}, kMetres),
            "number\tkind\tlength (m)\tarea (m²)\tcoordinates (m)\n"
            "1\tdistance\t5.000\t\t436500.000, 3352200.000; 436503.000, 3352204.000\n"
            "2\tarea\t6.828\t2.000\t436500.000, 3352200.000; 436502.000, 3352200.000; 436502.000, 3352202.000\n");
}
TEST(Measure, WithHeightsTheLengthIsAlongTheSlope) {
  const Measurement m{MeasureKind::Distance, {P(0, 0), P(3, 0)}, true, {1, 5}};
  EXPECT_DOUBLE_EQ(lengthOf(m), 5);
  EXPECT_DOUBLE_EQ(horizontalOf(m), 3);
  EXPECT_DOUBLE_EQ(riseOf(m), 4);
  EXPECT_DOUBLE_EQ(riseOf({MeasureKind::Distance, {P(0, 0), P(3, 0)}, true}), 0);
}
TEST(Measure, TableAddsColumnsOnlyForHeights) {
  const std::vector<Measurement> all{{MeasureKind::Distance, {P(0, 0), P(3, 0)}, true, {1, 5}},
                                     {MeasureKind::Distance, {P(0, 0), P(3, 4)}, true}};
  EXPECT_EQ(measurementTable(all, {100, 200}, kMetres, 10),
            "number\tkind\tlength (m)\tarea (m²)\thorizontal (m)\theight difference (m)\tcoordinates (m)\n"
            "1\tdistance 3D\t5.000\t\t3.000\t4.000\t100.000, 200.000, 11.000; 103.000, 200.000, 15.000\n"
            "2\tdistance\t5.000\t\t\t\t100.000, 200.000; 103.000, 204.000\n");
}
