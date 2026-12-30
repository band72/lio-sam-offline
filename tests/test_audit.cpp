#include "lio_sam_offline/audit.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <sstream>

#include "../src/platform.hpp"
#include "lio_sam_offline/map_io.hpp"
#include "lio_sam_offline/path_edit.hpp"
#include "lio_sam_offline/report.hpp"
#include "map_maker.hpp"
#include "profile.hpp"
using namespace lio_sam_offline;
using Eigen::Vector3d;
namespace fs = std::filesystem;

namespace {

class Audit : public testing::Test {
 protected:
  Audit() {
    fs::remove_all(dir_);
    fs::create_directories(dir_);
    std::vector<TrajectoryPoint> path;
    for (int k = 0; k <= 20; ++k)
      path.push_back({1700000000.0 + k, {double(k), 0, 0}, {0, 0, 0}, 1700000000000000000 + k * std::int64_t{1000000000}});
    map = makeMap(path, {{0, 1, 0}}, {{0, -1, 0}});
    map.origin = Vector3d(500000, 4600000, 100);
    map.landmarks = {point("CP1", 5, false), point("CHK1", 10, true), point("CHK2", 18, true)};
  }
  ~Audit() override { fs::remove_all(dir_); }
  static Landmark point(const std::string& name, std::size_t k, bool check) {
    Landmark l;
    l.name = name, l.seen = {{k, {0, 1, 0}}}, l.check = check;
    l.surveyed = Vector3d(500000.0 + double(k), 4600001, 100.05);
    return l;
  }
  std::string at(const std::string& name) const { return (dir_ / name).string(); }
  static std::string textOf(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    std::stringstream all;
    all << in.rdbuf();
    return all.str();
  }
  static bool has(const std::string& in, const std::string& what) { return in.find(what) != std::string::npos; }
  fs::path dir_ = fs::temp_directory_path() / ("lio_audit_" + std::to_string(platform::processId()));
  Map map;
};

}  // namespace

TEST_F(Audit, HashesAsTheStandardSays) {
  EXPECT_EQ(sha256(""), "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
  EXPECT_EQ(sha256("abc"), "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
  EXPECT_EQ(sha256("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq"),
            "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
  EXPECT_EQ(sha256(std::string(1000000, 'a')), "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0");
  std::ofstream(at("big"), std::ios::binary) << std::string(3000001, 'x');  // more than is read at once
  const auto f = fingerprint(at("big"));
  ASSERT_EQ(f.size(), 1u);
  EXPECT_EQ(f[0].name, "big");
  EXPECT_EQ(f[0].bytes, 3000001u);
  EXPECT_EQ(f[0].sha256, sha256(std::string(3000001, 'x')));
  EXPECT_THROW(fingerprint(at("none")), std::runtime_error);
}

TEST_F(Audit, KeepsEveryCellAsItWasWritten) {
  AuditTrail t;
  record(t, {"run",
             "Details, with \"quotes\"\nand a new line",
             "a, b",
             "Jane \"J\" Doe",
             {{"a;b.mcap", 12, sha256("x")}, {"c.csv", 3, sha256("y")}},
             {}});
  record(t, {"reason", "", "because", "", {}, {1, 7}});
  const auto s = t.steps();
  ASSERT_EQ(s.size(), 2u);
  EXPECT_EQ(s[0].details, "Details, with \"quotes\" and a new line");
  EXPECT_EQ(s[0].reason, "a, b");
  EXPECT_EQ(s[0].by.rfind("Jane \"J\" Doe (", 0), 0u);
  EXPECT_TRUE(has(s[0].by, "@"));
  EXPECT_TRUE(has(s[0].program, "lio-sam-offline "));
  EXPECT_EQ(s[0].time.size(), 20u);
  ASSERT_EQ(s[0].files.size(), 2u);
  EXPECT_EQ(s[0].files[1].name, "c.csv");
  EXPECT_EQ(s[0].files[1].bytes, 3u);
  EXPECT_EQ(s[0].files[1].sha256, sha256("y"));
  EXPECT_EQ(s[1].about, (std::vector<std::size_t>{1, 7}));
  EXPECT_EQ(s[1].previous, s[0].sha256);
  EXPECT_EQ(t.fingerprint(), s[1].sha256);
  EXPECT_TRUE(checkTrail(t).empty());
}

TEST_F(Audit, AnyChangeBreaksTheChain) {
  AuditTrail t;
  for (int i = 0; i < 5; ++i) record(t, {i ? "adjust" : "run", "step " + std::to_string(i), "", "", {}, {}});
  ASSERT_TRUE(checkTrail(t).empty());
  AuditTrail changed = t;
  changed.lines[2].replace(changed.lines[2].find("step 2"), 6, "step X");
  ASSERT_EQ(checkTrail(changed).size(), 1u);
  EXPECT_TRUE(has(checkTrail(changed)[0], "Step 3"));
  // With its hash made right again, the next one no longer fits.
  auto& line = changed.lines[2];
  line = line.substr(0, line.rfind(',') + 1) + sha256(line.substr(0, line.rfind(',')));
  ASSERT_EQ(checkTrail(changed).size(), 1u);
  EXPECT_TRUE(has(checkTrail(changed)[0], "Step 4"));
  AuditTrail removed = t;
  removed.lines.erase(removed.lines.begin() + 1);
  EXPECT_FALSE(checkTrail(removed).empty());
  AuditTrail swapped = t;
  std::swap(swapped.lines[1], swapped.lines[2]);
  EXPECT_FALSE(checkTrail(swapped).empty());
  // Cutting off the end only shows against a fingerprint kept elsewhere.
  AuditTrail cut = t;
  cut.lines.pop_back();
  EXPECT_TRUE(checkTrail(cut).empty());
  EXPECT_EQ(stepWith(t, t.fingerprint()), 5u);
  EXPECT_EQ(stepWith(cut, t.fingerprint()), 0u);
}

TEST_F(Audit, SaysWhereThePathMovedAndWhatThatDidToTheCheckPoints) {
  AuditTrail t;
  const Map moved = moveStretch(map, {8, 12}, {{0.1, 0, -0.2}, {0, 0, 0}}, 0);
  record(t, {"edit", "Moved", "", "", {}, {}}, &map, &moved);
  const auto s = t.steps();
  ASSERT_EQ(s.size(), 2u);
  EXPECT_EQ(s[0].step, "start");  // the map came without a trail
  EXPECT_EQ(s[1].from, "8");
  EXPECT_EQ(s[1].to, "12");
  EXPECT_EQ(s[1].fromTime, "1700000008.000000000");
  EXPECT_EQ(s[1].horizontal, "0.1000");
  EXPECT_EQ(s[1].height, "-0.2000");
  EXPECT_EQ(s[1].points, "CHK1 (check): E +0.0000 N +0.0000 H -0.0500 -> E +0.1000 N +0.0000 H -0.2500");
  const Map less = deleteStretch(map, {3, 6});
  record(t, {"delete", "Deleted", "", "", {}, {}}, &map, &less);
  EXPECT_EQ(t.steps()[2].from, "3");
  EXPECT_EQ(t.steps()[2].to, "6");
  EXPECT_EQ(t.steps()[2].horizontal, "");
}

TEST_F(Audit, DescribesLandmarkChanges) {
  Map after = map;
  after.landmarks[0].surveyed->z() = 100.25;
  setCorrections(after.landmarks[1], true, true);
  after.landmarks.erase(after.landmarks.begin() + 2);
  after.landmarks.push_back(point("NEW", 3, false));
  const std::string text = describeLandmarkChange(map, after);
  EXPECT_TRUE(has(
      text,
      "CP1: from surveyed at E 500005.0000 N 4600001.0000 H 100.0500, as control to surveyed at E 500005.0000 N 4600001.0000 H 100.2500"));
  EXPECT_TRUE(has(text, "as check to surveyed")) << text;
  EXPECT_TRUE(has(text, "Removed CHK2")) << text;
  EXPECT_TRUE(has(text, "Added NEW")) << text;
  EXPECT_TRUE(has(text, "seen from position 3")) << text;
}

TEST_F(Audit, KnowsWhichEditsHaveNoReason) {
  AuditTrail t;
  record(t, {"run", "", "", "", {}, {}});
  record(t, {"edit", "", "", "", {}, {}});
  record(t, {"heights", "", "", "", {}, {}});
  record(t, {"edit", "", "given at once", "", {}, {}});
  record(t, {"smooth", "", "", "", {}, {}});
  record(t, {"undo", "", "", "", {}, {3}});
  EXPECT_EQ(withoutReason(t), (std::vector<std::size_t>{2, 5}));
  record(t, {"reason", "", "drift", "", {}, {2, 5}});
  EXPECT_TRUE(withoutReason(t).empty());
}

TEST_F(Audit, IsSavedWithTheMapAndGoesOn) {
  record(map.audit, {"run", "Mapped", "", "", {}, {}});
  const AuditTrail first = saveMap(map, at("a"));
  ASSERT_EQ(first.lines.size(), 2u);
  EXPECT_EQ(first.steps()[1].details, "Saved as a");
  const auto files = first.steps()[1].files;
  EXPECT_TRUE(std::any_of(files.begin(), files.end(), [](const AuditFile& f) { return f.name == "GlobalMap.pcd"; }));
  for (const auto& f : files) EXPECT_EQ(fingerprint(at("a/" + f.name))[0].sha256, f.sha256) << f.name;
  Map m = openMap(at("a"));
  EXPECT_EQ(m.audit.lines, first.lines);
  record(m.audit, {"adjust", "", "", "", {}, {}});
  const AuditTrail second = replaceMap(m, at("a"));
  EXPECT_TRUE(has(second.steps().back().details, "Saved over a."));
  EXPECT_EQ(readTrail(at("a")).lines, second.lines);
  EXPECT_EQ(readTrail(at("a/previous-version")).lines, first.lines);
  EXPECT_EQ(openMap(at("a")).audit.lines, second.lines);
  EXPECT_EQ(openMap(at("a/previous-version")).audit.lines, first.lines);
  EXPECT_TRUE(checkTrail(second).empty());
}

TEST_F(Audit, NoticesChangesFromOutside) {
  saveMap(map, at("a"));
  auto text = textOf(at("a/landmarks.csv"));
  text.replace(text.find("4600001"), 7, "4600002");
  std::ofstream(at("a/landmarks.csv"), std::ios::binary) << text;
  std::ofstream(at("a/loops.csv")) << "keyframe,earlier_keyframe\n";
  const auto problems = checkFiles(readTrail(at("a")), at("a"));
  ASSERT_EQ(problems.size(), 2u);
  EXPECT_TRUE(has(problems[0], "landmarks.csv was changed"));
  EXPECT_TRUE(has(problems[1], "loops.csv was added"));
  Map m = openMap(at("a"));
  EXPECT_EQ(m.audit.steps().back().step, "outside");
  EXPECT_TRUE(has(m.audit.steps().back().details, "landmarks.csv was changed"));
  // Saving does not wash it away.
  const AuditTrail t = replaceMap(m, at("a"));
  EXPECT_TRUE(checkFiles(t, at("a")).empty());
  EXPECT_TRUE(has(auditReport(t, "a", {}, true), "landmarks.csv was changed"));
}

TEST_F(Audit, NoticesAChangedTrail) {
  record(map.audit, {"run", "Mapped", "", "", {}, {}});
  saveMap(map, at("a"));
  auto text = textOf(at("a/audit-trail.csv"));
  text.replace(text.find("Mapped"), 6, "mapped");
  std::ofstream(at("a/audit-trail.csv"), std::ios::binary) << text;
  const Map m = openMap(at("a"));
  EXPECT_TRUE(has(m.audit.steps().back().details, "Step 1 of the audit trail was changed"));
  EXPECT_EQ(checkTrail(m.audit).size(), 1u);  // for good
}

TEST_F(Audit, TheReportListsEditsByHand) {
  AuditTrail t;
  const Map moved = moveStretch(map, {8, 12}, {{0, 0, 0.05}, {0, 0, 0}}, 0);
  record(t, {"run", "Mapped <b>", "", "", {{"drive.mcap", 5, sha256("drive")}}, {}});
  record(t, {"edit", "Moved it", "", "", {}, {}}, &map, &moved);
  record(t, {"edit", "Moved again", "", "", {}, {}}, &map, &moved);
  record(t, {"undo", "", "", "", {}, {3}});
  std::string html = auditReport(t, "Dock & pier", {}, false);
  EXPECT_TRUE(has(html, "Dock &amp; pier") && has(html, "Mapped &lt;b&gt;") && !has(html, "Mapped <b>"));
  EXPECT_TRUE(has(html, "No reason was given"));
  EXPECT_TRUE(has(html, "(undone in step 4)"));
  EXPECT_TRUE(has(html, "CHK1 (check)"));
  EXPECT_TRUE(has(html, sha256("drive")) && has(html, t.fingerprint()));
  record(t, {"reason", "", "Double floor at the ramp", "", {}, {2}});
  html = auditReport(t, "", {}, false);
  EXPECT_TRUE(!has(html, "No reason was given") && has(html, "Double floor at the ramp (given in step 5)"));
  exportTrail(t, "", {}, false, at("t.csv"));
  EXPECT_TRUE(has(textOf(at("t.csv")), t.lines[4]));
  EXPECT_THROW(auditReport({}, "", {}, false), std::runtime_error);
}

TEST_F(Audit, TheSurveyReportSaysThatThePathWasEdited) {
  const auto html = [](const Map& m) { return surveyReport(m, {}); };
  EXPECT_FALSE(has(html(map), "by hand"));
  EXPECT_TRUE(has(html(map), "Check points (independent)"));
  const Map moved = moveStretch(map, {8, 12}, {{0, 0, 0.05}, {0, 0, 0}}, 0);
  EXPECT_EQ(influenceOf(moved, moved.landmarks[1]), Influence::Edited);
  EXPECT_EQ(influenceOf(moved, moved.landmarks[2]), Influence::None);  // elsewhere
  saveMap(moved, at("a"));
  const Map m = openMap(at("a"));
  EXPECT_TRUE(has(html(m), "Lidar and IMU mapping (LIO-SAM), then edited by hand"));
  EXPECT_FALSE(has(html(m), "Check points (independent)"));
  EXPECT_TRUE(has(html(m), "Not known to be independent: the path was edited by hand where CHK1 was"));
  EXPECT_TRUE(has(html(m), m.audit.fingerprint()));
  Map later = map;  // a point placed after the edit was not there to be fitted
  later.landmarks.pop_back(), later.landmarks.pop_back();
  later = moveStretch(later, {8, 12}, {{0, 0, 0.05}, {0, 0, 0}}, 0);
  later.landmarks.push_back(point("CHK3", 10, true));
  EXPECT_EQ(influenceOf(later, later.landmarks.back()), Influence::None);
}

TEST_F(Audit, KeepsExportsWithoutSavingTheMapAgain) {
  AuditTrail t = saveMap(map, at("a"));
  std::ofstream(at("map.las")) << "points";
  record(t, {"export", "Map", "", "", {fingerprintFile(at("map.las"))}, {}});
  EXPECT_EQ(addToFolder(t, at("a")), "");
  Map m = openMap(at("a"));
  EXPECT_EQ(m.audit.lines, t.lines);  // and nothing looks changed from outside
  EXPECT_TRUE(checkFiles(m.audit, at("a")).empty());
  const std::string html = auditReport(m.audit, "", {}, true);
  EXPECT_TRUE(has(html, "Files exported and sealed") && has(html, sha256("points")));

  // Steps of others are never written over, and are not lost when the map is saved.
  AuditTrail other = t;
  record(other, {"export", "Path", "", "", {{"path.csv", 1, sha256("path")}}, {}});
  ASSERT_EQ(addToFolder(other, at("a")), "");
  record(m.audit, {"adjust", "", "", "", {}, {}});
  EXPECT_TRUE(has(addToFolder(m.audit, at("a")), "other steps"));
  EXPECT_EQ(readTrail(at("a")).lines, other.lines);
  const AuditTrail saved = replaceMap(m, at("a"));
  const auto steps = saved.steps();
  const auto& told = steps[steps.size() - 2];
  EXPECT_EQ(told.step, "outside");
  EXPECT_TRUE(has(told.details, "Exported") && has(told.details, "Path") && has(told.details, other.fingerprint()))
      << told.details;
  ASSERT_EQ(told.files.size(), 1u);
  EXPECT_EQ(told.files[0].sha256, sha256("path"));
  EXPECT_TRUE(checkTrail(saved).empty());
  EXPECT_EQ(replaceMap(openMap(at("a")), at("a")).lines.size(), saved.lines.size() + 1);  // told once

  fs::remove(at("a/audit-trail.csv"));  // a map from before there were trails is left as it is
  EXPECT_TRUE(has(addToFolder(t, at("a")), "no audit trail"));
  EXPECT_FALSE(fs::exists(at("a/audit-trail.csv")));
}
