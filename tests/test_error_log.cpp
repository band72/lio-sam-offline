// Every error is kept in one log.
#include <gtest/gtest.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>

#include "error_log.hpp"

using namespace lio_sam_offline;
namespace fs = std::filesystem;

namespace {

// For the whole test program and the programs it runs: the tests never write to the real log.
const bool kAside = [] {
  ::setenv("LIO_SAM_ERROR_LOG", (std::filesystem::temp_directory_path() / "lio_sam_test_errors.csv").c_str(), 0);
  return true;
}();

// Puts an environment variable back as it was.
struct Restore {
  explicit Restore(const char* name) : name_(name) {
    if (const char* v = std::getenv(name)) value_ = v, had_ = true;
  }
  ~Restore() { had_ ? ::setenv(name_, value_.c_str(), 1) : ::unsetenv(name_); }
  const char* name_;
  std::string value_;
  bool had_ = false;
};

std::string fresh(const char* name) {
  const auto path = std::filesystem::temp_directory_path() / name;
  std::filesystem::remove(path);
  return path.string();
}

std::string contents(const std::string& path) {
  std::stringstream text;
  text << std::ifstream(path).rdbuf();
  return text.str();
}

}  // namespace

TEST(ErrorLog, KeepsWhatWentWrongAndReadsItBack) {
  const std::string log = fresh("lio_errors_a.csv");
  logError({"", "lio-sam-offline adjust", "run1", "the landmarks, \"A\" and B, must be\nmore than 1 m apart"}, log);
  logError({"", "viewer: Adjusting", "run2", "second"}, log);
  const auto all = readErrorLog(log);
  ASSERT_EQ(all.size(), 2u);
  EXPECT_EQ(all[0].where, "lio-sam-offline adjust");
  EXPECT_EQ(all[0].about, "run1");
  EXPECT_EQ(all[0].message, "the landmarks, \"A\" and B, must be more than 1 m apart");
  EXPECT_EQ(all[0].time.size(), 20u) << all[0].time;  // 2027-01-01T12:00:00Z
  EXPECT_EQ(all[1].message, "second");
  EXPECT_EQ(contents(log).substr(0, 28), "time_utc,where,about,message");
}

TEST(ErrorLog, CutsPathsButNotTopicsInWhatWentWrong) {
  const std::string log = fresh("lio_errors_paths.csv");
  const fs::path bag = fs::temp_directory_path() / "lio_paths_here" / "run 1.bag";
  fs::create_directories(bag.parent_path());
  logError({"", "viewer", "", bag.string() + ": no IMU topic '/imu_correct'; it has /imu/data, /nav/filtered_imu/data"}, log);
  logError({"", "viewer", "", "cannot open " + (fs::temp_directory_path() / "no-such-map").string()}, log);
  const auto all = readErrorLog(log);
  ASSERT_EQ(all.size(), 2u);
  EXPECT_EQ(all[0].message, "run 1.bag: no IMU topic '/imu_correct'; it has /imu/data, /nav/filtered_imu/data");
  EXPECT_EQ(all[1].message, "cannot open no-such-map");
  fs::remove_all(bag.parent_path());
}

TEST(ErrorLog, KeepsTheLastTwoThousand) {
  const std::string log = fresh("lio_errors_b.csv");
  for (int i = 0; i < kErrorsKept + 5; ++i) logError({"", "test", "", std::to_string(i)}, log);
  const auto all = readErrorLog(log);
  ASSERT_EQ(all.size(), std::size_t(kErrorsKept));
  EXPECT_EQ(all.front().message, "5");
  EXPECT_EQ(all.back().message, std::to_string(kErrorsKept + 4));
}

TEST(ErrorLog, ALogThatCannotBeWrittenIsNoSecondError) {
  EXPECT_NO_THROW(logError({"", "test", "", "lost"}, "/proc/no/such/errors.csv"));
  EXPECT_TRUE(readErrorLog(fresh("lio_errors_none.csv")).empty());
}

TEST(ErrorLog, IsWhereItIsToldOrInTheStateFolder) {
  const Restore log("LIO_SAM_ERROR_LOG"), state("XDG_STATE_HOME"), home("HOME");
  ::setenv("LIO_SAM_ERROR_LOG", "/tmp/elsewhere.csv", 1);
  EXPECT_EQ(errorLogPath(), "/tmp/elsewhere.csv");
  ::unsetenv("LIO_SAM_ERROR_LOG");
  ::setenv("XDG_STATE_HOME", "/tmp/state", 1);
  EXPECT_EQ(errorLogPath(), "/tmp/state/lio-sam-offline/errors.csv");
  ::unsetenv("XDG_STATE_HOME");
  ::setenv("HOME", "/home/someone", 1);
  EXPECT_EQ(errorLogPath(), "/home/someone/.local/state/lio-sam-offline/errors.csv");
}

TEST(ErrorLog, ExportsAsCsvOrSafeHtml) {
  const std::string log = fresh("lio_errors_c.csv");
  logError({"", "viewer: Reading", "a<b>.bag", "cannot read <script>"}, log);
  const auto all = readErrorLog(log);
  const std::string html = fresh("lio_errors_c.html"), csv = fresh("lio_errors_c2.csv");
  exportErrorLog(all, html);
  exportErrorLog(all, csv);
  EXPECT_NE(contents(html).find("cannot read &lt;script&gt;"), std::string::npos);
  EXPECT_EQ(contents(html).find("<script>"), std::string::npos);
  EXPECT_EQ(readErrorLog(csv).at(0).message, "cannot read <script>");
  EXPECT_THROW(exportErrorLog(all, fresh("lio_errors_c.txt")), std::runtime_error);
}

TEST(ErrorLogCommandLine, KeepsTheErrorThatEndsACommand) {
  const std::string log = fresh("lio_errors_cli.csv"), said = fresh("lio_errors_cli.txt");
  const std::string map = (std::filesystem::temp_directory_path() / "lio_no_such_map").string();
  const int status = std::system(
      ("LIO_SAM_ERROR_LOG=\"" + log + "\" \"" LIO_SAM_PROGRAM "\" export \"" + map + "\" --out x.ply > \"" + said + "\" 2>&1")
          .c_str());
  EXPECT_NE(status, 0);
  const auto all = readErrorLog(log);
  ASSERT_EQ(all.size(), 1u) << contents(said);
  EXPECT_EQ(all[0].where, "lio-sam-offline export");
  EXPECT_EQ(all[0].about, "lio_no_such_map");
  // The terminal says where; the log keeps the file name.
  std::string shown = contents(said);
  const std::string folder = std::filesystem::temp_directory_path().string() + "/";
  for (std::size_t at; (at = shown.find(folder)) != std::string::npos;) shown.erase(at, folder.size());
  EXPECT_NE(shown.find("error: " + all[0].message), std::string::npos) << contents(said);
  EXPECT_EQ(all[0].message.find(folder), std::string::npos) << all[0].message;
  // A wrong command line is not an error of the work: the usage says what to type.
  EXPECT_NE(std::system(("LIO_SAM_ERROR_LOG=\"" + log + "\" \"" LIO_SAM_PROGRAM "\" export > /dev/null 2>&1").c_str()), 0);
  EXPECT_EQ(readErrorLog(log).size(), 1u);
}
