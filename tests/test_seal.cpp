#include "lio_sam_offline/seal.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>

#include "../src/platform.hpp"
using namespace lio_sam_offline;
namespace fs = std::filesystem;

namespace {

class Seal : public testing::Test {
 protected:
  Seal() {
    fs::remove_all(dir_);
    fs::create_directories(dir_ / "other");
    write("map.las", "points");
    write("report 1.html", "<p>report");
  }
  ~Seal() override { fs::remove_all(dir_); }
  std::string at(const std::string& name) const { return (dir_ / name).string(); }
  void write(const std::string& name, const std::string& text) const { std::ofstream(at(name), std::ios::binary) << text; }
  std::string textOf(const std::string& path) const {
    std::ifstream in(path, std::ios::binary);
    std::stringstream all;
    all << in.rdbuf();
    return all.str();
  }
  static bool has(const std::string& in, const std::string& what) { return in.find(what) != std::string::npos; }
  Sealed seal() const { return sealFiles(who, {at("map.las"), at("report 1.html")}, at("signature.txt"), "dock", trail); }
  fs::path dir_ = fs::temp_directory_path() / ("lio_seal_" + std::to_string(platform::processId()));
  Signer who{"Leslie H. Doe", "LS0112", "Topographic survey of a dock", "Doe & Sons, LB 1234"};
  AuditTrail trail;
};

}  // namespace

TEST_F(Seal, HasWhatTheRuleAsksFor) {
  record(trail, {"run", "Mapped", "", "", {}, {}});
  const Sealed s = seal();
  const std::string text = textOf(at("signature.txt"));
  for (const auto& what : {who.name, who.psm, who.description, who.business, sha256("points") + "  map.las\n",
                           sha256("<p>report") + "  report 1.html\n", trail.fingerprint()})
    EXPECT_TRUE(has(text, what)) << what;
  EXPECT_FALSE(has(text, dir_.string()));  // it goes to others
  EXPECT_EQ(s.signature.sha256, sha256(text));
  EXPECT_EQ(s.page, at("signature-to-sign.html"));
  std::string page = textOf(s.page);
  for (const char* what : {"Leslie H. Doe", "LS0112", "Topographic survey of a dock", "Doe &amp; Sons, LB 1234", "report 1.html"})
    EXPECT_TRUE(has(page, what)) << what;
  for (const std::string gap : {"<span>", "</span>"})
    for (std::size_t i; (i = page.find(gap)) != std::string::npos;) page.erase(i, gap.size());
  EXPECT_TRUE(has(page, s.signature.sha256));
}

TEST_F(Seal, IsCheckedByTheStandardToolToo) {
  seal();
#ifndef _WIN32
  if (std::system("sha256sum --version > /dev/null 2>&1") != 0) GTEST_SKIP();
  const std::string check = "cd '" + dir_.string() + "' && sha256sum -c signature.txt > /dev/null 2>&1";
  EXPECT_EQ(std::system(check.c_str()), 0);
  write("map.las", "Points");
  EXPECT_NE(std::system(check.c_str()), 0);
#endif
}

TEST_F(Seal, NoticesEveryChange) {
  const Sealed s = seal();
  SealCheck c = checkSeal(at("signature.txt"), s.signature.sha256);
  EXPECT_TRUE(c.problems.empty());
  EXPECT_EQ(c.name, who.name);
  EXPECT_EQ(c.psm, who.psm);
  EXPECT_EQ(c.description, who.description);
  EXPECT_EQ(c.files, (std::vector<std::string>{"map.las", "report 1.html"}));
  std::string typed = s.signature.sha256;  // as somebody types it from the page
  std::transform(typed.begin(), typed.end(), typed.begin(), [](unsigned char x) { return char(std::toupper(x)); });
  for (std::size_t i = 56; i > 0; i -= 8) typed.insert(i, " ");
  EXPECT_TRUE(checkSeal(at("signature.txt"), typed).problems.empty());
  EXPECT_THROW(checkSeal(at("signature.txt"), "abc"), std::runtime_error);

  write("map.las", "Points");
  fs::remove(at("report 1.html"));
  c = checkSeal(at("signature.txt"));
  ASSERT_EQ(c.problems.size(), 2u);
  EXPECT_TRUE(has(c.problems[0], "map.las is not the file that was sealed"));
  EXPECT_TRUE(has(c.problems[1], "report 1.html is missing"));

  // A list made right again for the changed file is no longer the one that was signed.
  std::string text = textOf(at("signature.txt"));
  text.replace(text.find(sha256("points")), 64, sha256("Points"));
  text.erase(text.find(sha256("<p>report")));
  write("signature.txt", text);
  EXPECT_TRUE(checkSeal(at("signature.txt")).problems.empty());
  c = checkSeal(at("signature.txt"), s.signature.sha256);
  ASSERT_EQ(c.problems.size(), 1u);
  EXPECT_TRUE(has(c.problems[0], "not the one on the signed page"));
}

TEST_F(Seal, RefusesWhatWouldNotHold) {
  const auto fails = [&](const Signer& w, const std::vector<std::string>& files, const std::string& to, const std::string& why) {
    try {
      sealFiles(w, files, to);
    } catch (const std::runtime_error& e) {
      EXPECT_TRUE(has(e.what(), why)) << e.what();
      EXPECT_FALSE(fs::exists(at("signature.txt")));
      return;
    }
    ADD_FAILURE() << why;
  };
  write("other/MAP.las", "another");
  fails({"", "1", "d", ""}, {at("map.las")}, at("signature.txt"), "name of the surveyor");
  fails({"A", " ", "d", ""}, {at("map.las")}, at("signature.txt"), "PSM number");
  fails({"A", "1", "", ""}, {at("map.las")}, at("signature.txt"), "description");
  fails(who, {}, at("signature.txt"), "no files");
  fails(who, {at("none.las")}, at("signature.txt"), "none.las");
  fails(who, {at("other")}, at("signature.txt"), "is not a file");
  fails(who, {at("map.las"), at("other/MAP.las")}, at("signature.txt"), "two of the files");
  fails(who, {at("map.las")}, at("map.las"), ".txt");
  write("old.txt", "x");
  fails(who, {at("old.txt")}, at("old.txt"), "written over");
  EXPECT_EQ(textOf(at("old.txt")), "x");
  EXPECT_THROW(checkSeal(at("old.txt")), std::runtime_error);
  EXPECT_THROW(checkSeal(at("none.txt")), std::runtime_error);
}

TEST_F(Seal, TypedTextCannotAddFiles) {
  who.description = "Survey\n" + sha256("x") + "  extra.las\nPSM number: 9";
  seal();
  const SealCheck c = checkSeal(at("signature.txt"));
  EXPECT_EQ(c.files.size(), 2u);
  EXPECT_EQ(c.psm, "LS0112");
  // Nor does a list from elsewhere lead out of its folder.
  std::ofstream(at("signature.txt"), std::ios::app) << sha256("another") << "  ../secret\n";
  EXPECT_TRUE(has(checkSeal(at("signature.txt")).problems.at(0), "is not the name of a file beside"));
}

TEST_F(Seal, KnowsWhatChangedAfterItsExport) {
  record(trail, {"run", "", "", "", {}, {}});
  record(trail, {"export", "", "", "", {fingerprintFile(at("map.las"))}, {}});
  EXPECT_TRUE(notAsExported(trail, seal().files).empty());  // the report was not exported from here
  write("map.las", "Points");
  const auto notes = notAsExported(trail, seal().files);
  ASSERT_EQ(notes.size(), 1u);
  EXPECT_TRUE(has(notes[0], "map.las is not as it was exported last, in step 2"));
  record(trail, {"export", "", "", "", {fingerprintFile(at("map.las"))}, {}});
  EXPECT_TRUE(notAsExported(trail, seal().files).empty());
}
