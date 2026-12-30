#include "lio_sam_offline/seal.hpp"

#include <algorithm>
#include <cctype>
#include <ctime>
#include <filesystem>
#include <set>
#include <stdexcept>

#include "html.hpp"
#include "platform.hpp"
#include "text_file.hpp"

namespace lio_sam_offline {
namespace {

namespace fs = std::filesystem;

const char* const kTitle = "SIGNATURE FILE for signing and sealing electronic files";
const char* const kName = "Surveyor and mapper: ";
const char* const kPsm = "PSM number: ";
const char* const kDescription = "Description: ";

// On one line, without spaces around it. So nothing typed in can look like another line of the signature file.
std::string oneLine(const std::string& text) {
  std::string out;
  for (const char c : text) {
    const bool space = std::iscntrl(static_cast<unsigned char>(c)) || c == ' ';
    if (!space)
      out += c;
    else if (!out.empty() && out.back() != ' ')
      out += ' ';
  }
  if (!out.empty() && out.back() == ' ') out.pop_back();
  return out;
}

std::string lower(std::string text) {
  std::transform(text.begin(), text.end(), text.begin(), [](unsigned char c) { return char(std::tolower(c)); });
  return text;
}

bool isHash(const std::string& text) {
  return text.size() == 64 && text.find_first_not_of("0123456789abcdef") == std::string::npos;
}

std::string now() {
  const std::time_t t = std::time(nullptr);
  std::tm parts{};
  platform::utcTime(&t, &parts);
  char text[40];
  std::strftime(text, sizeof text, "%Y-%m-%d %H:%M:%S UTC", &parts);
  return text;
}

// In groups, which are easier to compare by eye. Copying gives it without gaps.
std::string grouped(const std::string& hash) {
  std::string out = "<code class=hash>";
  for (std::size_t i = 0; i < hash.size(); i += 8) out += "<span>" + hash.substr(i, 8) + "</span>";
  return out + "</code>";
}

std::string pageOf(const Signer& s, const Sealed& sealed, const std::string& made) {
  std::string out =
      "<!DOCTYPE html>\n<html lang=en><head><meta charset=utf-8><meta name=viewport content='width=device-width'>"
      "<title>Signature report: " +
      safe(sealed.signature.name) + "</title><style>" + kStyle +
      ".hash{font-size:15px;line-height:1.7}.hash span{display:inline-block;margin-right:9px}.files td,.files th{text-align:left}"
      ".files code{font-size:10.5px;overflow-wrap:anywhere}.by{display:flex;gap:20px;margin-top:20px;break-inside:avoid}"
      ".by table{flex:1;align-self:end}.by .seal{width:58mm;height:58mm;border:1px dashed #889;color:#777;font-size:12px;padding:4px}"
      "</style></head><body>\n<h1>Signature report</h1>\n"
      "<p>For electronic files that are signed and sealed with a signature file, as in Rule 5J-17.062(4), Florida Administrative "
      "Code.</p>\n";
  out += facts({{"Surveyor and mapper", safe(s.name)},
                {"PSM number", safe(s.psm)},
                {"Business", safe(s.business)},
                {"Documents", safe(s.description)},
                {"Signature file", safe(sealed.signature.name) + ", made " + safe(made)},
                {"Secure authentication code of the signature file (SHA-256)", grouped(sealed.signature.sha256)}});
  out +=
      "<div class=by><table class=sign><tr><td>Signature</td></tr><tr><td>Date</td></tr></table><div class=seal>Seal</div></div>\n"
      "<p>Not valid without the original signature and seal of a Florida licensed surveyor and mapper.</p>\n"
      "<h2>Files that the signature file lists</h2>\n<table class=files><thead><tr><th>File</th><th>Bytes</th><th>SHA-256</th></tr>"
      "</thead><tbody>\n";
  for (const auto& f : sealed.files)
    out +=
        "<tr><td>" + safe(f.name) + "</td><td>" + std::to_string(f.bytes) + "</td><td><code>" + f.sha256 + "</code></td></tr>\n";
  const std::string name = safe('"' + sealed.signature.name + '"');
  out +=
      "</tbody></table>\n<h2>How to check</h2>\n<p>The signature file is sealed if its SHA-256 is the one above. Each file that it "
      "lists is sealed if its SHA-256 is the one listed. With all of them in one folder:</p>\n<p><code>sha256sum " +
      name + "</code><br><code>sha256sum -c " + name +
      "</code> (says that some lines are not in its format: those are the heading)<br>or <code>lio-sam-offline check-seal " +
      name + "</code></p>\n</body></html>\n";
  return out;
}

}  // namespace

Sealed sealFiles(const Signer& typed, const std::vector<std::string>& files, const std::string& path, const std::string& map,
                 const AuditTrail& trail) {
  const Signer s{oneLine(typed.name), oneLine(typed.psm), oneLine(typed.description), oneLine(typed.business)};
  if (s.name.empty()) throw std::runtime_error("the name of the surveyor and mapper is missing");
  if (s.psm.empty()) throw std::runtime_error("the PSM number is missing");
  if (s.description.empty()) throw std::runtime_error("a brief description of the documents is missing");
  if (files.empty()) throw std::runtime_error("there are no files to seal");
  const fs::path to(path);
  Sealed out;
  out.page = (to.parent_path() / (to.stem().string() + "-to-sign.html")).string();
  if (lower(to.extension().string()) != ".txt")
    throw std::runtime_error(path + ": choose a .txt file name for the signature file");
  std::set<std::string> names;
  for (const auto& f : files) {
    const std::string name = fs::path(f).filename().string();
    if (!fs::is_regular_file(f)) throw std::runtime_error(f + ": is not a file that can be read");
    for (const auto& mine : {path, out.page})
      if (fs::absolute(f).lexically_normal() == fs::absolute(mine).lexically_normal() ||
          (fs::exists(mine) && fs::equivalent(f, mine)))
        throw std::runtime_error(name + ": would be written over; choose another name for the signature file");
    if (name != oneLine(name) || name.find('\\') != std::string::npos)
      throw std::runtime_error(name + ": rename it first; its name has characters that a signature file cannot hold");
    if (!names.insert(lower(name)).second)
      throw std::runtime_error(name + ": two of the files have this name, so a signature file cannot tell them apart");
  }
  for (const auto& f : files) out.files.push_back(fingerprintFile(f));

  const std::string made = now();
  std::string text = std::string(kTitle) + "\nAs in Rule 5J-17.062(4), Florida Administrative Code\n\n" + kName + s.name + "\n" +
                     kPsm + s.psm + "\n";
  if (!s.business.empty()) text += "Business: " + s.business + "\n";
  text += kDescription + s.description + "\n";
  if (!map.empty()) text += "Map: " + oneLine(map) + "\n";
  if (!trail.empty())
    text += "Audit trail of the map: " + std::to_string(trail.lines.size()) + " steps, fingerprint " + trail.fingerprint() + "\n";
  text += "Made: " + made + " with " + programVersion() +
          "\n\nEach file is identified by its secure authentication code (SHA-256) and its name:\n\n";
  for (const auto& f : out.files) text += f.sha256 + "  " + f.name + "\n";
  writeFile(path, text);
  out.signature = fingerprintFile(path);
  writeFile(out.page, pageOf(s, out, made));
  return out;
}

SealCheck checkSeal(const std::string& path, const std::string& expected) {
  SealCheck out;
  out.sha256 = fingerprintFile(path).sha256;
  std::string wanted;
  for (const char c : lower(expected))
    if (!std::isspace(static_cast<unsigned char>(c))) wanted += c;
  if (!wanted.empty() && !isHash(wanted)) throw std::runtime_error("the expected SHA-256 should be 64 digits and letters a to f");
  bool titled = false;
  const fs::path folder = fs::path(path).parent_path();
  readLines(path, [&](std::size_t n, const std::string& line) {
    if (n == 1) titled = line == kTitle;
    if (!titled) return;
    const auto take = [&](const char* start, std::string& to) {
      if (to.empty() && line.rfind(start, 0) == 0) to = line.substr(std::string(start).size());
    };
    take(kName, out.name), take(kPsm, out.psm), take(kDescription, out.description);
    if (line.size() < 67 || !isHash(line.substr(0, 64)) || line.compare(64, 2, "  ") != 0) return;
    const std::string name = line.substr(66);
    out.files.push_back(name);
    if (name.find_first_of("/\\") != std::string::npos) {
      out.problems.push_back(name + " is not the name of a file beside the signature file.");
      return;
    }
    const fs::path at = folder / name;
    if (!fs::is_regular_file(at))
      out.problems.push_back(name + " is missing: put it in the folder of the signature file.");
    else if (fingerprintFile(at.string()).sha256 != line.substr(0, 64))
      out.problems.push_back(name + " is not the file that was sealed: its SHA-256 is another one.");
  });
  if (!titled || out.files.empty()) throw std::runtime_error(path + ": is not a signature file made by this program");
  if (!wanted.empty() && wanted != out.sha256)
    out.problems.insert(out.problems.begin(),
                        "The signature file is not the one on the signed page: its SHA-256 is another one.");
  return out;
}

std::vector<std::string> notAsExported(const AuditTrail& trail, const std::vector<AuditFile>& files) {
  std::vector<std::string> out;
  const auto steps = trail.steps();
  for (const auto& f : files) {
    std::size_t last = 0;
    bool same = false;
    for (const auto& s : steps)
      if (s.step == "export")
        for (const auto& e : s.files)
          if (e.name == f.name) last = s.number, same = e.sha256 == f.sha256;
    if (last != 0 && !same) out.push_back(f.name + " is not as it was exported last, in step " + std::to_string(last) + ".");
  }
  return out;
}

}  // namespace lio_sam_offline
