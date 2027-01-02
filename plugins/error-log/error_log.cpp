#include "error_log.hpp"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <system_error>

#include "../../src/html.hpp"
#include "../../src/platform.hpp"

namespace lio_sam_offline {
namespace fs = std::filesystem;
namespace {

constexpr const char* kHeading = "time_utc,where,about,message";

std::string oneLine(std::string text) {
  for (char& c : text)
    if (c == '\n' || c == '\r' || c == '\t') c = ' ';
  text.erase(std::unique(text.begin(), text.end(), [](char a, char b) { return a == ' ' && b == ' '; }), text.end());
  while (!text.empty() && text.back() == ' ') text.pop_back();
  return text;
}

std::string cell(const std::string& text) {
  if (text.find_first_of(",\"") == std::string::npos) return text;
  std::string out = "\"";
  for (const char c : text) out += c == '"' ? std::string("\"\"") : std::string(1, c);
  return out + "\"";
}

std::vector<std::string> cellsOf(const std::string& line) {
  std::vector<std::string> out(1);
  bool quoted = false;
  for (std::size_t i = 0; i < line.size(); ++i) {
    const char c = line[i];
    if (c == '"' && quoted && i + 1 < line.size() && line[i + 1] == '"')
      out.back() += c, ++i;
    else if (c == '"')
      quoted = !quoted;
    else if (c == ',' && !quoted)
      out.emplace_back();
    else
      out.back() += c;
  }
  return out;
}

std::string lineOf(const ErrorEntry& e) {
  return cell(e.time) + "," + cell(oneLine(e.where)) + "," + cell(oneLine(e.about)) + "," + cell(oneLine(e.message));
}

std::string now() {
  const std::time_t t = std::time(nullptr);
  char text[32] = "";
  std::tm utc{};
  if (platform::utcTime(&t, &utc)) std::strftime(text, sizeof text, "%Y-%m-%dT%H:%M:%SZ", &utc);
  return text;
}

void write(const std::vector<ErrorEntry>& entries, const std::string& path) {
  std::ofstream out(path, std::ios::binary | std::ios::trunc);
  out << kHeading << "\n";
  for (const auto& e : entries) out << lineOf(e) << "\n";
  if (!out) throw std::runtime_error(path + ": cannot be written");
}

}  // namespace

std::string errorLogPath() {
  if (const char* given = std::getenv("LIO_SAM_ERROR_LOG"); given && *given) return given;
  return (platform::userFolder(platform::Keep::State) / "errors.csv").string();
}

// Each path in `text` cut to its file name: the folders before it go when they are on this computer. So the
// folders of a recording go, and a topic such as /imu/data stays. A folder name may hold spaces.
namespace {
#ifdef _WIN32
constexpr const char* kSlashes = "/\\";
#else
constexpr const char* kSlashes = "/";
#endif

// The length of the root that a path at `i` starts with: "/", or on Windows also "C:\" and "\\". 0 if none starts there.
std::size_t rootAt(const std::string& text, std::size_t i) {
#ifdef _WIN32
  const auto slash = [&](std::size_t k) { return k < text.size() && (text[k] == '/' || text[k] == '\\'); };
  if (std::isalpha(static_cast<unsigned char>(text[i])) && i + 1 < text.size() && text[i + 1] == ':' && slash(i + 2)) return 3;
  if (slash(i) && slash(i + 1)) return 2;
#endif
  return text[i] == '/' ? 1 : 0;
}

std::string namesOnly(const std::string& text) {
  std::string out;
  std::size_t i = 0;
  while (i < text.size()) {
    const std::size_t root = i == 0 || std::string(" \t'\"(=").find(text[i - 1]) != std::string::npos ? rootAt(text, i) : 0;
    if (root == 0) {
      out += text[i++];
      continue;
    }
    std::size_t end = i + root;
    while (end < text.size() && std::string(":;,'\"\n)").find(text[end]) == std::string::npos) ++end;
    std::size_t cut = i;  // the folders up to here are dropped
    std::error_code ignored;
    for (std::size_t slash = text.find_first_of(kSlashes, i + root); slash != std::string::npos && slash < end;
         slash = text.find_first_of(kSlashes, slash + 1))
      if (fs::is_directory(text.substr(i, slash - i), ignored)) cut = slash + 1;
    out += text.substr(cut, end - cut);
    i = end;
  }
  return out;
}
}  // namespace

void logError(ErrorEntry entry, const std::string& path) {
  try {
    entry.message = namesOnly(entry.message);
    if (entry.time.empty()) entry.time = now();
    std::error_code ignored;
    if (const fs::path folder = fs::path(path).parent_path(); !folder.empty()) fs::create_directories(folder, ignored);
    const bool fresh = !fs::exists(path, ignored) || fs::file_size(path, ignored) == 0;
    {
      std::ofstream out(path, std::ios::binary | std::ios::app);
      if (!out) return;
      if (fresh) out << kHeading << "\n";
      out << lineOf(entry) << "\n";
    }
    // Errors are rare, so counting them again each time costs nothing that matters. A small file cannot hold too many.
    if (fs::file_size(path, ignored) < 16 * 1024) return;
    auto all = readErrorLog(path);
    if (all.size() <= std::size_t(kErrorsKept)) return;
    all.erase(all.begin(), all.end() - kErrorsKept);
    const std::string partial = path + ".part";
    write(all, partial);
    fs::rename(partial, path, ignored);
  } catch (...) {  // the error itself is reported as it was; losing its record must not make a second one
  }
}

std::vector<ErrorEntry> readErrorLog(const std::string& path) {
  std::vector<ErrorEntry> out;
  std::ifstream in(path, std::ios::binary);
  std::string line;
  if (!std::getline(in, line)) return out;  // the heading
  while (std::getline(in, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line.empty()) continue;
    auto cells = cellsOf(line);
    cells.resize(4);
    out.push_back({cells[0], cells[1], cells[2], cells[3]});
  }
  return out;
}

void exportErrorLog(const std::vector<ErrorEntry>& entries, const std::string& path) {
  std::string extension = fs::path(path).extension().string();
  std::transform(extension.begin(), extension.end(), extension.begin(), [](unsigned char c) { return char(std::tolower(c)); });
  if (extension == ".csv") return write({entries.rbegin(), entries.rend()}, path);
  if (extension != ".html") throw std::runtime_error(path + ": an error log is saved as .csv or .html");
  std::string text =
      "<!DOCTYPE html>\n<meta charset=\"utf-8\">\n<title>Error log</title>\n<style>body{font:14px sans-serif;margin:2em}"
      "table{border-collapse:collapse}td,th{border:1px solid #bbb;padding:3px 8px;text-align:left;vertical-align:top}</style>\n"
      "<h1>Error log</h1>\n<p>" +
      std::to_string(entries.size()) + (entries.size() == 1 ? " error" : " errors") +
      ", newest first. Times are UTC.</p>\n<table>\n<tr><th>Time</th><th>Doing</th><th>Map or recording</th><th>Error</th></tr>\n";
  for (auto e = entries.rbegin(); e != entries.rend(); ++e)
    text += "<tr><td>" + safe(e->time) + "</td><td>" + safe(e->where) + "</td><td>" + safe(e->about) + "</td><td>" +
            safe(e->message) + "</td></tr>\n";
  std::ofstream out(path, std::ios::binary | std::ios::trunc);
  out << text << "</table>\n";
  if (!out) throw std::runtime_error(path + ": cannot be written");
}

}  // namespace lio_sam_offline
