#pragma once
// Small helpers for the CSV files next to a map.
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <stdexcept>
#include <string>
#include <vector>

#include "platform.hpp"

namespace lio_sam_offline {

template <class... T>
std::string format(const char* pattern, T... values) {
  char buffer[512];
  std::snprintf(buffer, sizeof buffer, pattern, values...);
  return buffer;
}

// Cells of one CSV line, without the spaces around them.
inline std::vector<std::string> splitCells(const std::string& line) {
  std::vector<std::string> cells;
  for (std::size_t begin = 0; begin <= line.size();) {
    const std::size_t end = std::min(line.find(',', begin), line.size());
    std::string cell = line.substr(begin, end - begin);
    const auto first = cell.find_first_not_of(" \t"), last = cell.find_last_not_of(" \t");
    cells.push_back(first == std::string::npos ? "" : cell.substr(first, last - first + 1));
    begin = end + 1;
  }
  return cells;
}

// Calls `each` for every line that is not blank. Errors it throws gain the file and line number.
inline void readLines(const std::string& path, const std::function<void(std::size_t, const std::string&)>& each) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error(path + ": could not be read");
  std::string line;
  for (std::size_t n = 1; std::getline(in, line); ++n) {
    if (n == 1 && line.rfind("\xEF\xBB\xBF", 0) == 0) line.erase(0, 3);  // written by some spreadsheets
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line.find_first_not_of(" \t") == std::string::npos) continue;
    try {
      each(n, line);
    } catch (const std::exception& e) {
      throw std::runtime_error(path + ", line " + std::to_string(n) + ": " + e.what());
    }
  }
}

// Replaces `path` only once the new content is completely written.
inline void writeFile(const std::string& path, const std::function<void(std::ostream&)>& write) {
  const std::string partial = path + ".partial" + std::to_string(platform::processId());
  std::ofstream out(partial, std::ios::binary);
  write(out);
  out.close();
  std::error_code error;
  if (out) {
    std::filesystem::rename(partial, path, error);
    if (!error) return;
  }
  std::error_code ignored;
  std::filesystem::remove(partial, ignored);
  throw std::runtime_error(path + ": " + (error ? error.message() : "could not be written"));
}
inline void writeFile(const std::string& path, const std::string& text) {
  writeFile(path, [&](std::ostream& out) { out << text; });
}

}  // namespace lio_sam_offline
