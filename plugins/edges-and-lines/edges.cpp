#include "edges.hpp"

#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace lio_sam_offline {
namespace {

struct Property {
  std::string name, type, count;  // `count`: the type of a list's length; empty if it is no list
};

struct Element {
  std::string name;
  std::size_t items = 0;
  std::vector<Property> properties;
};

struct Header {
  bool binary = false;
  std::vector<Element> elements;
  std::optional<double> meters;
};

std::size_t sizeOfType(const std::string& t) {
  if (t == "char" || t == "uchar" || t == "int8" || t == "uint8") return 1;
  if (t == "short" || t == "ushort" || t == "int16" || t == "uint16") return 2;
  if (t == "int" || t == "uint" || t == "int32" || t == "uint32" || t == "float" || t == "float32") return 4;
  if (t == "double" || t == "float64") return 8;
  throw std::runtime_error("it has a property of an unknown type: " + t);
}

bool line(std::istream& in, std::string& out) {
  if (!std::getline(in, out)) return false;
  if (!out.empty() && out.back() == '\r') out.pop_back();
  return true;
}

Header headerOf(std::istream& in) {
  Header h;
  std::string text;
  if (!line(in, text) || text != "ply") throw std::runtime_error("this is not a PLY file");
  bool format = false;
  for (int n = 0; n < 1000 && line(in, text); ++n) {
    std::istringstream words(text);
    std::string key;
    words >> key;
    if (key == "end_header") {
      if (!format) break;
      return h;
    }
    if (key == "format") {
      std::string kind;
      words >> kind;
      if (kind != "ascii" && kind != "binary_little_endian") throw std::runtime_error("its format is not supported: " + kind);
      h.binary = kind != "ascii", format = true;
    } else if (key == "comment") {
      if (text.find("in meters") != std::string::npos || text.find("in metres") != std::string::npos)  // old spelling
        h.meters = 1.0;
      if (text.find("in US survey feet") != std::string::npos) h.meters = 1200.0 / 3937;
    } else if (key == "element") {
      Element e;
      if (!(words >> e.name >> e.items)) break;
      h.elements.push_back(e);
    } else if (key == "property" && !h.elements.empty()) {
      Property p;
      words >> p.type;
      if (p.type == "list") words >> p.count >> p.type;
      words >> p.name;
      h.elements.back().properties.push_back(p);
    }
  }
  throw std::runtime_error("its header is damaged");
}

// One value of this type, from either form of the file.
double value(std::istream& in, const std::string& type, bool binary) {
  if (!binary) {
    double v = 0;
    if (!(in >> v)) throw std::runtime_error("the file is cut short, or holds something that is not a number");
    return v;
  }
  char bytes[8];
  if (!in.read(bytes, std::streamsize(sizeOfType(type)))) throw std::runtime_error("the file is cut short");
  const auto as = [&](auto v) {
    std::memcpy(&v, bytes, sizeof v);
    return double(v);
  };
  if (type == "float" || type == "float32") return as(float());
  if (type == "double" || type == "float64") return as(double());
  const bool isSigned = type == "char" || type == "short" || type == "int" || type.rfind("int", 0) == 0;
  switch (sizeOfType(type)) {
    case 1: return isSigned ? as(std::int8_t()) : as(std::uint8_t());
    case 2: return isSigned ? as(std::int16_t()) : as(std::uint16_t());
    default: return isSigned ? as(std::int32_t()) : as(std::uint32_t());
  }
}

}  // namespace

bool holdsEdges(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) return false;
  try {
    for (const auto& e : headerOf(in).elements)
      if (e.name == "edge" && e.items > 0) return true;
  } catch (const std::exception&) {
  }
  return false;
}

Edges readEdges(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) throw std::runtime_error("it cannot be read");
  const Header header = headerOf(in);
  std::error_code ec;
  const auto size = std::filesystem::file_size(path, ec);
  std::vector<Eigen::Vector3d> vertices;
  struct Raw {
    double a, b, kind;
  };
  std::vector<Raw> edges;
  for (const auto& element : header.elements) {
    // Each item takes at least a byte, so more of them than that is a damaged header.
    if (ec || element.items > size) throw std::runtime_error("its header is damaged");
    const bool vertex = element.name == "vertex", edge = element.name == "edge";
    for (std::size_t i = 0; i < element.items; ++i) {
      Eigen::Vector3d at = Eigen::Vector3d::Constant(std::nan(""));
      Raw raw{-1, -1, -1};
      for (const auto& p : element.properties) {
        if (!p.count.empty()) {
          const double n = value(in, p.count, header.binary);
          if (!(n >= 0 && n <= double(size))) throw std::runtime_error("it holds a list of an impossible length");
          for (std::size_t k = 0; k < std::size_t(n); ++k) value(in, p.type, header.binary);
          continue;
        }
        const double v = value(in, p.type, header.binary);
        if (vertex && p.name == "x") at.x() = v;
        if (vertex && p.name == "y") at.y() = v;
        if (vertex && p.name == "z") at.z() = v;
        if (edge && p.name == "vertex1") raw.a = v;
        if (edge && p.name == "vertex2") raw.b = v;
        if (edge && p.name == "kind") raw.kind = v;
      }
      if (vertex) {
        if (!at.allFinite()) throw std::runtime_error("a vertex has no x, y and z");
        vertices.push_back(at);
      }
      if (edge) edges.push_back(raw);
    }
  }
  if (edges.empty()) throw std::runtime_error("it holds no lines: there is no element edge");
  Edges out;
  out.meters = header.meters;
  const auto there = [&](double i) { return i >= 0 && i < double(vertices.size()) && i == std::floor(i); };
  for (const auto& e : edges) {
    if (!there(e.a) || !there(e.b)) throw std::runtime_error("a line ends at a vertex that is not there");
    const int kind = e.kind == 0 || e.kind == 1 || e.kind == 2 || e.kind == 3 || e.kind == 4 ? int(e.kind) : -1;
    out.lines.push_back({vertices[std::size_t(e.a)], vertices[std::size_t(e.b)], kind});
  }
  return out;
}

}  // namespace lio_sam_offline
