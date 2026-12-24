// ROS 1 .bag, format 2.0 (http://wiki.ros.org/Bags/Format/2.0): records, each a header of name=value fields and data.
// Messages sit in chunks, which may be compressed. The end of the file lists the topics and the chunks.
#include <bzlib.h>
#include <lz4frame.h>

#include <algorithm>
#include <cstring>
#include <fstream>
#include <list>
#include <map>
#include <optional>
#include <stdexcept>

#include "bag_source.hpp"

namespace lio_sam_offline {
namespace {

enum Op : unsigned char { kMessage = 2, kBagHeader = 3, kIndex = 4, kChunk = 5, kChunkInfo = 6, kConnection = 7 };
constexpr std::uint32_t kLongest = 1u << 31;  // of one record; more means a damaged file

struct Damaged {};  // names no file: caught and rethrown with it

template <class T>
T number(const char* p) {
  T v;
  std::memcpy(&v, p, sizeof v);
  return v;
}

// Checks every read against the end.
struct Span {
  const char* at;
  std::size_t left;
  const char* take(std::size_t n) {
    if (n > left) throw Damaged();
    const char* p = at;
    at += n, left -= n;
    return p;
  }
  std::uint32_t u32() { return number<std::uint32_t>(take(4)); }
  Span sub() {
    const auto n = u32();
    return {take(n), n};
  }
};

class Fields {
 public:
  explicit Fields(Span in) {
    while (in.left > 0) {
      const Span f = in.sub();
      const auto* equals = static_cast<const char*>(std::memchr(f.at, '=', f.left));
      if (!equals) throw Damaged();
      values_[std::string(f.at, equals)] = std::string(equals + 1, f.at + f.left);
    }
  }
  std::string text(const char* name) const {
    const auto v = values_.find(name);
    return v == values_.end() ? "" : v->second;
  }
  template <class T>
  T get(const char* name) const {
    const std::string v = text(name);
    if (v.size() != sizeof(T)) throw Damaged();
    return number<T>(v.data());
  }
  int op() const { return get<unsigned char>("op"); }
  std::int64_t time(const char* name) const {
    const std::string v = text(name);
    if (v.size() != 8) throw Damaged();
    return timeAt(v.data());
  }
  static std::int64_t timeAt(const char* p) {
    return std::int64_t{number<std::uint32_t>(p)} * 1000000000 + number<std::uint32_t>(p + 4);
  }

 private:
  std::map<std::string, std::string> values_;
};

class Ros1Source : public BagSource {
 public:
  Ros1Source(const std::string& path, const std::string& name) : in_(path, std::ios::binary) {
    file = name;
    in_.seekg(0, std::ios::end);
    size_ = std::uint64_t(in_.tellg());
    try {
      in_.seekg(kStart);
      const Fields header(record().header);
      if (header.op() != kBagHeader) throw Damaged();
      if (!header.text("encryptor").empty()) throw std::runtime_error(file + ": encrypted recordings cannot be read");
      const auto index = header.get<std::uint64_t>("index_pos");
      if (index > size_) throw std::runtime_error(file + ": the end is missing; copy the file again");
      index != 0 ? readSummary(index) : scan();
    } catch (const Damaged&) {
      damaged();
    }
  }

  void select(const std::set<std::string>& names) override {
    const auto wanted = [&](std::uint32_t connection) {
      const auto t = topicOf_.find(connection);
      return t != topicOf_.end() && names.count(topics[t->second].name) > 0;
    };
    try {
      if (scanned_)
        entries_.erase(std::remove_if(entries_.begin(), entries_.end(), [&](const Entry& e) { return !wanted(e.connection); }),
                       entries_.end());
      else
        for (std::size_t c = 0; c < chunks_.size(); ++c) {
          if (std::none_of(chunks_[c].connections.begin(), chunks_[c].connections.end(), wanted)) continue;
          in_.seekg(std::streamoff(chunks_[c].at));
          skipData();  // the chunk itself; its index records follow
          for (std::size_t i = 0; i < chunks_[c].connections.size(); ++i) {
            const Record r = record();
            const Fields f(r.header);
            if (f.op() != kIndex) throw Damaged();
            const auto connection = f.get<std::uint32_t>("conn");
            if (!wanted(connection)) continue;
            Span data = r.data;
            for (auto n = f.get<std::uint32_t>("count"); n > 0; --n) {
              const char* p = data.take(12);
              entries_.push_back({Fields::timeAt(p), std::uint32_t(c), number<std::uint32_t>(p + 8), connection});
            }
          }
        }
    } catch (const Damaged&) {
      damaged();
    }
    std::sort(entries_.begin(), entries_.end(), [](const Entry& a, const Entry& b) {
      return std::tie(a.time, a.chunk, a.offset) < std::tie(b.time, b.chunk, b.offset);
    });
  }

  bool next(BagMessage& out) override {
    if (at_ == entries_.size()) return false;
    const Entry& e = entries_[at_++];
    try {
      const std::string& chunk = chunkData(e.chunk);
      if (e.offset > chunk.size()) throw Damaged();
      Span s{chunk.data() + e.offset, chunk.size() - e.offset};
      if (Fields(s.sub()).op() != kMessage) throw Damaged();
      const Span data = s.sub();
      out.time = e.time;
      out.topic = &topics[topicOf_.at(e.connection)];
      out.encoding = Encoding::Ros1;
      out.data = reinterpret_cast<const std::byte*>(data.at);
      out.size = data.left;
    } catch (const Damaged&) {
      damaged();
    }
    return true;
  }

 private:
  static constexpr std::streamoff kStart = 13;  // after "#ROSBAG V2.0\n"
  struct Record {
    Span header, data;
  };
  struct Entry {
    std::int64_t time;
    std::uint32_t chunk, offset, connection;
  };
  struct Chunk {
    std::uint64_t at;  // of its record
    std::vector<std::uint32_t> connections;
  };

  [[noreturn]] void damaged() const { throw std::runtime_error(file + ": the recording is damaged"); }

  void load(std::string& into) {
    char length[4];
    if (!in_.read(length, 4)) throw Damaged();
    const auto n = number<std::uint32_t>(length);
    if (n > kLongest || n > size_ - std::uint64_t(in_.tellg())) throw Damaged();
    into.resize(n);
    if (!in_.read(into.data(), n)) throw Damaged();
  }
  // The next record of the file. Valid until the next call.
  Record record() {
    load(header_), load(data_);
    return {{header_.data(), header_.size()}, {data_.data(), data_.size()}};
  }
  void skipData() {
    load(header_);
    char length[4];
    if (!in_.read(length, 4)) throw Damaged();
    in_.seekg(number<std::uint32_t>(length), std::ios::cur);
  }

  void addConnection(const Fields& header, const Span& data) {
    const auto id = header.get<std::uint32_t>("conn");
    if (topicOf_.count(id)) return;
    // Several publishers of one topic are several connections, but one topic.
    const std::string name = header.text("topic"), type = ros2TypeName(Fields(data).text("type"));
    std::size_t i = 0;
    while (i < topics.size() && topics[i].name != name) ++i;
    if (i == topics.size()) topics.push_back({name, type, 0});
    topicOf_[id] = i;
  }
  void addTimes(std::int64_t first, std::int64_t last) {
    start = end == 0 ? first : std::min(start, first);
    end = std::max(end, last);
  }

  void readSummary(std::uint64_t index) {
    std::map<std::uint32_t, std::size_t> counts;
    in_.seekg(std::streamoff(index));
    while (std::uint64_t(in_.tellg()) < size_) {
      const Record r = record();
      const Fields f(r.header);
      if (f.op() == kConnection) addConnection(f, r.data);
      if (f.op() != kChunkInfo) continue;
      Chunk c{f.get<std::uint64_t>("chunk_pos"), {}};
      Span data = r.data;
      for (auto n = f.get<std::uint32_t>("count"); n > 0; --n) {
        c.connections.push_back(data.u32());
        counts[c.connections.back()] += data.u32();
      }
      if (!c.connections.empty()) addTimes(f.time("start_time"), f.time("end_time"));
      chunks_.push_back(std::move(c));
    }
    for (const auto& [id, n] : counts)
      if (topicOf_.count(id)) topics[topicOf_[id]].count += n;
  }

  // For a recording that was cut off before its summary was written: reads all of it, up to the first damage.
  void scan() {
    scanned_ = true;
    in_.seekg(kStart);
    try {
      while (std::uint64_t(in_.tellg()) < size_) {
        const auto at = std::uint64_t(in_.tellg());
        const Record r = record();
        const Fields f(r.header);
        if (f.op() == kConnection) addConnection(f, r.data);
        if (f.op() != kChunk) continue;
        chunks_.push_back({at, {}});
        const std::string plain = unpack(f, r.data);
        Span s{plain.data(), plain.size()};
        while (s.left > 0) {
          const auto offset = std::uint32_t(plain.size() - s.left);
          const Fields m(s.sub());
          const Span data = s.sub();
          if (m.op() == kConnection) addConnection(m, data);
          if (m.op() != kMessage) continue;
          entries_.push_back({m.time("time"), std::uint32_t(chunks_.size() - 1), offset, m.get<std::uint32_t>("conn")});
          addTimes(entries_.back().time, entries_.back().time);
          if (const auto t = topicOf_.find(entries_.back().connection); t != topicOf_.end()) ++topics[t->second].count;
        }
      }
    } catch (const Damaged&) {
      in_.clear();  // keep what was read
    }
  }

  static std::string unpack(const Fields& header, const Span& data) {
    const std::string how = header.text("compression");
    const auto size = header.get<std::uint32_t>("size");
    if (how == "none") return {data.at, data.left};
    if (size > kLongest) throw Damaged();
    std::string out(size, '\0');
    if (how == "bz2") {
      unsigned int n = size;
      if (BZ2_bzBuffToBuffDecompress(out.data(), &n, const_cast<char*>(data.at), unsigned(data.left), 0, 0) != BZ_OK || n != size)
        throw Damaged();
      return out;
    }
    if (how != "lz4") throw Damaged();
    LZ4F_dctx* context = nullptr;
    if (LZ4F_isError(LZ4F_createDecompressionContext(&context, LZ4F_VERSION))) throw Damaged();
    const std::unique_ptr<LZ4F_dctx, decltype(&LZ4F_freeDecompressionContext)> owner(context, LZ4F_freeDecompressionContext);
    std::size_t read = 0, written = 0;
    while (true) {
      std::size_t in = data.left - read, room = size - written;
      const std::size_t more = LZ4F_decompress(context, out.data() + written, &room, data.at + read, &in, nullptr);
      if (LZ4F_isError(more)) throw Damaged();
      read += in, written += room;
      if (more == 0) break;
      if (in == 0 && room == 0) throw Damaged();
    }
    if (written != size) throw Damaged();
    return out;
  }

  // Messages of neighbouring chunks overlap in time, so keep the last few.
  const std::string& chunkData(std::uint32_t chunk) {
    const auto found = std::find_if(recent_.begin(), recent_.end(), [&](const auto& c) { return c.first == chunk; });
    if (found != recent_.end()) {
      recent_.splice(recent_.begin(), recent_, found);
      return recent_.front().second;
    }
    in_.seekg(std::streamoff(chunks_[chunk].at));
    const Record r = record();
    const Fields f(r.header);
    if (f.op() != kChunk) throw Damaged();
    recent_.emplace_front(chunk, unpack(f, r.data));
    if (recent_.size() > 4) recent_.pop_back();
    return recent_.front().second;
  }

  std::ifstream in_;
  std::uint64_t size_ = 0;
  std::string header_, data_;  // of the last record()
  bool scanned_ = false;
  std::map<std::uint32_t, std::size_t> topicOf_;  // by connection
  std::vector<Chunk> chunks_;
  std::vector<Entry> entries_;
  std::size_t at_ = 0;
  std::list<std::pair<std::uint32_t, std::string>> recent_;
};

}  // namespace

std::unique_ptr<BagSource> openRos1(const std::string& path, const std::string& name) {
  return std::make_unique<Ros1Source>(path, name);
}

}  // namespace lio_sam_offline
