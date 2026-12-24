#pragma once
// Writes recordings in the formats other than .mcap, from messages that are already encoded.
#include <bzlib.h>
#include <lz4frame.h>
#include <sqlite3.h>
#include <zstd.h>

#include <cstdint>
#include <fstream>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

struct RawMessage {
  std::string topic, type;  // as in ROS 2
  std::int64_t time;        // ns
  std::vector<std::byte> data;
};

// ros2 bag record --storage sqlite3, with --compression-mode message if `compress`.
inline void writeDb3(const std::string& path, const std::vector<RawMessage>& messages, bool compress = false) {
  sqlite3* db = nullptr;
  const auto run = [&](const std::string& sql) {
    if (sqlite3_exec(db, sql.c_str(), nullptr, nullptr, nullptr) != SQLITE_OK) throw std::runtime_error(sqlite3_errmsg(db));
  };
  if (sqlite3_open(path.c_str(), &db) != SQLITE_OK) throw std::runtime_error("cannot write " + path);
  run("BEGIN; CREATE TABLE topics(id INTEGER PRIMARY KEY, name TEXT NOT NULL, type TEXT NOT NULL, serialization_format TEXT NOT "
      "NULL, offered_qos_profiles TEXT NOT NULL); CREATE TABLE messages(id INTEGER PRIMARY KEY, topic_id INTEGER NOT NULL, "
      "timestamp INTEGER NOT NULL, data BLOB NOT NULL); CREATE INDEX timestamp_idx ON messages (timestamp ASC);");
  std::map<std::string, std::size_t> ids;
  for (const auto& m : messages) {
    if (ids.emplace(m.topic, ids.size() + 1).second)
      run("INSERT INTO topics VALUES(" + std::to_string(ids[m.topic]) + ",'" + m.topic + "','" + m.type + "','cdr','')");
    std::vector<std::byte> data = m.data;
    if (compress) {
      data.resize(ZSTD_compressBound(m.data.size()));
      data.resize(ZSTD_compress(data.data(), data.size(), m.data.data(), m.data.size(), 1));
    }
    sqlite3_stmt* s = nullptr;
    sqlite3_prepare_v2(db, "INSERT INTO messages(topic_id, timestamp, data) VALUES(?,?,?)", -1, &s, nullptr);
    sqlite3_bind_int64(s, 1, sqlite3_int64(ids[m.topic]));
    sqlite3_bind_int64(s, 2, m.time);
    sqlite3_bind_blob(s, 3, data.data(), int(data.size()), SQLITE_TRANSIENT);
    sqlite3_step(s);
    sqlite3_finalize(s);
  }
  run("COMMIT");
  sqlite3_close(db);
}

inline void compressFile(const std::string& from, const std::string& to) {
  std::ifstream in(from, std::ios::binary);
  const std::string plain{std::istreambuf_iterator<char>(in), {}};
  std::string packed(ZSTD_compressBound(plain.size()), '\0');
  packed.resize(ZSTD_compress(packed.data(), packed.size(), plain.data(), plain.size(), 1));
  std::ofstream(to, std::ios::binary) << packed;
}

// rosbag record: the messages in their order, two in each chunk. `finished` false: as when the recorder was killed.
inline void writeRos1(const std::string& path, const std::vector<RawMessage>& messages, const std::string& compression = "none",
                      bool finished = true) {
  const auto bytes = [](auto v) { return std::string(reinterpret_cast<const char*>(&v), sizeof v); };
  const auto u32 = [&](std::size_t v) { return bytes(std::uint32_t(v)); };
  const auto time = [&](std::int64_t ns) { return u32(std::size_t(ns / 1000000000)) + u32(std::size_t(ns % 1000000000)); };
  const auto fields = [&](const std::vector<std::pair<std::string, std::string>>& all) {
    std::string out;
    for (const auto& [name, value] : all) out += u32(name.size() + 1 + value.size()) + name + "=" + value;
    return out;
  };
  const auto record = [&](char op, std::vector<std::pair<std::string, std::string>> header, const std::string& data) {
    header.emplace_back("op", std::string(1, op));
    const std::string h = fields(header);
    return u32(h.size()) + h + u32(data.size()) + data;
  };
  const auto pack = [&](const std::string& plain) {
    if (compression == "none") return plain;
    std::string out(plain.size() * 2 + 1000, '\0');
    if (compression == "bz2") {
      unsigned n = unsigned(out.size());
      BZ2_bzBuffToBuffCompress(out.data(), &n, const_cast<char*>(plain.data()), unsigned(plain.size()), 9, 0, 0);
      out.resize(n);
    } else {
      out.resize(LZ4F_compressFrame(out.data(), out.size(), plain.data(), plain.size(), nullptr));
    }
    return out;
  };
  std::map<std::string, std::size_t> ids;
  std::string connections, chunkInfos, body;
  std::size_t chunks = 0;
  const std::string magic = "#ROSBAG V2.0\n";
  const auto bagHeader = [&](std::uint64_t index) {
    return record(3, {{"index_pos", bytes(index)}, {"conn_count", u32(ids.size())}, {"chunk_count", u32(chunks)}},
                  std::string(100, ' '));
  };
  const std::size_t start = magic.size() + bagHeader(0).size();
  for (std::size_t i = 0; i < messages.size(); i += 2, ++chunks) {
    std::string chunk;
    std::map<std::size_t, std::string> index;
    std::int64_t first = messages[i].time, last = first;
    for (std::size_t k = i; k < std::min(i + 2, messages.size()); ++k) {
      const auto& m = messages[k];
      if (ids.emplace(m.topic, ids.size()).second) {
        std::string type = m.type;
        type.erase(type.find("/msg"), 4);  // as ROS 1 writes it
        const std::string c = record(7, {{"conn", u32(ids[m.topic])}, {"topic", m.topic}},
                                     fields({{"topic", m.topic}, {"type", type}, {"md5sum", "*"}}));
        connections += c, chunk += c;
      }
      index[ids[m.topic]] += time(m.time) + u32(chunk.size());
      chunk += record(2, {{"conn", u32(ids[m.topic])}, {"time", time(m.time)}},
                      std::string(reinterpret_cast<const char*>(m.data.data()), m.data.size()));
      first = std::min(first, m.time), last = std::max(last, m.time);
    }
    const std::uint64_t at = start + body.size();
    body += record(5, {{"compression", compression}, {"size", u32(chunk.size())}}, pack(chunk));
    std::string counts;
    for (const auto& [id, entries] : index) {
      body += record(4, {{"ver", u32(1)}, {"conn", u32(id)}, {"count", u32(entries.size() / 12)}}, entries);
      counts += u32(id) + u32(entries.size() / 12);
    }
    chunkInfos += record(6,
                         {{"ver", u32(1)},
                          {"chunk_pos", bytes(at)},
                          {"start_time", time(first)},
                          {"end_time", time(last)},
                          {"count", u32(index.size())}},
                         counts);
  }
  std::ofstream out(path, std::ios::binary);
  if (finished)
    out << magic << bagHeader(start + body.size()) << body << connections << chunkInfos;
  else
    out << magic << bagHeader(0) << body
        << record(5, {{"compression", "none"}, {"size", u32(500)}}, std::string(500, 'x')).substr(0, 300);
}
