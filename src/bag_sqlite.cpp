// ROS 2 .db3: an SQLite database with the tables `topics` and `messages`.
#include <sqlite3.h>
#include <zstd.h>

#include <cstring>
#include <map>
#include <stdexcept>

#include "bag_source.hpp"

namespace lio_sam_offline {
namespace {

class SqliteSource : public BagSource {
 public:
  SqliteSource(const std::string& path, const std::string& name) {
    file = name;
    sqlite3* db = nullptr;
    const int status = sqlite3_open_v2(path.c_str(), &db, SQLITE_OPEN_READONLY, nullptr);
    db_.reset(db);
    if (status != SQLITE_OK) fail();
    std::map<std::int64_t, std::size_t> counts;
    auto rows = prepare("SELECT topic_id, COUNT(*), MIN(timestamp), MAX(timestamp) FROM messages GROUP BY topic_id");
    for (bool first = true; step(rows); first = false) {
      counts[sqlite3_column_int64(rows.get(), 0)] = std::size_t(sqlite3_column_int64(rows.get(), 1));
      const std::int64_t a = sqlite3_column_int64(rows.get(), 2), b = sqlite3_column_int64(rows.get(), 3);
      start = first ? a : std::min(start, a), end = first ? b : std::max(end, b);
    }
    rows = prepare("SELECT id, name, type, serialization_format FROM topics ORDER BY id");
    while (step(rows)) {
      if (text(rows, 3) != "cdr") continue;
      const std::int64_t id = sqlite3_column_int64(rows.get(), 0);
      topicOf_[id] = topics.size();
      topics.push_back({text(rows, 1), ros2TypeName(text(rows, 2)), counts[id]});
    }
  }

  void select(const std::set<std::string>& names) override {
    std::string ids;
    for (const auto& [id, i] : topicOf_)
      if (names.count(topics[i].name)) ids += (ids.empty() ? "" : ",") + std::to_string(id);
    messages_ = prepare("SELECT timestamp, topic_id, data FROM messages WHERE topic_id IN (" + ids + ") ORDER BY timestamp, id");
  }

  bool next(BagMessage& out) override {
    if (!step(messages_)) return false;
    out.time = sqlite3_column_int64(messages_.get(), 0);
    out.topic = &topics[topicOf_.at(sqlite3_column_int64(messages_.get(), 1))];
    out.encoding = Encoding::Ros2;
    out.data = static_cast<const std::byte*>(sqlite3_column_blob(messages_.get(), 2));
    out.size = std::size_t(sqlite3_column_bytes(messages_.get(), 2));
    // ros2 bag record --compression-mode message. A message itself never starts like this.
    constexpr unsigned char kZstd[] = {0x28, 0xB5, 0x2F, 0xFD};
    if (out.size > 4 && std::memcmp(out.data, kZstd, 4) == 0) {
      const auto size = ZSTD_getFrameContentSize(out.data, out.size);
      if (size == ZSTD_CONTENTSIZE_UNKNOWN || size == ZSTD_CONTENTSIZE_ERROR || size > (1ull << 32))
        throw std::runtime_error(file + ": a compressed message is damaged");
      plain_.resize(size);
      if (ZSTD_isError(ZSTD_decompress(plain_.data(), plain_.size(), out.data, out.size)))
        throw std::runtime_error(file + ": a compressed message is damaged");
      out.data = plain_.data(), out.size = plain_.size();
    }
    return true;
  }

 private:
  struct Close {
    void operator()(sqlite3* db) const { sqlite3_close_v2(db); }
    void operator()(sqlite3_stmt* s) const { sqlite3_finalize(s); }
  };
  using Rows = std::unique_ptr<sqlite3_stmt, Close>;

  [[noreturn]] void fail() const { throw std::runtime_error(file + ": " + sqlite3_errmsg(db_.get())); }
  Rows prepare(const std::string& sql) const {
    sqlite3_stmt* s = nullptr;
    if (sqlite3_prepare_v2(db_.get(), sql.c_str(), -1, &s, nullptr) != SQLITE_OK) fail();
    return Rows(s);
  }
  bool step(const Rows& rows) const {
    const int status = sqlite3_step(rows.get());
    if (status != SQLITE_ROW && status != SQLITE_DONE) fail();
    return status == SQLITE_ROW;
  }
  static std::string text(const Rows& rows, int column) {
    const auto* t = sqlite3_column_text(rows.get(), column);
    return t ? reinterpret_cast<const char*>(t) : "";
  }

  std::unique_ptr<sqlite3, Close> db_;
  std::map<std::int64_t, std::size_t> topicOf_;
  Rows messages_;  // after db_, so that it goes first
  std::vector<std::byte> plain_;
};

}  // namespace

std::unique_ptr<BagSource> openSqlite(const std::string& path, const std::string& name) {
  return std::make_unique<SqliteSource>(path, name);
}

}  // namespace lio_sam_offline
