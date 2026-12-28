#include <algorithm>
#include <fstream>
#include <mcap/reader.hpp>
#include <cstring>
#include <map>
#include <optional>
#include <stdexcept>
#include <string_view>
#include <utility>
#include <vector>

#include "bag_source.hpp"

namespace lio_sam_offline {
namespace {

class McapSource : public BagSource {
 public:
  McapSource(const std::string& path, const std::string& name) {
    file = name;
    check(reader_.open(path));
    check(reader_.readSummary(mcap::ReadSummaryMethod::AllowFallbackScan));
    const auto& statistics = reader_.statistics();
    if (statistics) start = std::int64_t(statistics->messageStartTime), end = std::int64_t(statistics->messageEndTime);
    std::ifstream f(path, std::ios::binary | std::ios::ate);
    char last[8] = {};
    if (f.tellg() >= 8) f.seekg(-8, std::ios::end).read(last, 8);
    cutOff_ = std::memcmp(last, "\x89MCAP0\r\n", 8) != 0;
    // Written last, so a recording that ended suddenly has none. The library then cannot put messages in order of time.
    const auto& chunks = reader_.chunkIndexes();
    unfinished_ = std::all_of(chunks.begin(), chunks.end(), [](const auto& c) { return c.messageIndexLength == 0; });
    for (const auto& [id, channel] : reader_.channels()) {
      const auto schema = reader_.schema(channel->schemaId);
      if (!schema) continue;
      BagTopic t{channel->topic, ros2TypeName(schema->name), 0};
      if (statistics)
        if (const auto n = statistics->channelMessageCounts.find(id); n != statistics->channelMessageCounts.end())
          t.count = n->second;
      topicOf_[id] = topics.size();
      topics.push_back(t);
    }
  }

  void select(const std::set<std::string>& names) override {
    mcap::ReadMessageOptions options;
    using Order = mcap::ReadMessageOptions::ReadOrder;
    options.readOrder = unfinished_ ? Order::FileOrder : Order::LogTimeOrder;
    options.topicFilter = [names](std::string_view topic) { return names.count(std::string(topic)) > 0; };
    // Read errors arrive through this callback; surface them instead of returning a partial recording.
    view_.emplace(reader_.readMessages(
        [this](const mcap::Status& s) {
          if (problem_.ok()) problem_ = s;
        },
        options));
  }

  bool next(BagMessage& out) override {
    if (!unfinished_) return nextInFile(out);
    // Messages are nearly in order in the file: sort those of a few seconds at a time.
    constexpr std::int64_t kWindow = 3000000000;
    BagMessage m;
    while (!ended_ && (waiting_.empty() || newest_ - waiting_.front().message.time < kWindow)) {
      if (!nextInFile(m)) {
        ended_ = true;
        break;
      }
      newest_ = std::max(newest_, m.time);
      waiting_.push_back({m, order_++, {m.data, m.data + m.size}});
      std::push_heap(waiting_.begin(), waiting_.end(), later);
    }
    if (waiting_.empty()) return false;
    std::pop_heap(waiting_.begin(), waiting_.end(), later);
    given_ = std::move(waiting_.back());
    waiting_.pop_back();
    out = given_.message;
    out.data = given_.data.data();
    return true;
  }

 private:
  struct Waiting {
    BagMessage message;
    std::size_t order;
    std::vector<std::byte> data;
  };
  static bool later(const Waiting& a, const Waiting& b) {
    return std::pair(a.message.time, a.order) > std::pair(b.message.time, b.order);
  }

  bool nextInFile(BagMessage& out) {
    if (!at_)
      at_.emplace(view_->begin());
    else
      ++*at_;
    for (; *at_ != view_->end(); ++*at_) {
      check(problem_);
      const auto& m = **at_;
      const auto topic = topicOf_.find(m.channel->id);
      if (topic == topicOf_.end()) continue;
      out.time = std::int64_t(m.message.logTime);
      out.topic = &topics[topic->second];
      out.encoding = m.channel->messageEncoding == "ros1" ? Encoding::Ros1 : Encoding::Ros2;
      out.data = m.message.data;
      out.size = m.message.dataSize;
      return true;
    }
    // The last record of a recording that ended suddenly is incomplete. Anything else is damage.
    const std::string_view what = problem_.message, tail = "bytes remaining";
    if (!cutOff_ || what.size() < tail.size() || what.substr(what.size() - tail.size()) != tail) check(problem_);
    return false;
  }

  void check(const mcap::Status& status) const {
    if (!status.ok()) throw std::runtime_error(file + ": " + status.message);
  }

  mcap::McapReader reader_;
  mcap::Status problem_;
  bool cutOff_ = false, unfinished_ = false, ended_ = false;
  std::vector<Waiting> waiting_;  // a heap, the earliest first
  Waiting given_;
  std::size_t order_ = 0;
  std::int64_t newest_ = 0;
  std::map<mcap::ChannelId, std::size_t> topicOf_;
  std::optional<mcap::LinearMessageView> view_;
  std::optional<mcap::LinearMessageView::Iterator> at_;
};

}  // namespace

std::unique_ptr<BagSource> openMcap(const std::string& path, const std::string& name) {
  return std::make_unique<McapSource>(path, name);
}

}  // namespace lio_sam_offline
