#include <mcap/reader.hpp>
#include <map>
#include <optional>
#include <stdexcept>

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
    options.readOrder = mcap::ReadMessageOptions::ReadOrder::LogTimeOrder;
    options.topicFilter = [names](std::string_view topic) { return names.count(std::string(topic)) > 0; };
    // Read errors arrive through this callback; surface them instead of returning a partial recording.
    view_.emplace(reader_.readMessages(
        [this](const mcap::Status& s) {
          if (problem_.ok()) problem_ = s;
        },
        options));
  }

  bool next(BagMessage& out) override {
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
    check(problem_);
    return false;
  }

 private:
  void check(const mcap::Status& status) const {
    if (!status.ok()) throw std::runtime_error(file + ": " + status.message);
  }

  mcap::McapReader reader_;
  mcap::Status problem_;
  std::map<mcap::ChannelId, std::size_t> topicOf_;
  std::optional<mcap::LinearMessageView> view_;
  std::optional<mcap::LinearMessageView::Iterator> at_;
};

}  // namespace

std::unique_ptr<BagSource> openMcap(const std::string& path, const std::string& name) {
  return std::make_unique<McapSource>(path, name);
}

}  // namespace lio_sam_offline
