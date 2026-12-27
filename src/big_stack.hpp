#pragma once
#include <functional>

namespace lio_sam_offline {

// Runs `work` in a thread of its own with a stack of 512 MB, of which only what is used takes memory, and waits for it. Throws
// what `work` throws. For solving along a whole path: GTSAM calls itself once per position, and Windows gives programs 1 MB.
void withBigStack(const std::function<void()>& work);

}  // namespace lio_sam_offline
