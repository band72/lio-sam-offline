#include "big_stack.hpp"

#include <gtsam/config.h>
#ifdef GTSAM_USE_TBB
#include <tbb/task_arena.h>
#endif

#include <exception>
#include <stdexcept>

#ifdef _WIN32
#include <process.h>
#include <windows.h>
#else
#include <pthread.h>
#endif

namespace lio_sam_offline {
namespace {

constexpr unsigned kBytes = 512u << 20;

struct Task {
  const std::function<void()>& work;
  std::exception_ptr error;
  void run() {
    try {
#ifdef GTSAM_USE_TBB
      tbb::task_arena alone(1);
      alone.execute(work);
#else
      work();
#endif
    } catch (...) {
      error = std::current_exception();
    }
  }
};

#ifdef _WIN32
unsigned __stdcall enter(void* task) {
  static_cast<Task*>(task)->run();
  return 0;
}
#else
void* enter(void* task) {
  static_cast<Task*>(task)->run();
  return nullptr;
}
#endif

}  // namespace

void withBigStack(const std::function<void()>& work) {
  Task task{work, nullptr};
#ifdef _WIN32
  const auto thread =
      reinterpret_cast<HANDLE>(_beginthreadex(nullptr, kBytes, enter, &task, STACK_SIZE_PARAM_IS_A_RESERVATION, nullptr));
  if (!thread) throw std::runtime_error("no thread could be started");
  WaitForSingleObject(thread, INFINITE);
  CloseHandle(thread);
#else
  pthread_attr_t size;
  pthread_attr_init(&size);
  pthread_attr_setstacksize(&size, kBytes);
  pthread_t thread;
  const int failed = pthread_create(&thread, &size, enter, &task);
  pthread_attr_destroy(&size);
  if (failed) throw std::runtime_error("no thread could be started");
  pthread_join(thread, nullptr);
#endif
  if (task.error) std::rethrow_exception(task.error);
}

}  // namespace lio_sam_offline
