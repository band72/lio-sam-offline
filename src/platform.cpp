#include "platform.hpp"

#ifdef _WIN32
#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#else
#include <fstream>
#endif

namespace lio_sam_offline::platform {

double availableMemory() {
#ifdef _WIN32
  MEMORYSTATUSEX status;
  status.dwLength = sizeof(status);
  return GlobalMemoryStatusEx(&status) ? double(status.ullAvailPhys) : 0;
#else
  std::ifstream info("/proc/meminfo");  // also counts what the system would give back
  for (std::string word; info >> word;)
    if (double kB; word == "MemAvailable:" && info >> kB) return kB * 1024;
  return double(sysconf(_SC_AVPHYS_PAGES)) * double(sysconf(_SC_PAGESIZE));
#endif
}

}  // namespace lio_sam_offline::platform
