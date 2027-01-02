#include "platform.hpp"

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#else
#include <pwd.h>

#include <fstream>
#endif
#include <cstdlib>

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

std::string loginName() {
#ifdef _WIN32
  const auto known = [](const char* name) {
    const char* text = std::getenv(name);
    return std::string(text ? text : "unknown");
  };
  return known("USERNAME") + "@" + known("COMPUTERNAME");
#else
  const passwd* user = getpwuid(geteuid());
  char computer[256] = "";
  if (gethostname(computer, sizeof computer - 1) != 0) computer[0] = 0;
  return std::string(user && user->pw_name ? user->pw_name : "user " + std::to_string(geteuid())) + "@" +
         (*computer ? computer : "unknown");
#endif
}

std::filesystem::path userFolder([[maybe_unused]] Keep what) {
  const auto folder = [](const char* name) {
    const char* text = std::getenv(name);
    return std::filesystem::path(text ? text : "");
  };
#ifdef _WIN32
  const auto base = folder("LOCALAPPDATA");
  return (base.empty() ? std::filesystem::path(".") : base) / "lio-sam-offline";
#else
  const bool data = what == Keep::Data;
  if (const auto base = folder(data ? "XDG_DATA_HOME" : "XDG_STATE_HOME"); !base.empty()) return base / "lio-sam-offline";
  const auto home = folder("HOME");
  return (home.empty() ? std::filesystem::path(".") : home) / ".local" / (data ? "share" : "state") / "lio-sam-offline";
#endif
}

}  // namespace lio_sam_offline::platform
