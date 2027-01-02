#pragma once
// The few operating-system calls the library and the command line need, for Linux and Windows.
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <string>

#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#include <process.h>
#include <sys/stat.h>
#else
#include <unistd.h>
#endif

namespace lio_sam_offline::platform {

inline long processId() {
#ifdef _WIN32
  return _getpid();
#else
  return long(getpid());
#endif
}

inline bool stderrIsTerminal() {
#ifdef _WIN32
  return _isatty(_fileno(stderr)) != 0;
#else
  return isatty(STDERR_FILENO) != 0;
#endif
}

// Bytes that programs can still use without the computer running out. 0 if it does not say.
double availableMemory();

// Who is logged in, and on which computer: name@computer.
std::string loginName();

// Where a program keeps its own files for this user, in the folder lio-sam-offline: what they saved (Data), or what it notes
// itself (State). Linux: $XDG_DATA_HOME or ~/.local/share, and $XDG_STATE_HOME or ~/.local/state. Windows: %LOCALAPPDATA%.
enum class Keep { Data, State };
std::filesystem::path userFolder(Keep what);

// Splits `seconds` into a date and time in UTC.
inline std::tm* utcTime(const std::time_t* seconds, std::tm* out) {
#ifdef _WIN32
  return gmtime_s(out, seconds) == 0 ? out : nullptr;
#else
  return gmtime_r(seconds, out);
#endif
}

// Whether new files can be made in the folder `dir`.
inline bool canWriteIn(const std::filesystem::path& dir) {
#ifdef _WIN32
  // Windows has no reliable permission check, so try it.
  for (int attempt = 0; attempt < 100; ++attempt) {
    const auto probe = dir / (".lio-sam-write-check-" + std::to_string(processId()) + "-" + std::to_string(attempt));
    int fd = -1;
    const errno_t error =
        _wsopen_s(&fd, probe.c_str(), _O_CREAT | _O_EXCL | _O_WRONLY | _O_TEMPORARY, _SH_DENYNO, _S_IREAD | _S_IWRITE);
    if (error == 0) {
      _close(fd);  // _O_TEMPORARY deletes it
      return true;
    }
    if (error != EEXIST) return false;
  }
  return false;
#else
  return access(dir.c_str(), W_OK | X_OK) == 0;
#endif
}

// Creates a new, empty file from `pattern`, a path that ends in XXXXXX, and puts its name in `pattern`.
// False if no file could be made.
inline bool makeTempFile(std::string& pattern) {
#ifdef _WIN32
  const std::string original = pattern;
  for (int attempt = 0; attempt < 100; ++attempt) {
    pattern = original;
    if (_mktemp_s(pattern.data(), pattern.size() + 1) != 0) return false;
    int fd = -1;
    const auto path = std::filesystem::path(pattern);
    const errno_t error =
        _wsopen_s(&fd, path.c_str(), _O_CREAT | _O_EXCL | _O_WRONLY | _O_BINARY, _SH_DENYNO, _S_IREAD | _S_IWRITE);
    if (error == 0) {
      _close(fd);
      return true;
    }
    if (error != EEXIST) return false;
  }
  return false;
#else
  const int fd = mkstemp(pattern.data());
  if (fd < 0) return false;
  close(fd);
  return true;
#endif
}

}  // namespace lio_sam_offline::platform
