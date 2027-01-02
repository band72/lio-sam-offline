#pragma once
// Running the program and setting environment variables in tests, on Linux and Windows.
#include <cstdlib>
#include <string>

namespace test_shell {

inline void setVariable(const char* name, const std::string& value) {
#ifdef _WIN32
  _putenv_s(name, value.c_str());
#else
  ::setenv(name, value.c_str(), 1);
#endif
}

inline void unsetVariable(const char* name) {
#ifdef _WIN32
  _putenv_s(name, "");
#else
  ::unsetenv(name);
#endif
}

// Sets it only if it has no value yet.
inline void setIfUnset(const char* name, const std::string& value) {
  if (!std::getenv(name)) setVariable(name, value);
}

// Puts an environment variable back as it was.
struct Restore {
  explicit Restore(const char* name) : name_(name) {
    if (const char* v = std::getenv(name)) value_ = v, had_ = true;
  }
  ~Restore() { had_ ? setVariable(name_, value_) : unsetVariable(name_); }
  Restore(const Restore&) = delete;
  Restore& operator=(const Restore&) = delete;
  const char* name_;
  std::string value_;
  bool had_ = false;
};

// The exit status of `command`, as std::system gives it.
inline int run(std::string command) {
#ifdef _WIN32
  command = '"' + command + '"';  // cmd.exe takes the first and the last quote away
#endif
  return std::system(command.c_str());
}

}  // namespace test_shell
