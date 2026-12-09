
#include <termios.h>
#include <csignal>
#include <cstring>
#include <sstream>

#include <boost/stacktrace.hpp>
#include "common_utils_cpp/coredump.hpp"

namespace plug {
  static CoreDump* g_coredump_ = nullptr;
CoreDump::CoreDump(std::function<void(const std::string &message)> log_func, uint8_t attr) : logfunc_(log_func) {
  g_coredump_ = this;
  static std::function<void(const std::string &)> LogMessage = [](const std::string &message) {
    if (g_coredump_&&g_coredump_->logfunc_ != nullptr) {
      g_coredump_->logfunc_(message);
    } else {
      fprintf(stderr, "%s\n", message.c_str());
    }
  };
  signal(SIGABRT, [](int signum) {
    ::signal(signum, SIG_DFL);
    std::stringstream ss;
    ss << "core dump " << std::endl << signum << " : " << strsignal(signum) << std::endl
       << boost::stacktrace::stacktrace(2, -1) << std::endl;
    LogMessage(ss.str());
    ::raise(signum);
  });
  signal(SIGSEGV, [](int signum) {
    ::signal(signum, SIG_DFL);
    std::stringstream ss;
    ss << "core dump " << std::endl << signum << " : " << strsignal(signum) << std::endl
       << boost::stacktrace::stacktrace(2, -1) << std::endl;
    LogMessage(ss.str());
    ::raise(signum);
  });

  if ((attr & IGNORE_CTR_S) && isatty(STDIN_FILENO)) {
    struct termios opt;
    if (tcgetattr(STDIN_FILENO, &opt) == 0) {
      opt.c_iflag &= ~IXON;
      if (tcsetattr(STDIN_FILENO, TCSANOW, &opt) != 0) {
        auto s = std::string("tcsetattr failed :") + std::to_string(errno) + "-" + strerror(errno);
        if (logfunc_ != nullptr) {
          logfunc_(s);
        } else {
          fprintf(stderr, "%s\n", s.c_str());
        }
      }
    } else {
      auto s = std::string("tcgetattr failed :") + std::to_string(errno) + "-" + strerror(errno);
      if (logfunc_ != nullptr) {
        logfunc_(s);
      } else {
        fprintf(stderr, "%s\n", s.c_str());
      }
    }
  }
}

void CoreDump::LogManualStackTest(const char * reason) {
  std::stringstream ss;
  ss << "manual stack test (non-signal)" << std::endl;
  if (reason != nullptr && reason[0] != '\0') {
    ss << reason << std::endl;
  }
  ss << boost::stacktrace::stacktrace(1, -1) << std::endl;
  if (logfunc_ != nullptr) {
    logfunc_(ss.str());
  } else {
    fprintf(stderr, "%s\n", ss.str().c_str());
  }
}

CoreDump::~CoreDump() {
  if (isatty(STDIN_FILENO)) {
    struct termios opt;
    if (tcgetattr(STDIN_FILENO, &opt) == 0) {
      opt.c_iflag |= IXON;
      if (tcsetattr(STDIN_FILENO, TCSANOW, &opt) != 0) {
        auto s = std::string("tcsetattr failed :") + std::to_string(errno) + "-" + strerror(errno);
        if (logfunc_ != nullptr) {
          logfunc_(s);
        } else {
          fprintf(stderr, "%s\n", s.c_str());
        }
      }
    }
  }
}
}  // namespace plug
