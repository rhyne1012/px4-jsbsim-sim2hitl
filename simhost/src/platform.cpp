#include "platform.hpp"

#include <fcntl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <stdexcept>

#if defined(__APPLE__)
#include <IOKit/serial/ioss.h>
#include <mach/mach.h>
#include <mach/mach_time.h>
#include <mach/thread_policy.h>
#include <pthread.h>
#include <sys/ioctl.h>
#include <sys/select.h>
#else
#include <sched.h>
#include <sys/resource.h>
#endif

namespace simhost::platform {

#if defined(__APPLE__)

int request_realtime(double period_s) {
  const char *off = std::getenv("SIMHOST_NO_REALTIME");
  if (off && *off && std::strcmp(off, "0") != 0) return 0;
  mach_timebase_info_data_t tb{};
  if (::mach_timebase_info(&tb) != KERN_SUCCESS || tb.numer == 0) return 0;
  const auto ticks = [&](double s) {
    return static_cast<uint32_t>(s * 1e9 * static_cast<double>(tb.denom) / static_cast<double>(tb.numer));
  };
  thread_time_constraint_policy_data_t want{};
  want.period = ticks(period_s);
  want.computation = ticks(period_s / 4);
  want.constraint = ticks(period_s);
  want.preemptible = TRUE;
  const thread_port_t self = ::pthread_mach_thread_np(::pthread_self());
  if (::thread_policy_set(self, THREAD_TIME_CONSTRAINT_POLICY, reinterpret_cast<thread_policy_t>(&want),
                          THREAD_TIME_CONSTRAINT_POLICY_COUNT) != KERN_SUCCESS)
    return 0;
  // read it back: the thread has the policy only if the kernel reports it, not the default
  thread_time_constraint_policy_data_t got{};
  mach_msg_type_number_t count = THREAD_TIME_CONSTRAINT_POLICY_COUNT;
  boolean_t get_default = FALSE;
  if (::thread_policy_get(self, THREAD_TIME_CONSTRAINT_POLICY, reinterpret_cast<thread_policy_t>(&got), &count,
                          &get_default) != KERN_SUCCESS || get_default)
    return 0;
  return got.period == want.period ? 1 : 0;
}

std::string realtime_description(int got) {
  return got ? std::string("real-time priority: Mach time-constraint policy (period = HIL period, computation a quarter)")
             : std::string("no real-time priority (Mach time-constraint policy not set)");
}

int normal_priority() {
  thread_standard_policy_data_t standard{};
  return ::thread_policy_set(::pthread_mach_thread_np(::pthread_self()), THREAD_STANDARD_POLICY,
                             reinterpret_cast<thread_policy_t>(&standard), THREAD_STANDARD_POLICY_COUNT) == KERN_SUCCESS
             ? 0
             : -1;
}

int poll_until(pollfd *fds, nfds_t n, const timespec *timeout) {
  fd_set readable;
  FD_ZERO(&readable);
  int top = -1;
  for (nfds_t i = 0; i < n; ++i) {
    fds[i].revents = 0;
    if (fds[i].fd < 0) continue;
    if (fds[i].fd >= FD_SETSIZE) {
      errno = EINVAL;
      return -1;
    }
    FD_SET(fds[i].fd, &readable);
    top = std::max(top, fds[i].fd);
  }
  timeval tv{};
  timeval *wait = nullptr;
  if (timeout) {
    // round up to the microsecond: waking early only costs one more wait, waking late is the error measured
    const long us = timeout->tv_nsec / 1000 + (timeout->tv_nsec % 1000 ? 1 : 0);
    tv.tv_sec = timeout->tv_sec + us / 1000000;
    tv.tv_usec = static_cast<decltype(tv.tv_usec)>(us % 1000000);
    wait = &tv;
  }
  const int r = ::select(top + 1, &readable, nullptr, nullptr, wait);
  if (r <= 0) return r;
  int ready = 0;
  for (nfds_t i = 0; i < n; ++i)
    if (fds[i].fd >= 0 && FD_ISSET(fds[i].fd, &readable)) {
      fds[i].revents = POLLIN;
      ++ready;
    }
  return ready;
}

int make_socket(int domain, int type, bool cloexec, bool nonblock) {
  const int s = ::socket(domain, type, 0);
  if (s < 0) return s;
  if ((cloexec && ::fcntl(s, F_SETFD, FD_CLOEXEC) < 0) ||
      (nonblock && ::fcntl(s, F_SETFL, ::fcntl(s, F_GETFL) | O_NONBLOCK) < 0)) {
    const int e = errno;
    ::close(s);
    errno = e;
    return -1;
  }
  return s;
}

speed_t baud_constant(int baud) {
  // BSD termios speeds are the rates themselves (B115200 == 115200); above B230400 see set_speed
  switch (baud) {
    case 57600: case 115200: case 230400: return static_cast<speed_t>(baud);
    case 460800: case 921600: case 1500000: case 2000000: return B230400;
    default: throw std::runtime_error("unsupported baud rate " + std::to_string(baud));
  }
}

int set_speed(int fd, int baud) {
  if (baud <= 230400) return 0;
  speed_t speed = static_cast<speed_t>(baud);
  if (::ioctl(fd, IOSSIOSPEED, &speed) == 0) return 0;
  return errno == ENOTTY ? 0 : -1;
}

#else  // Linux

int request_realtime(double) {
  int priority = 10;
  rlimit r{};
  if (::getrlimit(RLIMIT_RTPRIO, &r) == 0 && r.rlim_cur != RLIM_INFINITY && r.rlim_cur > 0)
    priority = std::min(priority, static_cast<int>(r.rlim_cur));
  sched_param sp{};
  sp.sched_priority = priority;
  return ::sched_setscheduler(0, SCHED_FIFO, &sp) == 0 ? priority : 0;
}

std::string realtime_description(int got) {
  return got ? "real-time priority SCHED_FIFO " + std::to_string(got)
             : std::string("no real-time priority (not allowed: RLIMIT_RTPRIO)");
}

int normal_priority() {
  sched_param sp{};
  sp.sched_priority = 0;
  return ::sched_setscheduler(0, SCHED_OTHER, &sp);
}

int poll_until(pollfd *fds, nfds_t n, const timespec *timeout) { return ::ppoll(fds, n, timeout, nullptr); }

int make_socket(int domain, int type, bool cloexec, bool nonblock) {
  return ::socket(domain, type | (cloexec ? SOCK_CLOEXEC : 0) | (nonblock ? SOCK_NONBLOCK : 0), 0);
}

speed_t baud_constant(int baud) {
  switch (baud) {
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    case 1500000: return B1500000;
    case 2000000: return B2000000;
    default: throw std::runtime_error("unsupported baud rate " + std::to_string(baud));
  }
}

int set_speed(int, int) { return 0; }

#endif

}  // namespace simhost::platform
