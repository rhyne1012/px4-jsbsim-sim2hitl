// What simhost needs from the operating system that Linux and macOS spell differently: real-time scheduling, waiting
// on descriptors with a sub-millisecond timeout, socket flags and serial speeds. On Linux these are the calls simhost
// always made; on macOS (verified there only by a timing run, not by HITL) the nearest equivalents.
#pragma once

#include <poll.h>
#include <termios.h>

#include <ctime>
#include <string>

namespace simhost::platform {

// Real-time scheduling for the calling thread (the loop), which wakes every period_s. What it got, 0 for none:
//   Linux: SCHED_FIFO at priority 10 or the lower one RLIMIT_RTPRIO allows (below the kernel's interrupt threads, 50,
//          which carry the serial link); the priority.
//   macOS: the Mach time-constraint policy (period period_s, computation a quarter of it, constraint period_s,
//          preemptible), read back from the thread; 1. SIMHOST_NO_REALTIME=1 skips the request (the stand-in for
//          RLIMIT_RTPRIO 0 in a test: macOS has no limit to deny it).
int request_realtime(double period_s);
// What request_realtime's answer means, for the log.
std::string realtime_description(int got);
// Normal (time-sharing) scheduling for the calling thread, for a helper thread started by the loop (a new thread
// inherits the loop's scheduling on Linux). 0, or -1.
//   Linux: SCHED_OTHER (leaving a real-time policy is always allowed). macOS: THREAD_STANDARD_POLICY.
int normal_priority();

// Wait until a descriptor is ready or the timeout passes (nullptr: no timeout), as ppoll without a signal mask. The
// timeout keeps sub-millisecond resolution (Linux: nanoseconds; macOS: microseconds, through select). On macOS a
// descriptor that is readable, has an error or was hung up reports POLLIN only; reading it then gives the error or the
// end, which the callers already handle.
int poll_until(pollfd *fds, nfds_t n, const timespec *timeout);

// socket() that is close-on-exec and, if asked, non-blocking.
int make_socket(int domain, int type, bool cloexec, bool nonblock);

// The termios speed for a baud rate simhost supports; throws for another. macOS: a serial driver may refuse a termios
// speed above 230400 (tcsetattr EINVAL for 2000000, seen 2026-12-20 on a Cube Orange+ over USB), so the higher rates
// give 230400 here and set_speed sets the real one after tcsetattr.
speed_t baud_constant(int baud);
// After tcsetattr: the rate termios could not carry. macOS: IOSSIOSPEED above 230400 (a pty has no rate and refuses the
// ioctl with ENOTTY; it is left as it is). Linux: nothing to do. 0, or -1 with errno set.
int set_speed(int fd, int baud);

}  // namespace simhost::platform
