// simhost: one vehicle in JSBSim, its avionics, and PX4 over the standard HIL MAVLink messages.
//
//   simhost --vehicle vehicles/testbird --sitl-port 4570 --lockstep --actuator 4:fcs/throttle-cmd-norm:1 ...
//   simhost --vehicle vehicles/testbird --serial /dev/ttyACM0 --baud 2000000 ...           (HITL, real time)
//
// SITL: PX4's simulator_mavlink connects to the TCP port. In lockstep, PX4's clock follows the HIL_SENSOR time and
// each step waits for the HIL_ACTUATOR_CONTROLS that answers it. HITL: the same messages over the flight controller's
// serial port, paced by the wall clock. Out: HIL_SENSOR every step (250 Hz), HIL_GPS every 0.1 s. In: the actuator
// outputs, mapped onto JSBSim properties by --actuator CHANNEL:PROPERTY:GAIN[:OFFSET] (entries for one property add).
// Channels given with --servo-channel go through the servo signal chain first (avionics/servo_chain.h, at the physics
// step), set by --set avionics/servo/{pwm-period-s,pwm-phase-s,delay-s}=VALUE; it is off by default.
// --set PROP=VALUE sets a JSBSim property before the start (configurations: point masses, declared properties, ...);
// --at T:PROP=VALUE sets one when the simulated time reaches T (scenario events such as actuator failures). These and
// --actuator refuse a property the vehicle does not have, since JSBSim would create it silently.
//
// A SITL FC with its own startup (a vehicle repository's flight-controller build on the computer, PX4's
// simulator_mavlink in UDP mode): --sitl-udp LOCAL:REMOTE for the simulator link and --mavlink-udp LOCAL:REMOTE for its
// MAVLink instance, whose messages then go to the relay instead of the simulator link's.
// --relay-port N: every other MAVLink user (a flight script, a pilot, a ground station) on UDP 127.0.0.1:N; messages go
// to every peer heard in the last 10 s.
// --simclock FILE / --pilot-sync FILE (lockstep): the simulated time for a pilot process, and the time it lets the
// simulation run to (16 bytes each, two little-endian uint64: ns, then the CLOCK_MONOTONIC ns of the write). simhost
// does not step past the pilot's time while the pilot has written within the last second of wall time.
// --record-property P (repeatable): the properties after the fixed columns of --record (default: the elevator,
// aileron, rudder and throttle positions, thrust and rpm of a conventional JSBSim aircraft, those it has).
// --record rows are written by a thread of their own at normal priority: the loop copies a row's values into a
// preallocated ring and goes on (RecordWriter below), so the loop does not wait for the file. The file is the same as
// when the loop wrote it. In real time a row that finds the ring full is dropped and counted (record_rows_dropped); in
// lockstep, which has no deadline, the loop waits for room instead. A record that cannot be opened stops simhost at
// the start; one that could not be written in full makes the exit code 1 (after the summary).
// HITL (--serial) asks for real-time scheduling (Linux: SCHED_FIFO, priority up to 10, as RLIMIT_RTPRIO allows; macOS: the
// Mach time-constraint policy, reported as 1; platform.hpp); the summary's realtime_priority says what it got (0: none,
// the loop runs as a normal process). Lockstep has no deadline and stays normal.
// --lateness-log FILE (real time): every step's lateness in ms, one per line, written at the end (the summary keeps only
// the count of late steps and the largest); and FILE.steps.csv: for every step, ms after its slot (the wall time it was
// due) at its points: woken (the loop starts), physics done, HIL_SENSOR write returned, HIL_GPS write returned (when
// due), --record row handed to its writer, the lateness sample (after the progress line); and the loop thread's CPU
// time for the step.
// Kept in memory (it needs --duration, at most 86400 s, to size it) and written at the end, so the measurement adds no
// I/O to the loop; also when the loop ends on an error. A file that cannot be written makes the exit code 1, after the
// summary.
// --stop-if-armed: stop (as on SIGTERM) as soon as the FC says armed, in its HIL_ACTUATOR_CONTROLS or its HEARTBEAT (the
// HEARTBEAT also without HITL mode), for a timing run on a flight controller that must stay disarmed; the summary's
// stopped_armed says so and the exit code is 3.
#include <algorithm>
#include <atomic>
#include <csignal>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <fcntl.h>
#include <signal.h>
#include <sys/mman.h>
#include <poll.h>
#include <unistd.h>

#include <simgear/props/props.hxx>

#include "avionics.hpp"
#include "link.hpp"
#include "platform.hpp"
#include "servo_chain.h"
#include "vehicle.hpp"

namespace {

volatile std::sig_atomic_t g_stop = 0;
void on_signal(int) { g_stop = 1; }

struct Mapping {
  int channel;
  double gain, offset;
};

struct Event {
  double t;
  std::string property;
  double value;
};

// 16 bytes shared with another process through a mapped file (--simclock, --pilot-sync).
class SharedClock {
 public:
  explicit SharedClock(const std::string &path) {
    fd_ = ::open(path.c_str(), O_RDWR | O_CREAT | O_CLOEXEC, 0644);
    if (fd_ < 0 || ::ftruncate(fd_, 16) < 0) throw std::runtime_error("cannot open " + path);
    void *p = ::mmap(nullptr, 16, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, 0);
    if (p == MAP_FAILED) throw std::runtime_error("cannot map " + path);
    w_ = static_cast<volatile uint64_t *>(p);
    w_[0] = 0;
    w_[1] = 0;
  }
  ~SharedClock() {
    if (w_) ::munmap(const_cast<uint64_t *>(w_), 16);
    if (fd_ >= 0) ::close(fd_);
  }
  void write(uint64_t ns) {
    w_[0] = ns;
    w_[1] = static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count());
  }
  uint64_t value() const { return w_[0]; }
  uint64_t written_ns() const { return w_[1]; }

 private:
  int fd_ = -1;
  volatile uint64_t *w_ = nullptr;
};

// One --record row: the values the loop had at the step; the writer formats them.
struct RecordRow {
  simhost::Truth t;
  bool armed;
  float controls[16];
};

// --record rows out of the real-time loop. One producer (the loop), one consumer (the writer thread), a ring of
// preallocated slots and two atomic counters: the loop's side has no allocation, no lock, no system call. The writer
// wakes every 20 ms, formats the rows in order into the one stream (so its state, such as the precision, carries
// from row to row as before) and lets the stream write. A row that finds the ring full is dropped and counted, or, with
// wait_when_full (lockstep: no deadline), the loop waits for room. finish() (also the destructor, on the way out of an
// exception) writes the rows left and flushes.
class RecordWriter {
 public:
  using Format = std::function<void(std::ostream &, const RecordRow &, const double *columns)>;
  static constexpr uint64_t kSlots = 4096;   // 82 s of rows at 50 Hz

  RecordWriter(std::ostream &out, size_t n_columns, Format format, bool wait_when_full)
      : out_(out), n_columns_(n_columns), rows_(kSlots), columns_(kSlots * n_columns), format_(std::move(format)),
        wait_when_full_(wait_when_full) {
    // the slots are written once here (value-initialised), so the loop does not fault their pages in. SIGINT and
    // SIGTERM stay with the loop's thread, where they end its waits: the writer starts with them blocked.
    sigset_t block, old;
    sigemptyset(&block);
    sigaddset(&block, SIGINT);
    sigaddset(&block, SIGTERM);
    pthread_sigmask(SIG_BLOCK, &block, &old);
    try {
      thread_ = std::thread([this] { run(); });
    } catch (...) {
      pthread_sigmask(SIG_SETMASK, &old, nullptr);
      throw;
    }
    pthread_sigmask(SIG_SETMASK, &old, nullptr);
  }
  ~RecordWriter() { finish(); }
  RecordWriter(const RecordWriter &) = delete;
  RecordWriter &operator=(const RecordWriter &) = delete;

  // The loop: the next free slot and its column values to fill, then commit(); nullptr when the ring is full (the row
  // is counted as dropped) unless wait_when_full, which waits until the writer makes room.
  RecordRow *claim(double **columns) {
    const uint64_t head = head_.load(std::memory_order_relaxed);
    while (head - tail_.load(std::memory_order_acquire) >= kSlots) {
      if (!wait_when_full_) {
        ++dropped_;
        return nullptr;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    *columns = columns_.data() + (head % kSlots) * n_columns_;
    return &rows_[head % kSlots];
  }
  void commit() { head_.store(head_.load(std::memory_order_relaxed) + 1, std::memory_order_release); }

  // The rows left written, the stream flushed, the thread ended. The counts below are final after it.
  void finish() {
    if (!thread_.joinable()) return;
    stop_.store(true, std::memory_order_release);
    thread_.join();
  }
  uint64_t written() const { return tail_.load(std::memory_order_acquire); }
  uint64_t dropped() const { return dropped_; }
  bool normal_priority() const { return normal_; }

 private:
  void run() {
    // the thread inherits the loop's real-time scheduling when the loop has it: leave it
    normal_ = simhost::platform::normal_priority() == 0;
    for (;;) {
      const bool last = stop_.load(std::memory_order_acquire);   // before the head: a stopped loop's rows are all in
      const uint64_t head = head_.load(std::memory_order_acquire);
      for (uint64_t k = tail_.load(std::memory_order_relaxed); k != head; ++k) {
        format_(out_, rows_[k % kSlots], columns_.data() + (k % kSlots) * n_columns_);
        tail_.store(k + 1, std::memory_order_release);
      }
      if (last) break;
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    out_.flush();
  }

  std::ostream &out_;
  const size_t n_columns_;
  std::vector<RecordRow> rows_;
  std::vector<double> columns_;
  Format format_;
  const bool wait_when_full_;
  alignas(64) std::atomic<uint64_t> head_{0};   // rows committed by the loop
  alignas(64) std::atomic<uint64_t> tail_{0};   // rows formatted by the writer
  std::atomic<bool> stop_{false};
  uint64_t dropped_ = 0;   // the loop's
  bool normal_ = false;    // the writer's, read after the join
  std::thread thread_;     // last: everything above exists when it starts
};

std::pair<int, int> port_pair(const std::string &v) {
  const size_t k = v.find(':');
  if (k == std::string::npos) throw std::invalid_argument(v);
  return {std::stoi(v.substr(0, k)), std::stoi(v.substr(k + 1))};
}

struct Options {
  std::string vehicle, serial, record, extra, simclock, pilot_sync, lateness_log;
  std::pair<int, int> sitl_udp{0, 0}, mavlink_udp{0, 0};
  std::vector<std::string> record_props;
  std::vector<int> servo_channels;
  double servo_period = 0.0, servo_phase = 0.0, servo_delay = 0.0;
  std::vector<Event> events;
  int sitl_port = 0, baud = 2000000, relay_port = 0;
  bool lockstep = false, stop_if_armed = false;
  double lat = 22.9100, lon = 120.3110, agl = 0.19, heading = 0.0, duration = 0.0, physics_dt = 0.001, hil_dt = 0.004;
  unsigned seed = 1;
  std::map<std::string, std::vector<Mapping>> actuators;
  std::vector<std::pair<std::string, double>> sets;
};

[[noreturn]] void usage(const char *why) {
  std::fprintf(stderr,
               "%s\nusage: simhost --vehicle DIR (--sitl-port N | --sitl-udp L:R [--mavlink-udp L:R]) [--lockstep [--simclock F --pilot-sync F]]\n"
               "               | --serial DEV [--baud B])\n"
               "               [--actuator CH:PROP:GAIN[:OFFSET]]... [--servo-channel CH]... [--set PROP=VALUE]...\n"
               "               [--at T:PROP=VALUE]... [--lat D --lon D --agl M --heading D]\n"
               "               [--duration S] [--record FILE.csv [--record-property P]...] [--seed N] [--relay-port N]\n"
               "               [--lateness-log FILE] [--stop-if-armed]\n",
               why);
  std::exit(2);
}

Options parse(int argc, char **argv) {
  Options o;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    const auto next = [&]() -> std::string {
      if (i + 1 >= argc) usage(("missing value after " + a).c_str());
      return argv[++i];
    };
    if (a == "--vehicle") o.vehicle = next();
    else if (a == "--sitl-port") o.sitl_port = std::stoi(next());
    else if (a == "--sitl-udp") o.sitl_udp = port_pair(next());
    else if (a == "--mavlink-udp") o.mavlink_udp = port_pair(next());
    else if (a == "--simclock") o.simclock = next();
    else if (a == "--pilot-sync") o.pilot_sync = next();
    else if (a == "--record-property") o.record_props.push_back(next());
    else if (a == "--lockstep") o.lockstep = true;
    else if (a == "--serial") o.serial = next();
    else if (a == "--baud") o.baud = std::stoi(next());
    else if (a == "--relay-port") o.relay_port = std::stoi(next());
    else if (a == "--lat") o.lat = std::stod(next());
    else if (a == "--lon") o.lon = std::stod(next());
    else if (a == "--agl") o.agl = std::stod(next());
    else if (a == "--heading") o.heading = std::stod(next());
    else if (a == "--duration") o.duration = std::stod(next());
    else if (a == "--record") o.record = next();
    else if (a == "--lateness-log") o.lateness_log = next();
    else if (a == "--stop-if-armed") o.stop_if_armed = true;
    else if (a == "--seed") o.seed = static_cast<unsigned>(std::stoul(next()));
    else if (a == "--actuator") {
      const std::string v = next();
      std::vector<std::string> f;
      size_t start = 0;
      for (size_t k; (k = v.find(':', start)) != std::string::npos; start = k + 1) f.push_back(v.substr(start, k - start));
      f.push_back(v.substr(start));
      if (f.size() < 3 || f.size() > 4) usage(("bad --actuator " + v).c_str());
      o.actuators[f[1]].push_back({std::stoi(f[0]), std::stod(f[2]), f.size() == 4 ? std::stod(f[3]) : 0.0});
    } else if (a == "--servo-channel") {
      o.servo_channels.push_back(std::stoi(next()));
    } else if (a == "--set") {
      const std::string v = next();
      const size_t k = v.find('=');
      if (k == std::string::npos) usage(("bad --set " + v).c_str());
      const std::string key = v.substr(0, k);
      const double val = std::stod(v.substr(k + 1));
      if (key == "avionics/servo/pwm-period-s") o.servo_period = val;
      else if (key == "avionics/servo/pwm-phase-s") o.servo_phase = val;
      else if (key == "avionics/servo/delay-s") o.servo_delay = val;
      else if (key.rfind("avionics/", 0) == 0) usage(("unknown avionics setting " + key).c_str());
      else o.sets.emplace_back(key, val);
    } else if (a == "--at") {
      const std::string v = next();
      const size_t c = v.find(':'), k = v.find('=');
      if (c == std::string::npos || k == std::string::npos || k < c) usage(("bad --at " + v).c_str());
      o.events.push_back({std::stod(v.substr(0, c)), v.substr(c + 1, k - c - 1), std::stod(v.substr(k + 1))});
    } else usage(("unknown option " + a).c_str());
  }
  if (o.vehicle.empty()) usage("--vehicle is required");
  if ((o.sitl_port > 0) + (o.sitl_udp.first > 0) + !o.serial.empty() != 1)
    usage("give exactly one of --sitl-port, --sitl-udp and --serial");
  if (o.lockstep && !o.serial.empty()) usage("--lockstep is for SITL");
  if (o.mavlink_udp.first > 0 && o.sitl_udp.first <= 0) usage("--mavlink-udp goes with --sitl-udp");
  if ((!o.simclock.empty() || !o.pilot_sync.empty()) && !o.lockstep) usage("--simclock and --pilot-sync need --lockstep");
  if (!std::isfinite(o.duration) || o.duration < 0) usage("--duration must be a finite number of seconds, 0 or more");
  if (!o.lateness_log.empty() && !(o.duration > 0 && o.duration <= 86400))
    usage("--lateness-log needs --duration S, 0 < S <= 86400 (its samples are kept in memory)");
  return o;
}

}  // namespace

int main(int argc, char **argv) {
  using namespace simhost;
  const Options o = parse(argc, argv);
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);
  try {
    Vehicle vehicle(o.vehicle, o.physics_dt);
    std::ofstream rec;   // --record: opened before the link waits for the FC, so a path that cannot be written stops at once
    if (!o.record.empty()) {
      rec.open(o.record);
      if (!rec) throw std::runtime_error("cannot open the record " + o.record);
    }
    const int substeps = static_cast<int>(std::lround(o.hil_dt / o.physics_dt));
    struct Target {
      SGPropertyNode *node;
      std::vector<Mapping> maps;
    };
    std::vector<Target> targets;
    for (const auto &[prop, maps] : o.actuators) {
      if (!vehicle.has(prop)) throw std::runtime_error("--actuator: the vehicle has no property " + prop);
      for (const Mapping &m : maps)
        if (m.channel < 0 || m.channel >= 16) throw std::runtime_error("--actuator: the channel must be 0..15");
      targets.push_back({vehicle.node(prop), maps});
    }
    for (const auto &[prop, value] : o.sets) {
      if (!vehicle.has(prop)) throw std::runtime_error("--set: the vehicle has no property " + prop);
      vehicle.set(prop, value);
    }
    std::vector<Event> events = o.events;
    std::sort(events.begin(), events.end(), [](const Event &a, const Event &b) { return a.t < b.t; });
    for (const Event &e : events)
      if (!vehicle.has(e.property)) throw std::runtime_error("--at: the vehicle has no property " + e.property);
    size_t next_event = 0;
    vehicle.start(o.lat, o.lon, o.agl, o.heading);

    // Servo signal chain on the servo channels, ticked at the physics step.
    const int n_servo = static_cast<int>(o.servo_channels.size());
    const int servo_cap = std::max(1, static_cast<int>(std::lround(o.servo_delay / o.physics_dt)));
    sc_ticks servo_ticks{1, 0, 0};
    if (sc_ticks_from(o.servo_period, o.servo_phase, o.servo_delay, o.physics_dt, servo_cap, &servo_ticks) != 0)
      throw std::runtime_error("servo chain: period, phase and delay must be whole multiples of the physics step");
    std::vector<double> servo_state(static_cast<size_t>(sc_state_size(n_servo, servo_cap)));
    std::vector<double> servo_in(static_cast<size_t>(n_servo), 0.0), servo_out(static_cast<size_t>(n_servo), 0.0);
    sc_reset(servo_state.data(), n_servo, servo_cap, servo_in.data());
    for (int ch : o.servo_channels)
      if (ch < 0 || ch >= 16) throw std::runtime_error("--servo-channel must be 0..15");

    AvionicsProfile profile;
    profile.seed = o.seed;
    Avionics avionics(profile);
    ImuWindow imu;

    std::cerr << "simhost: vehicle " << o.vehicle << ", physics " << o.physics_dt * 1e3 << " ms x " << substeps
              << ", HIL " << o.hil_dt * 1e3 << " ms" << (o.lockstep ? ", lockstep" : ", real time") << ", " << o.sets.size()
              << " settings, " << events.size() << " events, servo chain on " << n_servo << " channels (frame "
              << servo_ticks.frame << ", phase " << servo_ticks.phase << ", delay " << servo_ticks.delay << " steps)\n";
    const int realtime_priority = o.serial.empty() ? 0 : platform::request_realtime(o.hil_dt);
    if (!o.serial.empty()) std::cerr << "simhost: " << platform::realtime_description(realtime_priority) << '\n';
    Link link = o.sitl_port > 0 ? Link::tcp_server(o.sitl_port, 120.0)
                : o.sitl_udp.first > 0 ? Link::udp(o.sitl_udp.first, o.sitl_udp.second) : Link::serial(o.serial, o.baud);
    std::cerr << "simhost: simulator link " << link.description() << '\n';
    std::unique_ptr<Link> mav;
    if (o.mavlink_udp.first > 0) {
      mav = std::make_unique<Link>(Link::udp(o.mavlink_udp.first, o.mavlink_udp.second));
      std::cerr << "simhost: MAVLink link " << mav->description() << '\n';
    }
    std::unique_ptr<Relay> relay;
    if (o.relay_port > 0) {
      relay = std::make_unique<Relay>(o.relay_port);
      std::cerr << "simhost: MAVLink relay on UDP 127.0.0.1:" << o.relay_port << '\n';
    }
    std::unique_ptr<SharedClock> simclock, pilot_sync;
    if (!o.simclock.empty()) simclock = std::make_unique<SharedClock>(o.simclock);
    if (!o.pilot_sync.empty()) pilot_sync = std::make_unique<SharedClock>(o.pilot_sync);

    // record: fixed columns, then the record properties (by default those of a conventional JSBSim aircraft it has)
    struct Column {
      std::string name, property;
      double scale;
      SGPropertyNode *node = nullptr;   // resolved once: a lookup by name parses the path (and allocates) each time
    };
    std::vector<Column> columns;
    if (o.record_props.empty()) {
      const Column defaults[] = {{"elevator_rad", "fcs/elevator-pos-rad", 1.0}, {"aileron_rad", "fcs/aileron-pos-rad", 1.0},
                                 {"rudder_rad", "fcs/rudder-pos-rad", 1.0}, {"throttle", "fcs/throttle-pos-norm", 1.0},
                                 {"thrust_N", "propulsion/engine/thrust-lbs", 4.4482216152605},
                                 {"rpm", "propulsion/engine/propeller-rpm", 1.0}};
      for (const Column &c : defaults)
        if (vehicle.has(c.property)) columns.push_back(c);
    } else {
      for (const std::string &p : o.record_props) {
        if (!vehicle.has(p)) throw std::runtime_error("--record-property: the vehicle has no property " + p);
        columns.push_back({p, p, 1.0});
      }
    }
    for (Column &c : columns) c.node = vehicle.node(c.property);
    std::unique_ptr<RecordWriter> recorder;   // after rec: ends (writes the rows left) before rec closes
    if (!o.record.empty()) {
      rec << "t_s,lat_deg,lon_deg,alt_msl_m,agl_m,roll_deg,pitch_deg,yaw_deg,p_rad_s,q_rad_s,r_rad_s,airspeed_m_s,alpha_deg,"
             "beta_deg,vn_m_s,ve_m_s,vd_m_s,on_ground,armed";
      for (int c = 0; c < 16; ++c) rec << ",ctrl" << c;
      for (const Column &c : columns) rec << ',' << c.name;
      rec << '\n';
      const size_t n_columns = columns.size();
      const auto format = [n_columns](std::ostream &out, const RecordRow &r, const double *col) {
        constexpr double D = 180.0 / M_PI;
        const Truth &t = r.t;
        out << t.time_s << ',' << std::setprecision(10) << t.lat_deg << ',' << t.lon_deg << std::setprecision(6) << ','
            << t.alt_msl_m << ',' << t.alt_agl_m << ',' << t.roll_rad * D << ',' << t.pitch_rad * D << ',' << t.yaw_rad * D
            << ',' << t.rate_inertial_rad_s[0] << ',' << t.rate_inertial_rad_s[1] << ',' << t.rate_inertial_rad_s[2] << ','
            << t.airspeed_m_s << ',' << t.alpha_rad * D << ',' << t.beta_rad * D << ',' << t.v_ned_m_s[0] << ','
            << t.v_ned_m_s[1] << ',' << t.v_ned_m_s[2] << ',' << t.on_ground << ',' << r.armed;
        for (float c : r.controls) out << ',' << c;
        for (size_t i = 0; i < n_columns; ++i) out << ',' << col[i];
        out << '\n';
      };
      recorder = std::make_unique<RecordWriter>(rec, n_columns, format, o.lockstep);
    }

    float controls[16] = {};
    bool armed = false, answered = false;
    uint64_t t_us = 0, last_answer_us = 0;
    long steps = 0, waits_timed_out = 0, waits_interrupted = 0, late_steps = 0;
    double first_timeout_s = -1.0;   // simulated time of the first lockstep wait that timed out
    double max_late_ms = 0.0;
    std::vector<float> lateness;   // --lateness-log
    struct StepTiming {
      long step;
      float woken, physics, sensor, gps, record, end, cpu;   // ms
    };
    std::vector<StepTiming> step_timing;   // --lateness-log: FILE.steps.csv
    const bool timing = !o.lateness_log.empty();
    if (timing) {
      const size_t n = static_cast<size_t>(o.duration / o.hil_dt) + 16;   // --duration checked in parse()
      lateness.reserve(n);
      step_timing.reserve(n);
    }
    using Clock = std::chrono::steady_clock;
    Clock::time_point t_woken{}, t_physics{}, t_sensor{}, t_gps{}, t_record{};
    const auto thread_cpu_ns = []() {
      timespec c{};
      ::clock_gettime(CLOCK_THREAD_CPUTIME_ID, &c);
      return static_cast<int64_t>(c.tv_sec) * 1000000000 + c.tv_nsec;
    };
    int64_t cpu_woken = 0;
    // Real time: the longest time without actuator outputs while armed (the physics then flies on the last ones). Not in
    // lockstep: there the wait for each answer covers it, and wall time between answers means nothing.
    double max_gap_ms = 0.0;
    long actuator_messages = 0;
    auto last_actuator = std::chrono::steady_clock::now();
    const auto note_gap = [&]() {
      if (!armed || o.lockstep) return;
      const auto gap = std::chrono::steady_clock::now() - last_actuator;
      max_gap_ms = std::max(max_gap_ms, std::chrono::duration<double, std::milli>(gap).count());
    };
    const int gps_every = static_cast<int>(std::lround(profile.gps_period_s / o.hil_dt));
    auto wall_next = std::chrono::steady_clock::now();
    long pilot_waits = 0;

    // Messages of the simulator link: the actuator outputs; to the relay too unless a MAVLink link carries the rest.
    bool stopped_armed = false;
    const auto stop_armed = [&](const char *source) {
      if (!o.stop_if_armed || g_stop) return;
      g_stop = 1;
      stopped_armed = true;
      std::cerr << "simhost: the FC says armed (" << source << ") at t " << static_cast<double>(t_us) * 1e-6
                << " s: stopping (--stop-if-armed)\n";
    };
    const auto handle = [&](const mavlink_message_t &m) {
      if (relay && !mav) relay->to_peers(m);
      if (m.msgid == MAVLINK_MSG_ID_HEARTBEAT && o.stop_if_armed && m.compid == MAV_COMP_ID_AUTOPILOT1) {
        mavlink_heartbeat_t h;
        mavlink_msg_heartbeat_decode(&m, &h);
        if (h.type != MAV_TYPE_GCS && (h.base_mode & MAV_MODE_FLAG_SAFETY_ARMED)) stop_armed("HEARTBEAT");
        return;
      }
      if (m.msgid != MAVLINK_MSG_ID_HIL_ACTUATOR_CONTROLS) return;
      mavlink_hil_actuator_controls_t a;
      mavlink_msg_hil_actuator_controls_decode(&m, &a);
      note_gap();
      last_actuator = std::chrono::steady_clock::now();
      ++actuator_messages;
      std::memcpy(controls, a.controls, sizeof controls);
      armed = (a.mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
      if (armed) stop_armed("HIL_ACTUATOR_CONTROLS");
      answered = true;
      last_answer_us = a.time_usec;
    };
    const auto handle_mav = [&](const mavlink_message_t &m) {
      if (relay) relay->to_peers(m);
    };
    // Serve every link and the relay until `done` (or the time is up); true if done.
    uint8_t dgram[2048];
    const auto service = [&](double timeout_s, const std::function<bool()> &done) {
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_s);
      for (;;) {
        link.drain(handle);
        if (mav) mav->drain(handle_mav);
        if (done && done()) return true;
        const auto left = std::chrono::duration_cast<std::chrono::microseconds>(deadline - std::chrono::steady_clock::now()).count();
        if (left <= 0 || g_stop) return false;
        pollfd p[3];
        int n = 0, i_mav = -1, i_relay = -1;
        p[n++] = {link.fd(), POLLIN, 0};
        if (mav) { i_mav = n; p[n++] = {mav->fd(), POLLIN, 0}; }
        if (relay) { i_relay = n; p[n++] = {relay->fd(), POLLIN, 0}; }
        timespec ts{static_cast<time_t>(left / 1000000), static_cast<long>(left % 1000000) * 1000};
        const int r = platform::poll_until(p, static_cast<nfds_t>(n), &ts);
        if (r < 0) {
          if (errno == EINTR) continue;
          throw std::runtime_error("poll failed");
        }
        if (r == 0) continue;
        // UDP: an error is the peer's port not open yet (ICMP refused); reading clears it
        if ((p[0].revents & POLLIN) || (link.is_udp() && (p[0].revents & POLLERR))) link.pump(handle);
        else if (p[0].revents & (POLLERR | POLLHUP)) throw std::runtime_error(link.description() + " lost");
        if (i_mav >= 0 && (p[i_mav].revents & (POLLIN | POLLERR))) mav->pump(handle_mav);
        if (i_relay >= 0 && (p[i_relay].revents & POLLIN)) {
          const size_t got = relay->from_peer(dgram, sizeof dgram);
          if (got) (mav ? *mav : link).send_raw(dgram, got);
        }
      }
    };

    std::exception_ptr loop_error;   // an error ends the loop; the record, timing and summary are still written
    try {
      while (!g_stop) {
        if (timing) {
          t_woken = Clock::now();
          cpu_woken = thread_cpu_ns();
        }
        // lockstep with a pilot: step while the simulated time has not passed the time it allows, so it ends at most one
        // step past it (the pilot wakes once the time reaches its wake-up, which is rarely on the step grid and may round
        // above it: stopping at or before it would leave both waiting), and only while the pilot keeps writing
        if (pilot_sync && answered) {
          const uint64_t now_ns = t_us * 1000;
          const auto pilot_holds = [&]() {
            const uint64_t w = pilot_sync->written_ns();
            if (w == 0 || now_ns <= pilot_sync->value()) return false;
            const uint64_t now = static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count());
            return now - w < 1000000000ULL;
          };
          if (pilot_holds()) {
            ++pilot_waits;
            // a short poll: the pilot answers within about 0.2 ms, and a 0.5 ms poll made each wait 0.9 ms on average,
            // a third of a SITL flight's wall time
            while (!g_stop && pilot_holds()) service(0.00005, nullptr);
          }
        }
        while (next_event < events.size() && events[next_event].t <= static_cast<double>(t_us) * 1e-6 + 1e-9) {
          const Event &e = events[next_event++];
          vehicle.set(e.property, e.value);
          std::cerr << "simhost: t " << static_cast<double>(t_us) * 1e-6 << " s: " << e.property << " = " << e.value << '\n';
        }
        for (int sub = 0; sub < substeps; ++sub) {
          double ch[16];
          for (int c = 0; c < 16; ++c) ch[c] = controls[c];
          if (n_servo > 0) {
            for (int j = 0; j < n_servo; ++j) servo_in[static_cast<size_t>(j)] = controls[o.servo_channels[static_cast<size_t>(j)]];
            sc_tick(servo_state.data(), n_servo, servo_cap, &servo_ticks, servo_in.data(), servo_out.data());
            for (int j = 0; j < n_servo; ++j) ch[o.servo_channels[static_cast<size_t>(j)]] = servo_out[static_cast<size_t>(j)];
          }
          for (const Target &tg : targets) {
            double v = 0.0;
            for (const Mapping &m : tg.maps) v += m.gain * ch[m.channel] + m.offset;
            tg.node->setDoubleValue(v);
          }
          if (!vehicle.step(1)) throw std::runtime_error("JSBSim stopped");
          imu.add(vehicle);
        }
        if (timing) t_physics = Clock::now();
        t_us += static_cast<uint64_t>(std::lround(o.hil_dt * 1e6));
        ++steps;
        if (simclock) simclock->write(t_us * 1000);
        const Truth t = vehicle.truth();

        mavlink_message_t out;
        const mavlink_hil_sensor_t s = avionics.sensor(imu.sample(t), t_us);
        mavlink_msg_hil_sensor_encode(1, 51, &out, &s);
        link.send(out);
        if (timing) t_sensor = Clock::now();
        if (steps % gps_every == 0) {
          const mavlink_hil_gps_t g = avionics.gps(t, t_us);
          mavlink_msg_hil_gps_encode(1, 51, &out, &g);
          link.send(out);
        }
        if (timing) t_gps = Clock::now();

        if (recorder && steps % 5 == 0) {
          double *col = nullptr;
          if (RecordRow *r = recorder->claim(&col)) {
            r->t = t;
            r->armed = armed;
            std::memcpy(r->controls, controls, sizeof controls);
            for (size_t i = 0; i < columns.size(); ++i) col[i] = columns[i].node->getDoubleValue() * columns[i].scale;
            recorder->commit();
          }
        }
        if (timing) t_record = Clock::now();
        if (steps % static_cast<long>(std::lround(5.0 / o.hil_dt)) == 0)
          std::cerr << "simhost: t " << t.time_s << " s, agl " << t.alt_agl_m << " m, airspeed " << t.airspeed_m_s
                    << " m/s, armed " << armed << ", waits timed out " << waits_timed_out << ", late steps " << late_steps
                    << " (max " << max_late_ms << " ms)" << '\n';

        if (o.lockstep && answered) {
          // Lockstep: wait for PX4's answer to this step (its time follows the HIL_SENSOR time).
          if (!service(2.0, [&]() { return last_answer_us >= t_us; })) {
            if (g_stop) {
              ++waits_interrupted;   // a stop request ended the wait: not a missed reply
            } else {
              if (waits_timed_out == 0) first_timeout_s = static_cast<double>(t_us) * 1e-6;
              ++waits_timed_out;
            }
          }
        } else {
          // Real time (HITL, or SITL before PX4 first answers): keep the HIL period on the wall clock, serve what comes.
          // A step is late when its sensor message leaves more than one HIL period after its slot.
          note_gap();   // also a gap that has not ended
          const auto now = std::chrono::steady_clock::now();
          if (steps > 1) {
            const double late_ms = std::chrono::duration<double, std::milli>(now - wall_next).count();
            if (late_ms > max_late_ms) max_late_ms = late_ms;
            if (late_ms > o.hil_dt * 1e3) ++late_steps;
            if (timing) {
              lateness.push_back(static_cast<float>(late_ms));
              const auto ms = [&](Clock::time_point x) {
                return static_cast<float>(std::chrono::duration<double, std::milli>(x - wall_next).count());
              };
              step_timing.push_back({steps, ms(t_woken), ms(t_physics), ms(t_sensor), ms(t_gps), ms(t_record),
                                     static_cast<float>(late_ms), static_cast<float>((thread_cpu_ns() - cpu_woken) * 1e-6)});
            }
          }
          wall_next += std::chrono::microseconds(static_cast<long>(std::lround(o.hil_dt * 1e6)));
          const double left = std::chrono::duration<double>(wall_next - std::chrono::steady_clock::now()).count();
          service(left > 0 ? left : 0.0, nullptr);
        }
        if (o.duration > 0 && t.time_s >= o.duration) break;
      }
    } catch (...) {
      loop_error = std::current_exception();
    }
    bool write_failed = false;
    if (recorder) {
      recorder->finish();
      std::cerr << "simhost: record " << o.record << ": " << recorder->written() << " rows, " << recorder->dropped()
                << " dropped" << (recorder->dropped() ? " (the ring was full: the writer fell behind)\n" : "\n");
      if (!recorder->normal_priority()) std::cerr << "simhost: the record writer could not leave real-time scheduling\n";
      rec.close();
      if (!rec) {
        std::cerr << "simhost: cannot write the record " << o.record << ": it is incomplete\n";
        write_failed = true;
      }
    }
    if (!o.lateness_log.empty()) {
      std::ofstream lf(o.lateness_log);
      lf << std::setprecision(6);
      for (float v : lateness) lf << v << '\n';
      lf.close();
      if (!lf) {
        std::cerr << "simhost: cannot write " << o.lateness_log << '\n';
        write_failed = true;
      }
      std::ofstream sf(o.lateness_log + ".steps.csv");
      sf << "step,woken_ms,physics_ms,sensor_write_ms,gps_write_ms,record_ms,end_ms,cpu_ms\n" << std::setprecision(6);
      for (const StepTiming &x : step_timing)
        sf << x.step << ',' << x.woken << ',' << x.physics << ',' << x.sensor << ',' << x.gps << ',' << x.record << ',' << x.end
           << ',' << x.cpu << '\n';
      sf.close();
      if (!sf) {
        std::cerr << "simhost: cannot write " << o.lateness_log << ".steps.csv\n";
        write_failed = true;
      }
    }
    std::cerr << "simhost: stopped at " << steps * o.hil_dt << " s simulated, " << waits_timed_out
              << " lockstep waits timed out, " << late_steps << " late steps (max lateness " << max_late_ms << " ms), "
              << pilot_waits << " waits for the pilot, " << actuator_messages << " actuator messages"
              << (o.lockstep ? std::string() : " (longest gap while armed " + std::to_string(max_gap_ms) + " ms)") << '\n';
    // One machine-readable line for the runner: the first timeout locates a lockstep problem in simulated time.
    std::cerr << "simhost-summary: {\"simulated_s\": " << steps * o.hil_dt << ", \"steps\": " << steps << ", \"lockstep\": " << (o.lockstep ? "true" : "false")
              << ", \"lockstep_waits_timed_out\": " << waits_timed_out << ", \"first_timeout_simulated_s\": "
              << (first_timeout_s < 0 ? std::string("null") : std::to_string(first_timeout_s))
              << ", \"lockstep_waits_ended_by_stop\": " << waits_interrupted << ", \"late_steps\": " << late_steps
              << ", \"max_lateness_ms\": " << max_late_ms << ", \"pilot_waits\": " << pilot_waits
              << ", \"actuator_messages\": " << actuator_messages << ", \"realtime_priority\": " << realtime_priority
              << ", \"max_actuator_gap_ms\": "
              << (o.lockstep ? std::string("null") : std::to_string(max_gap_ms)) << ", \"record_rows_dropped\": "
              << (recorder ? std::to_string(recorder->dropped()) : std::string("null"))
              << ", \"stopped_armed\": " << (stopped_armed ? "true" : "false") << "}\n";
    if (loop_error) std::rethrow_exception(loop_error);
    if (write_failed) return 1;
    return stopped_armed ? 3 : 0;
  } catch (const std::exception &e) {
    std::cerr << "simhost: " << e.what() << '\n';
    return 1;
  }
}
