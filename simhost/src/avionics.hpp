// The flight controller's sensors, between the physics and PX4: what the IMU, magnetometer, barometer, airspeed
// sensor and GPS would report for a given truth state. Noise is Gaussian with a fixed seed, so runs repeat.
#pragma once

#include <cstdint>
#include <random>

#include "mavlink_types.hpp"
#include "vehicle.hpp"

namespace simhost {

struct AvionicsProfile {
  double accel_noise_m_s2 = 0.05;
  double gyro_noise_rad_s = 0.003;
  // The IMU's range: a reading beyond it stays at the limit, as a real IMU's does. PX4's simulated IMU (SITL) has the same
  // range, but puts the value into 16 bits without a limit: 27 g of a touchdown would come out as 5 g the other way.
  // Just inside, because +16 g itself is one too many for 16 bits.
  double accel_range_m_s2 = 15.99 * 9.80665;
  double gyro_range_rad_s = 1999.0 * 0.017453292519943295;
  double mag_noise_gauss = 0.002;
  double baro_noise_pa = 1.5;
  double diff_pressure_noise_pa = 0.5;
  double gps_period_s = 0.1;
  double gps_eph_m = 0.5, gps_epv_m = 0.8;
  unsigned seed = 1;
};

// The IMU's sample. In the air it is the last physics frame. While the vehicle touched the ground in any frame since the
// last sample it is the mean of those frames: JSBSim's ground friction with Adams-Bashforth 2 makes the velocity of a
// vehicle at rest change sign every frame and never decay (docs/architecture.md). One frame out of four is then always the
// same half of that oscillation, a constant acceleration that does not exist; the mean is 0. Not in the air, where there
// is nothing to remove: the mean is 1.5 ms older, and a vehicle with little margin feels it (a vehicle repository's
// unstable aircraft oscillated in 8 of 40 SITL flights with the mean everywhere, in 0 of 40 without).
class ImuWindow {
 public:
  void add(const Vehicle &v);   // after every physics frame
  Truth sample(Truth t);        // `t`, the truth after the last frame, with the IMU's values; the next window starts

 private:
  double rate_[3] = {}, force_[3] = {};
  int n_ = 0;
  bool contact_ = false;
};

class Avionics {
 public:
  explicit Avionics(const AvionicsProfile &profile);
  mavlink_hil_sensor_t sensor(const Truth &t, uint64_t time_us);
  mavlink_hil_gps_t gps(const Truth &t, uint64_t time_us) const;
  const AvionicsProfile &profile() const { return p_; }

 private:
  double noise(double sigma) { return sigma > 0 ? sigma * gauss_(rng_) : 0.0; }
  AvionicsProfile p_;
  std::mt19937_64 rng_;
  std::normal_distribution<double> gauss_{0.0, 1.0};
};

}  // namespace simhost
