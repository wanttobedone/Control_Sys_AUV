#include "rov_auv2_estimation/config.h"
#include "rov_auv2_estimation/px4_io.h"
#include "rov_auv2_estimation/recording.h"

#include <algorithm>
#include <iostream>

namespace rov_auv2
{
namespace
{

std::string number(double value)
{
  if (!std::isfinite(value))
  {
    return "null";
  }
  std::ostringstream out;
  out << std::setprecision(12) << value;
  return out.str();
}

void reportPressure(const EstimationSession &session)
{
  std::cout << ",\"surface_first_us\":0,\"surface_last_us\":0,\"pressure_sources\":[";
  for (std::size_t i = 0; i < session.pressureSources().size(); ++i)
  {
    if (i != 0)
    {
      std::cout << ',';
    }
    const auto &d = session.pressureSources()[i];
    if (!d.packets)
    {
      std::cout << "null";
      continue;
    }
    const auto &v = d.last;
    std::cout << "{\"instance\":" << i << ",\"packets\":" << d.packets
              << ",\"device_id\":" << v.device_id << ",\"is_external\":"
              << (v.is_external ? (*v.is_external ? "true" : "false") : "null")
              << ",\"sample_us\":" << v.sample_us << ",\"published_us\":" << v.stamp_us
              << ",\"received_us\":" << d.received_us
              << ",\"pressure_pa\":" << number(v.pressure_pa)
              << ",\"temperature_c\":" << number(v.temperature_c)
              << ",\"error_count\":" << v.error_count << ",\"error_increase\":" << d.error_increase
              << ",\"counter_reset\":" << d.counter_reset << ",\"check\":\"" << reason(d.check)
              << "\"}";
  }
  std::cout << ']';
}

void report(const Recording &result, const SessionConfig &cfg)
{
  const auto &session = result.session;
  const auto &z = result.end;
  const Time now = result.received_us;
  const auto &c = session.counts();
  // ZYX 俯仰、横滚角仅用于阅读静止回放的量级。没有绝对航向时不报告北向角。
  const Mat3 R = z.q_local_frd.toRotationMatrix();
  const double deg = 180.0 / std::acos(-1.0);
  const double roll = z.attitude_valid ? deg * std::atan2(R(2, 1), R(2, 2)) : kInvalid;
  const double pitch =
      z.attitude_valid ? -deg * std::asin(std::clamp(R(2, 0), -1.0, 1.0)) : kInvalid;
  std::cout << std::boolalpha << "{\"records\":" << result.records
            << ",\"status_version\":" << io::Status::MESSAGE_VERSION
            << ",\"status_packets\":" << c.status_packets
            << ",\"armed_reports\":" << c.armed_reports
            << ",\"disarmed_fresh\":" << session.locked(now) << ",\"imu_packets\":" << c.imu_packets
            << ",\"unequal_intervals\":" << c.unequal_intervals
            << ",\"imu_without_lock\":" << c.imu_without_lock << ",\"imu_steps\":" << c.imu_steps
            << ",\"imu_rejected\":" << c.imu_rejected << ",\"imu_check\":\""
            << reason(session.imuCheck()) << "\""
            << ",\"stale_imu_packets\":" << c.stale_imu_packets
            << ",\"imu_interruptions\":" << c.imu_interruptions
            << ",\"imu_interruptions_after_alignment\":" << c.imu_interruptions_after_alignment
            << ",\"imu_short_gaps\":" << c.imu_short_gaps
            << ",\"last_gap_missing_us\":" << c.last_gap_missing_us
            << ",\"last_short_gap_us\":" << c.last_short_gap_us
            << ",\"imu_degraded\":" << session.imuDegraded()
            << ",\"continuity_lost\":" << result.continuity_lost
            << ",\"lock_lost\":" << result.lock_lost << ",\"passed\":" << result.passed
            << ",\"last_imu_fault_us\":" << c.last_imu_fault_us << ",\"last_imu_fault\":\""
            << reason(c.last_imu_fault) << "\""
            << ",\"first_alignment_us\":" << result.first_alignment_us
            << ",\"latest_us\":" << z.stamp_us << ",\"attitude_valid\":" << z.attitude_valid
            << ",\"roll_deg\":" << number(roll) << ",\"pitch_deg\":" << number(pitch)
            << ",\"xy_valid\":" << z.xy_valid
            << ",\"absolute_heading_valid\":" << z.absolute_heading_valid
            << ",\"pressure_packets\":" << c.pressure_packets
            << ",\"pressure_rejected\":" << c.pressure_rejected << ",\"pressure_check\":\""
            << reason(session.pressureCheck()) << "\"" << ",\"air_id\":" << session.airId()
            << ",\"water_id\":" << cfg.adapter.water_id
            << ",\"surface_pa\":" << number(session.surfacePa())
            << ",\"depth_valid\":" << z.depth_valid << ",\"depth_m\":" << number(z.depth_m)
            << ",\"depth_queued\":" << c.depth_queued
            << ",\"depth_accepted\":" << z.diagnostics.accept_depth
            << ",\"depth_rejected\":" << z.diagnostics.reject_depth
            << ",\"depth_reset_count\":" << z.diagnostics.depth_reset_count
            << ",\"tilt_accepted\":" << z.diagnostics.accept_tilt
            << ",\"tilt_motion_skips\":" << z.tilt_motion_skips
            << ",\"tilt_degraded\":" << z.tilt_degraded
            << ",\"tilt_weak_updates\":" << z.tilt_weak_updates
            << ",\"tilt_rejected\":" << z.diagnostics.reject_tilt << ",\"dvl_check\":\""
            << reason(session.dvlCheck()) << "\"" << ",\"velocity_valid\":" << z.velocity_valid
            << ",\"dvl_accepted\":" << z.diagnostics.accept_dvl
            << ",\"dvl_rejected\":" << z.diagnostics.reject_dvl
            << ",\"clock_resets\":" << c.clock_resets << ",\"resets\":" << z.resets
            << ",\"replayed_steps\":" << z.replayed_steps;
  reportPressure(session);
  std::cout << "}\n";
}

int replay(const SessionConfig &cfg, const std::string &path)
{
  const auto result = readRecording(cfg, path);
  report(result, cfg);
  if (!result.passed)
  {
    std::cerr << "回放未满足上锁、对齐后连续性或所请求观测的有效条件\n";
    return 2;
  }
  return 0;
}
} // namespace
} // namespace rov_auv2

int main(int argc, char **argv)
{
  try
  {
    if (argc != 3)
    {
      throw std::invalid_argument("用法: auv2_replay CONFIG.yaml BAG，固定参考气压 101300 Pa");
    }
    return rov_auv2::replay(rov_auv2::loadConfig(argv[1]), argv[2]);
  }
  catch (const std::exception &e)
  {
    std::cerr << "回放停止: " << e.what() << '\n';
    return 1;
  }
}
