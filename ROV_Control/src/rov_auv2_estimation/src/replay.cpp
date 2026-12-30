// 离线回放。auv2_replay CONFIG.yaml BAG，结果为一行 JSON。
// 返回 0 为全程连续且末尾各路有效，返回 2 为中途失效过或末尾缺一路，返回 1 为没有跑起来。
#include "rov_auv2_estimation/config.h"
#include "rov_auv2_estimation/recording.h"

#include <algorithm>
#include <cmath>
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
  std::cout << ",\"pressure_sources\":[";
  for (const auto &d : session.pressureReadings())
  {
    std::cout << (&d == &session.pressureReadings().front() ? "" : ",");
    if (d.packets == 0)
    {
      std::cout << "null";
      continue;
    }
    std::cout << "{\"packets\":" << d.packets << ",\"device_id\":" << d.last.device_id
              << ",\"sample_us\":" << d.last.sample_us << ",\"received_us\":" << d.received_us
              << ",\"pressure_pa\":" << number(d.last.pressure_pa)
              << ",\"temperature_c\":" << number(d.last.temperature_c)
              << ",\"error_count\":" << d.last.error_count << ",\"check\":\"" << reason(d.check)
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
  // 按 Z-Y-X 分解出横滚、俯仰。姿态无效时四元数是 NaN，这里会输出 null。
  const Mat3 R = z.q_local_frd.toRotationMatrix();
  const double deg = 180.0 / std::acos(-1.0);
  const double roll = deg * std::atan2(R(2, 1), R(2, 2));
  const double pitch = -deg * std::asin(std::clamp(R(2, 0), -1.0, 1.0));
  std::cout << std::boolalpha << "{\"passed\":" << result.passed
            << ",\"continuity_lost\":" << result.continuity_lost
            << ",\"records\":" << result.records
            << ",\"first_attitude_us\":" << result.first_attitude_us
            << ",\"latest_us\":" << z.stamp_us << ",\"disarmed_fresh\":" << session.locked(now)
            << ",\"imu_packets\":" << c.imu_packets << ",\"imu_rejected\":" << c.imu_rejected
            << ",\"imu_short_gaps\":" << c.imu_short_gaps
            << ",\"imu_interruptions\":" << c.imu_interruptions << ",\"imu_check\":\""
            << reason(session.imuCheck(now)) << "\",\"last_imu_fault\":\""
            << reason(c.last_imu_fault) << "\",\"last_imu_fault_us\":" << c.last_imu_fault_us
            << ",\"attitude_valid\":" << z.attitude_valid << ",\"roll_deg\":" << number(roll)
            << ",\"pitch_deg\":" << number(pitch) << ",\"gyro_bias_learned\":" << z.bias_learned
            << ",\"water_id\":" << cfg.water_id << ",\"pressure_check\":\""
            << reason(session.pressureCheck(now)) << "\",\"depth_valid\":" << z.depth_valid
            << ",\"depth_m\":" << number(z.depth_m)
            << ",\"depth_accepted\":" << z.diagnostics.accept_depth
            << ",\"depth_rejected\":" << z.diagnostics.reject_depth
            << ",\"depth_reset_count\":" << z.diagnostics.depth_reset_count << ",\"dvl_check\":\""
            << reason(session.dvlCheck()) << "\",\"velocity_valid\":" << z.velocity_valid
            << ",\"dvl_accepted\":" << z.diagnostics.accept_dvl
            << ",\"dvl_rejected\":" << z.diagnostics.reject_dvl
            << ",\"tilt_accepted\":" << z.diagnostics.accept_tilt << ",\"resets\":" << z.resets
            << ",\"replayed_steps\":" << z.replayed_steps;
  reportPressure(session);
  std::cout << "}\n";
}
} // namespace
} // namespace rov_auv2

int main(int argc, char **argv)
{
  try
  {
    if (argc != 3)
    {
      throw std::invalid_argument("用法: auv2_replay CONFIG.yaml BAG");
    }
    const auto cfg = rov_auv2::loadConfig(argv[1]);
    const auto result = rov_auv2::readRecording(cfg, argv[2]);
    rov_auv2::report(result, cfg);
    return result.passed ? 0 : 2;
  }
  catch (const std::exception &e)
  {
    std::cerr << "回放停止: " << e.what() << '\n';
    return 1;
  }
}
