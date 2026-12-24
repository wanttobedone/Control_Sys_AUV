#pragma once

#include "rov_auv2_estimation/msg/bottom_track.hpp"
#include "rov_auv2_estimation/session.h"
#include <iomanip>
#include <px4_msgs/msg/sensor_baro.hpp>
#include <px4_msgs/msg/sensor_combined.hpp>
#include <px4_msgs/msg/vehicle_air_data.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <rosidl_typesupport_cpp/message_type_support.hpp>
#include <sstream>
#include <stdexcept>
#include <type_traits>
#include <utility>

// 只涉及实际读取的消息。实时节点和离线读取器共享这份字段映射、坐标和版本约束。
// 不能按 SensorBaro 话题名猜六字段/七字段。两版话题名相同，须分别编译。
namespace rov_auv2::io
{
using Status = px4_msgs::msg::VehicleStatus;
using Imu = px4_msgs::msg::SensorCombined;
using Baro = px4_msgs::msg::SensorBaro;
using Air = px4_msgs::msg::VehicleAirData;
using Bottom = rov_auv2_estimation::msg::BottomTrack;

inline const std::string kStatus =
    "/fmu/out/vehicle_status_v" + std::to_string(Status::MESSAGE_VERSION);
inline constexpr char kImu[] = "/fmu/out/sensor_combined";
inline constexpr char kAir[] = "/fmu/out/vehicle_air_data";
inline constexpr const char *kPressure[] = {"/fmu/out/sensor_baro0", "/fmu/out/sensor_baro1"};
inline constexpr char kDvl[] = "sensors/bottom_track";

template <class Msg, class = void> struct HasExternal : std::false_type
{
};
template <class Msg>
struct HasExternal<Msg, std::void_t<decltype(std::declval<Msg>().is_external)>> : std::true_type
{
};
static_assert((Status::MESSAGE_VERSION == 4 && !HasExternal<Baro>::value) ||
                  (Status::MESSAGE_VERSION == 5 && HasExternal<Baro>::value),
              "VehicleStatus and SensorBaro must come from the same supported px4_msgs revision");

// 用本次编译生成的 RIHS 类型摘要核对录包元数据。摘要覆盖成员类型和次序。
inline std::string hashString(const rosidl_type_hash_t &hash)
{
  std::ostringstream out;
  out << "RIHS" << std::hex << std::setfill('0') << std::setw(2) << int(hash.version) << '_';
  for (const auto byte : hash.value)
  {
    out << std::setw(2) << int(byte);
  }
  return out.str();
}

template <class Msg> const std::string &expectedHash()
{
  static const std::string value = []
  {
    const auto *support = rosidl_typesupport_cpp::get_message_type_support_handle<Msg>();
    const auto *hash = support->get_type_hash_func(support);
    if (!hash || !hash->version)
    {
      throw std::runtime_error("本地 ROS 接口缺少类型摘要");
    }
    return hashString(*hash);
  }();
  return value;
}

inline Time sourceUs(std::uint64_t value)
{
  // 保证以后转纳秒仍可表示。异常时间以 0 交给适配层拒绝。
  constexpr auto limit = std::uint64_t(std::numeric_limits<Time>::max() / 1000);
  return value <= limit ? static_cast<Time>(value) : 0;
}

inline void receive(EstimationSession &session, const Status &m, Time now)
{
  const bool disarmed = m.arming_state == Status::ARMING_STATE_DISARMED;
  session.onStatus(sourceUs(m.timestamp), disarmed, now,
                   disarmed || m.arming_state == Status::ARMING_STATE_ARMED);
}

inline void receive(EstimationSession &session, const Imu &m, Time now)
{
  RawImu z;
  z.stamp_us = sourceUs(m.timestamp);
  z.accel_relative_us = m.accelerometer_timestamp_relative;
  z.gyro_dt_us = m.gyro_integral_dt;
  z.accel_dt_us = m.accelerometer_integral_dt;
  for (int i = 0; i < 3; ++i)
  {
    z.gyro_frd_rad_s[i] = m.gyro_rad[i];
    z.accel_frd_m_s2[i] = m.accelerometer_m_s2[i];
  }
  z.gyro_clip = m.gyro_clipping;
  z.accel_clip = m.accelerometer_clipping;
  z.gyro_calibration = m.gyro_calibration_count;
  z.accel_calibration = m.accel_calibration_count;
  session.onImu(z, now);
}

inline void receive(EstimationSession &session, const Air &m, Time now)
{
  session.onAir(m.baro_device_id, sourceUs(m.timestamp_sample), now);
}

template <class Pressure>
void receivePressure(EstimationSession &session, const Pressure &m, int instance, Time now)
{
  RawBaro z;
  z.instance = instance;
  z.stamp_us = sourceUs(m.timestamp);
  z.sample_us = sourceUs(m.timestamp_sample);
  z.device_id = m.device_id;
  if constexpr (HasExternal<Pressure>::value)
  {
    z.is_external = m.is_external;
  }
  z.pressure_pa = m.pressure;
  z.temperature_c = m.temperature;
  z.error_count = m.error_count;
  session.onPressure(z, now);
}

inline void receive(EstimationSession &session, const Bottom &m, Time now)
{
  const auto &stamp = m.header.stamp;
  const bool frame_ok =
      m.header.frame_id == "dvl_sensor" && stamp.sec >= 0 && stamp.nanosec < 1000000000;
  const Time sample = frame_ok ? Time(stamp.sec) * 1000000 + stamp.nanosec / 1000 : 0;
  const Vec3 v(m.velocity_m_s.x, m.velocity_m_s.y, m.velocity_m_s.z);
  const Mat3 covariance =
      Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(m.covariance_m2_s2.data());
  session.onDvl(sample, m.bottom_lock, v, covariance, now);
}
} // namespace rov_auv2::io
