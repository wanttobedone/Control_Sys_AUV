#pragma once

#include "rov_auv2_estimation/msg/bottom_track.hpp"
#include "rov_auv2_estimation/session.h"
#include <px4_msgs/msg/sensor_baro.hpp>
#include <px4_msgs/msg/sensor_combined.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <string>

// 飞控消息到估计输入的字段对照，实时节点和离线回放共用。
// px4_msgs 必须与飞控固件同一版本。两版 SensorBaro 字段数不同、话题同名，混用会读出错误的数。
namespace rov_auv2::io
{
using Status = px4_msgs::msg::VehicleStatus;
using Imu = px4_msgs::msg::SensorCombined;
using Baro = px4_msgs::msg::SensorBaro;
using Bottom = rov_auv2_estimation::msg::BottomTrack;

inline const std::string kStatus =
    "/fmu/out/vehicle_status_v" + std::to_string(Status::MESSAGE_VERSION);
inline constexpr char kImu[] = "/fmu/out/sensor_combined";
inline constexpr const char *kPressure[] = {"/fmu/out/sensor_baro0", "/fmu/out/sensor_baro1"};
inline constexpr char kDvl[] = "sensors/bottom_track";

inline void receive(EstimationSession &session, const Status &m, Time now)
{
  const bool disarmed = m.arming_state == Status::ARMING_STATE_DISARMED;
  session.onStatus(disarmed, disarmed || m.arming_state == Status::ARMING_STATE_ARMED, now);
}

inline void receive(EstimationSession &session, const Imu &m, Time now)
{
  ImuSample z;
  z.stamp_us = static_cast<Time>(m.timestamp);
  z.gyro_dt_us = m.gyro_integral_dt;
  for (int i = 0; i < 3; ++i)
  {
    z.gyro_frd_rad_s[i] = m.gyro_rad[i];
    z.accel_frd_m_s2[i] = m.accelerometer_m_s2[i];
  }
  // 陀螺撞满量程时照常积分，倾角的误差由重力拉回来。
  z.accel_valid = m.accelerometer_clipping == 0 &&
                  m.accelerometer_timestamp_relative != Imu::RELATIVE_TIMESTAMP_INVALID;
  z.gyro_calibration = m.gyro_calibration_count;
  z.accel_calibration = m.accel_calibration_count;
  session.onImu(z, now);
}

// instance 为话题序号，0 或 1。哪个是外置水压计由设备号决定，与序号无关。
inline void receivePressure(EstimationSession &session, const Baro &m, int instance, Time now)
{
  RawBaro z;
  z.instance = instance;
  z.sample_us = static_cast<Time>(m.timestamp_sample);
  z.device_id = m.device_id;
  z.pressure_pa = m.pressure;
  z.temperature_c = m.temperature;
  z.error_count = m.error_count;
  session.onPressure(z, now);
}

inline void receive(EstimationSession &session, const Bottom &m, Time)
{
  const Time stamp = Time(m.header.stamp.sec) * 1000000 + m.header.stamp.nanosec / 1000;
  const Vec3 velocity(m.velocity_m_s.x, m.velocity_m_s.y, m.velocity_m_s.z);
  const Mat3 covariance =
      Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(m.covariance_m2_s2.data());
  session.onDvl(stamp, m.bottom_lock, velocity, covariance);
}
} // namespace rov_auv2::io
