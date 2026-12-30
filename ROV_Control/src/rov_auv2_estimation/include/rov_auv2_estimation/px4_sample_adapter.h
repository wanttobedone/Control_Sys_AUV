#pragma once

#include <Eigen/Core>
#include <cstdint>
#include <limits>

// 传感器样本的数据类型，以及飞控原始压力到深度的换算。
// 这里只看单独一帧，不记前后关系，也不看 Jetson 时钟。
namespace rov_auv2
{
// 源时刻一律用整数微秒。先作差，再转秒，避免两个大数相减丢精度。
using Time = std::int64_t;
using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;
constexpr double kInvalid = std::numeric_limits<double>::quiet_NaN();

// 固定参考气压，单位 Pa。上电、断线都不改它，以后只由地面站的「压力标定」更新。
constexpr double kSurfacePa = 101300.0;

// 一帧数据的处理结果。坏帧只丢它自己，不影响前后帧。
enum class Check
{
  Ok,
  Waiting,      // 还没收到能用的数据
  Timeout,      // 收到过，但已经停了
  Invalid,      // 时间戳或数值不合法，或超出探头量程
  Late,         // 重复、乱序，或早于还能重算的历史
  Clipped,      // 加计撞满量程，本帧只用陀螺
  Gap,          // IMU 断流后的第一帧，倾角从这一帧的重力重新取
  Unconfigured, // 配置里没有这路传感器
  OtherDevice,  // 不是配置的外置水压计
  LostLock      // DVL 没有锁底
};
// 供 ROS 消息、回放和网页显示的英文短码。
const char *reason(Check value);

// 一帧飞控 IMU。由 px4_io.h 照抄 SensorCombined 的数值，机体系 FRD（前、右、下）。
struct ImuSample
{
  Time stamp_us = 0;   // 本帧陀螺积分的结束时刻
  Time gyro_dt_us = 0; // 本帧陀螺积分的时长，用来看中间有没有丢帧
  Vec3 gyro_frd_rad_s = Vec3::Zero();
  Vec3 accel_frd_m_s2 = Vec3::Zero(); // 比力，静止水平时为 (0, 0, -g)
  bool accel_valid = true;            // false 为加计撞满量程，或本帧没有加计
  std::uint8_t gyro_calibration = 0;  // 飞控每重新校准一次就加 1
  std::uint8_t accel_calibration = 0;
};

// 与上一帧的间隔超过本帧积分时长的 1.5 倍，说明中间至少丢了一帧。
inline bool framesLost(Time step_us, const ImuSample &imu)
{
  return 2 * step_us > 3 * imu.gyro_dt_us;
}

// 飞控转发的一帧原始绝压。机内气压计和外置水压计都走这个格式，靠 device_id 区分。
struct RawBaro
{
  int instance = 0;   // 0 或 1，对应话题 sensor_baro0、sensor_baro1
  Time sample_us = 0; // 采样时刻
  std::uint32_t device_id = 0;
  double pressure_pa = kInvalid;
  double temperature_c = kInvalid;
  std::uint32_t error_count = 0; // 飞控驱动累计的总线错误，只供显示
};

struct DepthSample
{
  Time stamp_us = 0;
  double depth_m = kInvalid; // 感压面相对水面的深度，向下为正。杆臂留给滤波器扣
  double variance_m2 = kInvalid;
};

// 已锁底的对底速度，已转到机体系 FRD。
struct DvlSample
{
  Time stamp_us = 0;
  Vec3 velocity_frd_m_s = Vec3::Zero();
  Mat3 covariance_frd = Mat3::Zero();
};

// 外置探头的绝压换成深度，h = (p - kSurfacePa) / (rho * g)。
// 只有返回 Ok 时才写 out。water_id 为 0 表示没有配置水压计。
Check depthFromPressure(const RawBaro &raw, std::uint32_t water_id, double density_kg_m3,
                        double gravity_m_s2, double variance_m2, DepthSample &out);
} // namespace rov_auv2
