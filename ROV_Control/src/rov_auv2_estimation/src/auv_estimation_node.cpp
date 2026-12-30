#include "rov_auv2_estimation/config.h"
#include "rov_auv2_estimation/msg/auv_estimate.hpp"
#include "rov_auv2_estimation/px4_io.h"

#include <chrono>
#include <iostream>
#include <rclcpp/rclcpp.hpp>

namespace rov_auv2
{
using Report = rov_auv2_estimation::msg::AuvEstimate;

namespace
{
geometry_msgs::msg::Vector3 vectorMessage(const Vec3 &x)
{
  geometry_msgs::msg::Vector3 v;
  v.x = x.x();
  v.y = x.y();
  v.z = x.z();
  return v;
}
} // namespace

// 八桨艇状态估计节点。订阅飞控的 IMU、压力和上锁状态，每 20 ms 发布一次 AuvEstimate。
// 只读，不向飞控发任何消息。单线程执行，回调和定时发布不会同时进入 session_。
class EstimationNode final : public rclcpp::Node
{
public:
  EstimationNode()
      : Node("estimation"), config_(loadConfig(declare_parameter<std::string>("config", ""))),
        session_(config_)
  {
    const auto qos = rclcpp::SensorDataQoS().keep_last(64);
    status_ = create_subscription<io::Status>(io::kStatus, qos, [this](const io::Status &m)
                                              { io::receive(session_, m, clockUs()); });
    imu_ = create_subscription<io::Imu>(io::kImu, qos, [this](const io::Imu &m)
                                        { io::receive(session_, m, clockUs()); });
    for (int i = 0; i < 2; ++i)
    {
      pressure_[i] =
          create_subscription<io::Baro>(io::kPressure[i], qos, [this, i](const io::Baro &m)
                                        { io::receivePressure(session_, m, i, clockUs()); });
    }
    if (config_.dvl_enabled)
    {
      dvl_ = create_subscription<io::Bottom>(io::kDvl, qos, [this](const io::Bottom &m)
                                             { io::receive(session_, m, clockUs()); });
    }
    state_ = create_publisher<Report>("state/eskf/estimate", 5);
    output_ = create_wall_timer(std::chrono::milliseconds(20), [this]() { publish(); });
    RCLCPP_INFO(get_logger(), "只读估计，状态 %s，水压计 %u，DVL %s", io::kStatus.c_str(),
                config_.water_id, config_.dvl_enabled ? "开" : "关");
  }

private:
  Time clockUs() const
  {
    return get_clock()->now().nanoseconds() / 1000;
  }

  // 丢帧、断流次数变了就在终端留一行，最多每 5 s 一行。
  void warnLostImu(const Counters &counts, Time now_us)
  {
    const auto total = counts.imu_short_gaps + counts.imu_interruptions;
    if (total == warned_ || now_us - warned_us_ < 5000000)
    {
      return;
    }
    RCLCPP_WARN(get_logger(), "IMU 丢帧累计 %llu 次，断流累计 %llu 次",
                static_cast<unsigned long long>(counts.imu_short_gaps),
                static_cast<unsigned long long>(counts.imu_interruptions));
    warned_ = total;
    warned_us_ = now_us;
  }

  void publish()
  {
    const Time now_us = clockUs();
    const Estimate z = session_.estimate(now_us);
    const Counters &counts = session_.counts();
    warnLostImu(counts, now_us);

    Report out;
    out.header.stamp = rclcpp::Time(z.stamp_us * 1000, RCL_ROS_TIME);
    out.header.frame_id = "auv2_local_frd";
    out.report_us = now_us;
    out.status_fresh = session_.statusFresh(now_us);
    out.disarmed_fresh = session_.locked(now_us);

    out.attitude_valid = z.attitude_valid;
    out.depth_valid = z.depth_valid;
    out.velocity_valid = z.velocity_valid;
    out.q_local_frd.w = z.q_local_frd.w();
    out.q_local_frd.x = z.q_local_frd.x();
    out.q_local_frd.y = z.q_local_frd.y();
    out.q_local_frd.z = z.q_local_frd.z();
    out.angular_rate_frd_rad_s = vectorMessage(z.omega_frd_rad_s);
    out.velocity_frd_m_s = vectorMessage(z.velocity_frd_m_s);
    out.depth_m = z.depth_m;
    out.vertical_speed_m_s = z.vertical_speed_m_s;
    out.depth_variance_m2 = z.depth_variance_m2;
    out.surface_pa = kSurfacePa;
    out.last_depth_us = z.last_depth_us;
    out.last_dvl_us = z.last_dvl_us;

    out.water_device_id = config_.water_id;
    for (std::size_t i = 0; i < out.pressure_sources.size(); ++i)
    {
      const PressureReading &reading = session_.pressureReadings()[i];
      auto &source = out.pressure_sources[i];
      source.packets = reading.packets;
      source.device_id = reading.last.device_id;
      source.sample_us = reading.last.sample_us;
      source.received_us = reading.received_us;
      source.pressure_pa = reading.last.pressure_pa;
      source.temperature_c = reading.last.temperature_c;
      source.error_count = reading.last.error_count;
      source.check = reason(reading.check);
    }

    out.imu_check = reason(session_.imuCheck(now_us));
    out.pressure_check = reason(session_.pressureCheck(now_us));
    out.dvl_check = reason(session_.dvlCheck());
    out.imu_rejected = counts.imu_rejected;
    out.imu_short_gaps = counts.imu_short_gaps;
    out.imu_interruptions = counts.imu_interruptions;
    out.last_imu_fault = reason(counts.last_imu_fault);
    out.last_imu_fault_us = counts.last_imu_fault_us;
    out.gyro_bias_learned = z.bias_learned;
    out.reset_count = z.resets;
    out.replayed_steps = z.replayed_steps;
    out.depth_accepted = z.diagnostics.accept_depth;
    out.depth_rejected = z.diagnostics.reject_depth;
    out.depth_reset_count = z.diagnostics.depth_reset_count;
    out.tilt_accepted = z.diagnostics.accept_tilt;
    out.dvl_accepted = z.diagnostics.accept_dvl;
    out.dvl_rejected = z.diagnostics.reject_dvl;
    state_->publish(out);
  }

  SessionConfig config_;
  EstimationSession session_;
  std::uint64_t warned_ = 0; // 上次写日志时的次数和时刻
  Time warned_us_ = 0;
  rclcpp::Subscription<io::Status>::SharedPtr status_;
  rclcpp::Subscription<io::Imu>::SharedPtr imu_;
  rclcpp::Subscription<io::Baro>::SharedPtr pressure_[2];
  rclcpp::Subscription<io::Bottom>::SharedPtr dvl_;
  rclcpp::Publisher<Report>::SharedPtr state_;
  rclcpp::TimerBase::SharedPtr output_;
};
} // namespace rov_auv2

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  try
  {
    rclcpp::spin(std::make_shared<rov_auv2::EstimationNode>());
  }
  catch (const std::exception &e)
  {
    std::cerr << "八桨状态估计退出: " << e.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
