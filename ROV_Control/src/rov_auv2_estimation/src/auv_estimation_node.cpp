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

// 单线程只读估计。上锁静止对齐完成后跨解锁连续运行，始终没有飞控输入发布者。
// 启动时解析固定参数，传感器回调只入站，定时发布则保证传感器停报后会撤销有效位。
class EstimationNode final : public rclcpp::Node
{
public:
  EstimationNode()
      : Node("estimation"), config_(loadConfig(declare_parameter<std::string>("config", ""))),
        session_(config_)
  {
    const auto qos = rclcpp::SensorDataQoS().keep_last(64);
    status_ = create_subscription<io::Status>(io::kStatus, qos,
                                              [this](const io::Status &m)
                                              {
                                                if (sources_ok_)
                                                {
                                                  io::receive(session_, m, clockUs());
                                                }
                                              });
    imu_ = create_subscription<io::Imu>(io::kImu, qos,
                                        [this](const io::Imu &m)
                                        {
                                          if (sources_ok_)
                                          {
                                            io::receive(session_, m, clockUs());
                                          }
                                        });
    air_ = create_subscription<io::Air>(io::kAir, qos,
                                        [this](const io::Air &m)
                                        {
                                          if (sources_ok_)
                                          {
                                            io::receive(session_, m, clockUs());
                                          }
                                        });
    for (int i = 0; i < 2; ++i)
    {
      pressure_[i] =
          create_subscription<io::Baro>(io::kPressure[i], qos,
                                        [this, i](const io::Baro &m)
                                        {
                                          if (sources_ok_)
                                          {
                                            io::receivePressure(session_, m, i, clockUs());
                                          }
                                        });
    }
    if (config_.dvl_enabled)
    {
      dvl_ = create_subscription<io::Bottom>(io::kDvl, qos,
                                             [this](const io::Bottom &m)
                                             {
                                               if (sources_ok_)
                                               {
                                                 io::receive(session_, m, clockUs());
                                               }
                                             });
    }
    state_ = create_publisher<Report>("state/eskf/estimate", 5);
    graph_ = create_wall_timer(std::chrono::milliseconds(200), [this]() { checkSources(); });
    output_ = create_wall_timer(std::chrono::milliseconds(20), [this]() { publish(); });
    RCLCPP_INFO(get_logger(), "只读估计，状态 %s，水压 ID %u，DVL %s", io::kStatus.c_str(),
                config_.adapter.water_id, config_.dvl_enabled ? "开" : "关");
    RCLCPP_INFO(get_logger(), "IMU 陀螺覆盖容差 %lld us，短周期 %lld us，恢复期 %lld us",
                static_cast<long long>(config_.adapter.gyro_coverage_tolerance_us),
                static_cast<long long>(config_.adapter.imu_short_gap_period_us),
                static_cast<long long>(config_.imu_gap_recovery_us));
    RCLCPP_INFO(get_logger(), "深度连续拒收恢复 %lld us，倾角校正%s，静止 %lld us，间隔 %lld us",
                static_cast<long long>(config_.estimator.depth_recovery_us),
                config_.estimator.tilt_enabled ? "开" : "关",
                static_cast<long long>(config_.estimator.tilt_still_us),
                static_cast<long long>(config_.estimator.tilt_interval_us));
  }

private:
  Time clockUs() const
  {
    return get_clock()->now().nanoseconds() / 1000;
  }

  template <class Msg> bool singleSource(const rclcpp::Subscription<Msg> &sub)
  {
    const auto endpoints = get_publishers_info_by_topic(sub.get_topic_name());
    if (endpoints.empty())
    {
      return true; // 未接入时依赖各路新鲜度检查
    }
    if (endpoints.size() != 1 ||
        endpoints.front().topic_type() != rosidl_generator_traits::name<Msg>())
    {
      return false;
    }
    const auto &hash = endpoints.front().topic_type_hash();
    // XRCE 端点可能未公布摘要，因此仍须在开机前核对固件和 px4_msgs 版本。
    return hash.version == 0 || io::hashString(hash) == io::expectedHash<Msg>();
  }

  void checkSources()
  {
    const bool valid = singleSource(*status_) && singleSource(*imu_) && singleSource(*air_) &&
                       singleSource(*pressure_[0]) && singleSource(*pressure_[1]) &&
                       (!dvl_ || singleSource(*dvl_));
    if (!valid && sources_ok_)
    {
      session_.invalidateSource();
      RCLCPP_ERROR(get_logger(), "存在多发布者或类型冲突，已清空本段估计及采样历史");
    }
    sources_ok_ = valid;
  }

  void publish()
  {
    const Time now_us = clockUs();
    const Estimate z = session_.estimate(now_us);
    Report out;
    out.header.stamp = rclcpp::Time(z.stamp_us * 1000, RCL_ROS_TIME);
    out.header.frame_id = "auv2_local_frd";
    out.report_us = now_us;
    out.sources_consistent = sources_ok_;
    out.status_fresh = session_.statusFresh(now_us);
    out.disarmed_fresh = session_.locked(now_us);
    out.attitude_valid = z.attitude_valid;
    out.xy_valid = z.xy_valid;
    out.absolute_heading_valid = z.absolute_heading_valid;
    out.depth_valid = z.depth_valid;
    out.velocity_valid = z.velocity_valid;
    out.q_local_frd.w = z.attitude_valid ? z.q_local_frd.w() : kInvalid;
    out.q_local_frd.x = z.attitude_valid ? z.q_local_frd.x() : kInvalid;
    out.q_local_frd.y = z.attitude_valid ? z.q_local_frd.y() : kInvalid;
    out.q_local_frd.z = z.attitude_valid ? z.q_local_frd.z() : kInvalid;
    out.angular_rate_frd_rad_s = vectorMessage(z.omega_frd_rad_s);
    out.velocity_frd_m_s = vectorMessage(z.velocity_frd_m_s);
    out.depth_m = z.depth_m;
    out.vertical_speed_m_s = z.vertical_speed_m_s;
    out.depth_variance_m2 = z.depth_variance_m2;
    out.last_depth_us = z.last_depth_us;
    out.last_dvl_us = z.last_dvl_us;
    out.air_device_id = session_.airId();
    out.air_selection_valid = session_.airValid(now_us);
    out.water_device_id = config_.adapter.water_id;
    out.surface_pa = session_.surfacePa();
    // 保留既有消息布局。固定参考无采样窗口，两个时刻均为 0。
    out.surface_first_us = 0;
    out.surface_last_us = 0;
    for (std::size_t i = 0; i < out.pressure_sources.size(); ++i)
    {
      const auto &d = session_.pressureSources()[i];
      auto &dest = out.pressure_sources[i];
      dest.packets = d.packets;
      dest.device_id = d.last.device_id;
      dest.external_known = d.last.is_external.has_value();
      dest.is_external = d.last.is_external.value_or(false);
      dest.sample_us = d.last.sample_us;
      dest.published_us = d.last.stamp_us;
      dest.received_us = d.received_us;
      dest.age_us = d.last.sample_us > 0 ? now_us - d.last.sample_us : 0;
      dest.pressure_pa = d.last.pressure_pa;
      dest.temperature_c = d.last.temperature_c;
      dest.error_count = d.last.error_count;
      dest.error_increase = d.error_increase;
      dest.counter_reset = d.counter_reset;
      dest.check = reason(d.check);
    }
    out.imu_check = reason(session_.imuCheck());
    const auto &counts = session_.counts();
    out.imu_rejected = counts.imu_rejected;
    out.stale_imu_packets = counts.stale_imu_packets;
    out.imu_interruptions = counts.imu_interruptions;
    out.imu_interruptions_after_alignment = counts.imu_interruptions_after_alignment;
    out.imu_short_gaps = counts.imu_short_gaps;
    out.last_gap_missing_us = counts.last_gap_missing_us;
    out.last_short_gap_us = counts.last_short_gap_us;
    out.imu_degraded = session_.imuDegraded();
    if (counts.imu_short_gaps != reported_short_gaps_)
    {
      reported_short_gaps_ = counts.imu_short_gaps;
      RCLCPP_WARN(get_logger(), "IMU 单帧近似累计 %llu 次，最近缺口 %lld us，源时刻 %lld us",
                  static_cast<unsigned long long>(counts.imu_short_gaps),
                  static_cast<long long>(counts.last_gap_missing_us),
                  static_cast<long long>(counts.last_short_gap_us));
    }
    out.last_imu_fault_us = counts.last_imu_fault_us;
    out.last_imu_fault = reason(counts.last_imu_fault);
    out.clock_resets = counts.clock_resets;
    out.pressure_check = reason(session_.pressureCheck());
    out.dvl_check = reason(session_.dvlCheck());
    out.reset_count = z.resets;
    out.replayed_steps = z.replayed_steps;
    out.depth_accepted = z.diagnostics.accept_depth;
    out.depth_rejected = z.diagnostics.reject_depth;
    out.depth_reset_count = z.diagnostics.depth_reset_count;
    out.tilt_accepted = z.diagnostics.accept_tilt;
    out.tilt_rejected = z.diagnostics.reject_tilt;
    out.tilt_motion_skips = z.tilt_motion_skips;
    out.tilt_degraded = z.tilt_degraded;
    out.tilt_weak_updates = z.tilt_weak_updates;
    out.dvl_accepted = z.diagnostics.accept_dvl;
    out.dvl_rejected = z.diagnostics.reject_dvl;
    state_->publish(out);
  }

  SessionConfig config_;
  EstimationSession session_;
  std::uint64_t reported_short_gaps_ = 0;
  bool sources_ok_ = false;
  rclcpp::Subscription<io::Status>::SharedPtr status_;
  rclcpp::Subscription<io::Imu>::SharedPtr imu_;
  rclcpp::Subscription<io::Air>::SharedPtr air_;
  rclcpp::Subscription<io::Baro>::SharedPtr pressure_[2];
  rclcpp::Subscription<io::Bottom>::SharedPtr dvl_;
  rclcpp::Publisher<Report>::SharedPtr state_;
  rclcpp::TimerBase::SharedPtr graph_, output_;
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
    std::cerr << "八桨只读估计失败: " << e.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
