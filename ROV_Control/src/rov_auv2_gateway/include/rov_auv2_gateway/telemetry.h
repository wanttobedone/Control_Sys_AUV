#pragma once

#include <array>
#include <cstdint>
#include <json/json.h>
#include <rov_auv2_estimation/msg/auv_estimate.hpp>
#include <string>

namespace rov_auv2::gateway
{
using Report = rov_auv2_estimation::msg::AuvEstimate;
using TimeUs = std::int64_t;

// 输入的源时刻和 ROS 接收时刻均用 Jetson 时间。后续过期只按本机单调钟累计。
// 四项独立，水压计停报不遮住姿态，未接水平定位时不生成虚假经纬度或航向。
class Summary
{
public:
  Summary(const std::string &vehicle, const std::string &boot, const std::string &origin);
  void onEstimate(const Report &report, TimeUs ros_us, TimeUs steady_us);
  void invalidate(const std::string &reason);
  std::string buildTelemetry(TimeUs steady_us);

private:
  enum Index : std::size_t
  {
    Estimator,
    Attitude,
    Depth,
    Pressure
  };
  struct Sample
  {
    TimeUs source = 0;
    TimeUs updated = 0;
    TimeUs initial_age = 0;
    bool valid = false;
    std::string reason = "waiting";
    Json::Value data{Json::objectValue};
  };
  void updateSample(Index i, TimeUs stamp, bool valid, Json::Value data, const std::string &reason,
                    TimeUs ros_us, TimeUs steady_us);
  std::array<Sample, 4> samples_;
  std::uint64_t resets_ = 0;
  std::uint64_t clocks_ = 0;
  std::uint32_t depth_resets_ = 0;
  std::uint64_t sequence_ = 0;
  bool first_ = true;
  Json::Value identity_;
};
} // namespace rov_auv2::gateway
