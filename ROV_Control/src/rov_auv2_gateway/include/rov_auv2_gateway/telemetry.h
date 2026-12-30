#pragma once

#include <cstdint>
#include <json/json.h>
#include <rov_auv2_estimation/msg/auv_estimate.hpp>
#include <string>

namespace rov_auv2::gateway
{
using Report = rov_auv2_estimation::msg::AuvEstimate;
using TimeUs = std::int64_t;

// 把最近一份估计报告转成发给地面站的一行 JSON。
//
// 一行里有四组，分别是估计器诊断、姿态、深度和外置水压。各组能不能用由估计器判断，
// 这里只换成地面站的字段。报告停了 250 ms，四组一起标成 stale，再来一份就恢复。
class Summary
{
public:
  // vehicle 为艇号，boot 为 Jetson 本次开机的编号，origin 为 live 或 sim。
  Summary(const std::string &vehicle, const std::string &boot, const std::string &origin);
  // now_us 为收到报告时的本机单调钟，不用消息里的时间，免得受对时影响。
  void onEstimate(const Report &report, TimeUs now_us);
  // 生成一行，末尾带换行。
  std::string buildTelemetry(TimeUs now_us);

private:
  Json::Value identity_; // 每行开头都一样的艇号、开机编号等
  Report last_;
  TimeUs received_us_ = 0; // 0 为还没收到过报告
  std::uint64_t sequence_ = 0;
};
} // namespace rov_auv2::gateway
