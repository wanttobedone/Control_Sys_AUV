#pragma once
#include "rov_auv2_estimation/session.h"
#include <string>

namespace rov_auv2
{
// 读取 rov_bringup/config/auv2_estimation.yaml。缺项或类型不对时抛出异常。
// 节点启动时读一次，离线回放共用，保证两边用的是同一组数。
SessionConfig loadConfig(const std::string &file);
} // namespace rov_auv2
