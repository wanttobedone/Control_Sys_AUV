#pragma once
#include "rov_auv2_estimation/session.h"
#include <string>

namespace rov_auv2
{
// 只在入口加载一次。两条入口共享配置，防止回放和 ROS 运行时使用不同时间门限。
SessionConfig loadConfig(const std::string &file);
} // namespace rov_auv2
