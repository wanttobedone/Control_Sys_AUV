#pragma once
#include "ug_estimation/core/types.h"

namespace rov_auv2
{
struct DvlPrediction
{
  ug_ekf::Vec3 velocity_frd;
  Eigen::Matrix<double, 3, 15> H;
};

// 在 DVL 感测点建立观测，保留姿态和陀螺偏置对速度的影响。
DvlPrediction predictDvl(const ug_ekf::State &state, const ug_ekf::Vec3 &gyro,
                         const ug_ekf::Vec3 &arm);
} // namespace rov_auv2
