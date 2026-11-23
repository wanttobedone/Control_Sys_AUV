/**
 * 固定步长 RK4 预测器。
 * step 在一个 sample_period_s 内保持输入，rollout 对每段输入依次调用 step。
 * 每个内部子步调用连续模型四次；预测时间是数学时间，不会等待实际时间流逝。
 * 使用顺序：HippoDynamics::create → Rk4Predictor::create → step或rollout。
 * 只保存模型与积分配置，不保存反馈时间、参考轨迹或上一实际施加输入。
 */
#ifndef ROV_CONTROL_CORE_RK4_PREDICTOR_H_
#define ROV_CONTROL_CORE_RK4_PREDICTOR_H_
#include "rov_control_core/prediction/hippo_dynamics.h"
#include <cstddef>
#include <limits>
#include <vector>

namespace rov_control_core
{
struct IntegrationSettings
{
  double sample_period_s = 0.05;
  std::size_t substeps = 4;
};

struct PredictionStep
{
  AuvCtrlStateVector state = AuvCtrlStateVector::Zero();
  double min_submergence_margin_m = std::numeric_limits<double>::infinity();
  double max_quaternion_norm_error = 0.0;
  std::size_t model_evaluations = 0;
};

struct PredictionResult
{
  std::vector<AuvCtrlStateVector> states; // N+1 个节点，首个节点为规范化后的输入初态
  std::vector<PredictionStep> steps;      // N 个区间诊断
  std::size_t model_evaluations = 0;
};

class Rk4Predictor
{
public:
  // 输入：已校验的连续模型、预测区间时长[s]和每区间子步数。
  // 输出：固定设置的积分器，或采样设置错误；不在构造时运行预测。
  static Result<Rk4Predictor> create(const HippoDynamics &model,
                                     const IntegrationSettings &settings = {});
  // 输入：一个有效起点和整个sample_period_s内保持的物理输入。
  // 输出：一个区间后的状态及积分诊断。任一阶段失败则没有有效终态。
  Result<PredictionStep> step(const AuvCtrlStateVector &state, const ControlInput &input) const;
  // 输入：起点状态和N段物理输入，每段使用相同sample_period_s。
  // 输出：N+1个状态及N段诊断；失败信息包含区间/子步，不返回部分预测。
  // 返回值拥有自己的数组，调用者的初态/输入与以前的成功结果保持不变。
  Result<PredictionResult> rollout(const AuvCtrlStateVector &initialState,
                                   const std::vector<ControlInput> &inputs) const;

private:
  Rk4Predictor(const HippoDynamics &model, const IntegrationSettings &settings);
  Result<PredictionStep> rk4Substep(const AuvCtrlStateVector &state, const ControlInput &input,
                                    double h) const;
  // 检查外部初态；内部 RK4 阶段不调用该“接近单位长度”的检查。
  Result<AuvCtrlStateVector> normalizeInitialState(const AuvCtrlStateVector &state) const;
  HippoDynamics model_;
  IntegrationSettings settings_;
};
} // namespace rov_control_core
#endif
