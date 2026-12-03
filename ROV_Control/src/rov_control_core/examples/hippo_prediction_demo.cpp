/**
 * 独立预测示例：YAML → 状态/请求 → 分配估计 → RK4 → CSV/配置快照。
 * 本程序不运行优化器，不发布执行器消息；输出只有模型预测。
 * YAML 仅属于示例入口，核心库没有 YAML/ROS 依赖。
 */
#include "rov_control_core/io/model_yaml.h"
#include "rov_control_core/prediction/rk4_predictor.h"
#include "rov_control_core/tracking/hippo_allocator.h"
#include <algorithm>
#include <charconv>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>
#include <yaml-cpp/yaml.h>

namespace
{
using namespace rov_control_core;

struct Arguments
{
  std::string config_path;
  std::string output_prefix;
};
struct RequestedSegment
{
  std::size_t steps = 0;
  ControlInput input;
};
struct DemoConfig
{
  std::string profile;
  HippoModelParams model;
  QuaternionSettings quaternion;
  IntegrationSettings integration;
  RobotState initial;
  double max_command = 0.0;
  std::vector<RequestedSegment> segments;
  YAML::Node snapshot; // 保留本次读取的所有值，写 manifest 时不重新读取源文件
};
struct DemoResult
{
  std::vector<ControlInput> requested;
  std::vector<AllocationOutput> allocated;
  PredictionResult prediction;
};

Result<Arguments> parseArguments(int argc, char **argv)
{
  Arguments out;
  for (int i = 1; i < argc; ++i)
  {
    const std::string key = argv[i];
    if (i + 1 >= argc || (key != "--config" && key != "--output-prefix"))
    {
      return Result<Arguments>::failure(
          ErrorCode::INVALID_ARGUMENT,
          "用法: hippo_prediction_demo --config 文件.yaml --output-prefix 输出前缀");
    }
    std::string &target = key == "--config" ? out.config_path : out.output_prefix;
    if (!target.empty())
    {
      return Result<Arguments>::failure(ErrorCode::INVALID_ARGUMENT, "参数重复: " + key);
    }
    target = argv[++i];
  }
  if (out.config_path.empty() || out.output_prefix.empty())
  {
    return Result<Arguments>::failure(ErrorCode::INVALID_ARGUMENT, "必须给出配置路径和输出前缀");
  }
  return Result<Arguments>::success(out);
}


// 输入：用户选择的YAML路径。输出：完整物理/数值配置及原始配置快照。
// 只检查格式和字段；物理合法性由模型create负责，避免维护两套物理约束。
Result<DemoConfig> loadConfig(const std::string &path)
{
  try
  {
    DemoConfig out;
    out.snapshot = YAML::LoadFile(path);
    const auto &root = out.snapshot;
    out.profile = root["profile"].as<std::string>();
    if (out.profile.empty())
    {
      throw std::invalid_argument("profile不能为空");
    }
    out.model = readModelParams(root["model"]);
    out.quaternion.norm_tolerance = readScalar(root["quaternion"]["norm_tolerance"], "范数容差");
    out.quaternion.min_norm = readScalar(root["quaternion"]["min_norm"], "范数下界");
    out.integration.sample_period_s =
        readScalar(root["integration"]["sample_period_s"], "采样周期");
    out.integration.substeps = readCount(root["integration"]["substeps"], "substeps");
    const auto initial = root["initial_state"];
    out.initial.p_W = readVector3(initial["p_W_m"], "初始世界位置");
    out.initial.v_W = readVector3(initial["v_W_mps"], "初始世界速度");
    out.initial.omega_B = readVector3(initial["omega_B_radps"], "初始机体角速度");
    const auto q = initial["q_WB_wxyz"];
    if (!q.IsSequence() || q.size() != 4)
    {
      throw std::invalid_argument("q_WB_wxyz必须恰好有4个分量");
    }
    out.initial.q_WB = Eigen::Quaterniond(readScalar(q[0], "qw"), readScalar(q[1], "qx"),
                                          readScalar(q[2], "qy"), readScalar(q[3], "qz"));
    out.max_command = readScalar(root["max_thruster_command"], "推进器指令上限");
    const Status allocationStatus = HippoAllocator::validateMaxCommand(out.max_command);
    if (!allocationStatus.ok())
    {
      return Result<DemoConfig>::failure(allocationStatus.code, allocationStatus.message);
    }
    const auto segments = root["input_segments"];
    if (!segments.IsSequence() || segments.size() == 0)
    {
      throw std::invalid_argument("input_segments必须是非空序列");
    }
    for (const auto &entry : segments)
    {
      RequestedSegment segment;
      segment.steps = readCount(entry["steps"], "输入段steps");
      segment.input.force_x_N = readScalar(entry["force_x_N"], "force_x_N");
      segment.input.torque_B_Nm = readVector3(entry["torque_B_Nm"], "torque_B_Nm");
      out.segments.push_back(segment);
    }
    return Result<DemoConfig>::success(std::move(out));
  }
  catch (const std::exception &error)
  {
    return Result<DemoConfig>::failure(ErrorCode::INVALID_ARGUMENT,
                                       "配置读取失败: " + std::string(error.what()));
  }
}

// 将“连续30步保持同一输入”等紧凑配置展开成逐区间输入；没有时间插值。
Result<std::vector<ControlInput>> expandInputSegments(const std::vector<RequestedSegment> &segments)
{
  std::vector<ControlInput> out;
  std::size_t count = 0;
  for (const auto &segment : segments)
  {
    if (segment.steps == 0 || segment.steps > out.max_size() - count)
    {
      return Result<std::vector<ControlInput>>::failure(ErrorCode::INVALID_SAMPLING,
                                                        "输入段总长度溢出或为零");
    }
    count += segment.steps;
  }
  if (count == 0)
  {
    return Result<std::vector<ControlInput>>::failure(ErrorCode::INVALID_SAMPLING, "没有输入段");
  }
  out.reserve(count);
  for (const auto &segment : segments)
  {
    out.insert(out.end(), segment.steps, segment.input);
  }
  return Result<std::vector<ControlInput>>::success(std::move(out));
}

// 示例的主调用链：创建模型/积分器 → 打包初态 → 分配每段请求 → 整段预测。
// 分配后achieved是静态估计，不是测量；模型内部仍可直接评估任意候选输入。
Result<DemoResult> runPrediction(const DemoConfig &config)
{
  const auto model = HippoDynamics::create(config.model, config.quaternion);
  if (!model.ok())
  {
    return Result<DemoResult>::failure(model.status().code, model.status().message);
  }
  const auto predictor = Rk4Predictor::create(model.value(), config.integration);
  if (!predictor.ok())
  {
    return Result<DemoResult>::failure(predictor.status().code, predictor.status().message);
  }
  const auto state = packState(config.initial, model.value().quaternionSettings());
  if (!state.ok())
  {
    return Result<DemoResult>::failure(state.status().code, state.status().message);
  }
  const auto inputs = expandInputSegments(config.segments);
  if (!inputs.ok())
  {
    return Result<DemoResult>::failure(inputs.status().code, inputs.status().message);
  }
  DemoResult out;
  out.requested = inputs.value();
  std::vector<ControlInput> allocatedInputs;
  allocatedInputs.reserve(out.requested.size());
  out.allocated.reserve(out.requested.size());
  const HippoAllocator allocator(config.max_command);
  for (const auto &request : out.requested)
  {
    const auto allocation = allocator.allocate(request.force_x_N, request.torque_B_Nm);
    if (!allocation.ok())
    {
      return Result<DemoResult>::failure(allocation.status().code, allocation.status().message);
    }
    out.allocated.push_back(allocation.value());
    ControlInput estimate;
    estimate.force_x_N = allocation.value().achieved[0];
    estimate.torque_B_Nm = allocation.value().achieved.tail<3>();
    allocatedInputs.push_back(estimate);
  }
  const auto prediction = predictor.value().rollout(state.value(), allocatedInputs);
  if (!prediction.ok())
  {
    return Result<DemoResult>::failure(prediction.status().code, prediction.status().message);
  }
  out.prediction = prediction.value();
  return Result<DemoResult>::success(std::move(out));
}

// 一行表示一个预测节点，其后输入/诊断列属于从该节点出发的区间。
// 末节点没有后继区间，因此对应列留空；时间相对预测起点，单位s。
Status writeCsv(const DemoResult &result, double samplePeriod, const std::string &path)
{
  if (std::filesystem::exists(path))
  {
    return {ErrorCode::INVALID_ARGUMENT, "输出已存在，拒绝覆盖: " + path};
  }
  std::ofstream stream(path);
  if (!stream)
  {
    return {ErrorCode::INVALID_ARGUMENT, "无法创建CSV: " + path};
  }
  stream << std::setprecision(17);
  stream
      << "prediction_step,prediction_time_s,pred_p_W_x_m,pred_p_W_y_m,pred_p_W_z_m,"
         "pred_q_WB_w,pred_q_WB_x,pred_q_WB_y,pred_q_WB_z,"
         "pred_v_B_x_mps,pred_v_B_y_mps,pred_v_B_z_mps,"
         "pred_omega_B_x_radps,pred_omega_B_y_radps,pred_omega_B_z_radps,"
         "request_Fx_N,request_Mx_Nm,request_My_Nm,request_Mz_Nm,"
         "allocated_estimate_Fx_N,allocated_estimate_Mx_Nm,allocated_estimate_My_Nm,"
         "allocated_estimate_Mz_Nm,thruster_0_N,thruster_1_N,thruster_2_N,thruster_3_N,"
         "throttle_0,throttle_1,throttle_2,throttle_3,throttle_4,throttle_5,throttle_6,throttle_7,"
         "allocation_scale,min_submergence_margin_m,max_quaternion_norm_error,model_evaluations\n";
  for (std::size_t i = 0; i < result.prediction.states.size(); ++i)
  {
    stream << i << ',' << static_cast<double>(i) * samplePeriod;
    for (Eigen::Index j = 0; j < 13; ++j)
    {
      stream << ',' << result.prediction.states[i][j];
    }
    if (i < result.requested.size())
    {
      stream << ',' << result.requested[i].force_x_N;
      for (Eigen::Index j = 0; j < 3; ++j)
      {
        stream << ',' << result.requested[i].torque_B_Nm[j];
      }
      for (Eigen::Index j = 0; j < 4; ++j)
      {
        stream << ',' << result.allocated[i].achieved[j];
      }
      for (Eigen::Index j = 0; j < 4; ++j)
      {
        stream << ',' << result.allocated[i].forces_N[j];
      }
      for (const double throttle : result.allocated[i].throttle)
      {
        stream << ',' << throttle;
      }
      stream << ',' << result.allocated[i].scale << ','
             << result.prediction.steps[i].min_submergence_margin_m << ','
             << result.prediction.steps[i].max_quaternion_norm_error << ','
             << result.prediction.steps[i].model_evaluations;
    }
    else
    {
      // 终节点没有后继区间；24列为空，不伪造末端控制或诊断。
      for (int column = 0; column < 24; ++column)
      {
        stream << ',';
      }
    }
    stream << '\n';
  }
  stream.flush();
  if (!stream)
  {
    return {ErrorCode::INVALID_ARGUMENT, "CSV写入失败: " + path};
  }
  return {};
}

// 保存这次实际计算的配置及规范化初态，使CSV离开源码目录后仍可追溯。
Status writeManifest(const DemoConfig &config, const DemoResult &result, const std::string &path)
{
  if (std::filesystem::exists(path))
  {
    return {ErrorCode::INVALID_ARGUMENT, "输出已存在，拒绝覆盖: " + path};
  }
  YAML::Node manifest;
  manifest["schema_version"] = 1;
  manifest["state_kind"] = "prediction";
  manifest["input_source"] = "allocation_estimate";
  manifest["config"] = YAML::Clone(config.snapshot);
  manifest["prediction_intervals"] = result.requested.size();
  manifest["prediction_duration_s"] =
      static_cast<double>(result.requested.size()) * config.integration.sample_period_s;
  manifest["model_evaluations"] = result.prediction.model_evaluations;
  manifest["quaternion_order"] = "wxyz";
  // 规范化后的真实计算初态也留存，原YAML只是配置输入。
  for (Eigen::Index i = 0; i < 13; ++i)
  {
    manifest["packed_initial_state"].push_back(result.prediction.states.front()[i]);
  }
  YAML::Emitter emitter;
  emitter.SetDoublePrecision(17);
  emitter << manifest;
  if (!emitter.good())
  {
    return {ErrorCode::INVALID_ARGUMENT, "配置快照序列化失败"};
  }
  std::ofstream stream(path);
  stream << emitter.c_str() << '\n';
  stream.flush();
  if (!stream)
  {
    return {ErrorCode::INVALID_ARGUMENT, "配置快照写入失败: " + path};
  }
  return {};
}
} // namespace

int main(int argc, char **argv)
{
  try
  {
    const auto arguments = parseArguments(argc, argv);
    if (!arguments.ok())
    {
      throw std::runtime_error(arguments.status().message);
    }
    const std::string csvPath = arguments.value().output_prefix + ".csv";
    const std::string manifestPath = arguments.value().output_prefix + ".meta.yaml";
    if (std::filesystem::exists(csvPath) || std::filesystem::exists(manifestPath))
    {
      throw std::runtime_error("输出前缀已被使用，请换新前缀，原结果不会覆盖");
    }
    const auto config = loadConfig(arguments.value().config_path);
    if (!config.ok())
    {
      throw std::runtime_error(config.status().message);
    }
    const auto result = runPrediction(config.value());
    if (!result.ok())
    {
      throw std::runtime_error(result.status().message);
    }
    const Status csvStatus =
        writeCsv(result.value(), config.value().integration.sample_period_s, csvPath);
    if (!csvStatus.ok())
    {
      throw std::runtime_error(csvStatus.message);
    }
    const Status metaStatus = writeManifest(config.value(), result.value(), manifestPath);
    if (!metaStatus.ok())
    {
      throw std::runtime_error(metaStatus.message);
    }
    std::cout << "预测完成: " << result.value().prediction.states.size() << "个状态，"
              << result.value().prediction.model_evaluations << "次连续模型评估\n"
              << "CSV: " << csvPath << "\n配置快照: " << manifestPath << '\n';
    return 0;
  }
  catch (const std::exception &error)
  {
    std::cerr << "预测失败: " << error.what() << '\n';
    return 1;
  }
}
