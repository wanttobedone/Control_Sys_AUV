/**
 * 一个求解器、一个工作线程、固定容量信箱。ROS线程只复制快照和取结果，不调用compute。
 * reset立即使旧代号失效；正在执行的IPOPT可继续返回，但旧结果不进入结果信箱。
 * 只有acknowledge携带的发布估计才能commitApplied。等待和求解均不持信箱锁。
 */
#pragma once
#include "rov_control_core/nmpc/nonlinear_mpc.h"
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>

namespace rov_control_ros
{
struct NmpcJob
{
  rov_control_core::CycleInput cycle;
  rov_control_core::AuvCtrlStateVector feedback;
  std::int64_t state_stamp_ns = 0, apply_stamp_ns = 0;
  rov_control_core::CycleClock::time_point submitted;
  bool shadow = false; // 只算模式每份任务从明确零输入冷启动，不提交执行历史。
};
struct NmpcReply
{
  NmpcJob job;
  rov_control_core::CycleResult result;
  rov_control_core::CycleClock::time_point finished;
};
struct PublishReceipt
{
  std::uint64_t task = 0, cycle = 0;
  std::int64_t stamp_ns = 0;
  rov_control_core::ControlInput input;
  std::string source;
};
// 测试可在C++构造时注入确定性延迟/失败；没有ROS参数可以替换真实求解器。
struct SolverOperations
{
  std::function<rov_control_core::CycleResult(const rov_control_core::CycleInput &)> compute;
  std::function<rov_control_core::Status(std::uint64_t, const rov_control_core::ControlInput &,
                                         const std::string &)>
      reset;
  std::function<rov_control_core::Status(
      std::uint64_t, std::uint64_t, const rov_control_core::ControlInput &, const std::string &)>
      commit;
};

class NmpcWorker
{
public:
  static SolverOperations operationsFor(rov_control_core::NonlinearMpc controller);
  explicit NmpcWorker(SolverOperations operations);
  ~NmpcWorker();
  NmpcWorker(const NmpcWorker &) = delete;
  NmpcWorker &operator=(const NmpcWorker &) = delete;
  bool submit(NmpcJob job);
  std::optional<NmpcReply> takeResult();
  bool acknowledge(PublishReceipt receipt);
  void reset(std::uint64_t task, const rov_control_core::ControlInput &initial,
             const std::string &source);
  bool idle() const;

private:
  void run();
  SolverOperations operations_;
  mutable std::mutex mutex_;
  std::condition_variable condition_;
  bool quitting_ = false, busy_ = false, solving_ = false;
  std::uint64_t generation_ = 0;
  std::optional<PublishReceipt> reset_, receipt_;
  std::optional<NmpcJob> job_;
  std::optional<NmpcReply> result_;
  std::thread thread_;
};
} // namespace rov_control_ros
