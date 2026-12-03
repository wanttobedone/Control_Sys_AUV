#include "rov_control_ros/nmpc_worker.h"
#include <stdexcept>

namespace rov_control_ros
{
using namespace rov_control_core;
SolverOperations NmpcWorker::operationsFor(NonlinearMpc controller)
{
  // 三个函数共同拥有同一对象；仅run线程调用，shared_ptr不意味着并行访问。
  const auto owned = std::make_shared<NonlinearMpc>(std::move(controller));
  return {[owned](const CycleInput &cycle) { return owned->compute(cycle); },
          [owned](std::uint64_t task, const ControlInput &u, const std::string &source)
          { return owned->reset(task, u, source); },
          [owned](std::uint64_t task, std::uint64_t cycle, const ControlInput &u,
                  const std::string &source)
          { return owned->commitApplied(task, cycle, u, source); }};
}
NmpcWorker::NmpcWorker(SolverOperations operations) : operations_(std::move(operations))
{
  if (!operations_.compute || !operations_.reset || !operations_.commit)
    throw std::invalid_argument("NMPC工作线程缺少求解/复位/执行提交接口");
  thread_ = std::thread(&NmpcWorker::run, this);
}
NmpcWorker::~NmpcWorker()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    quitting_ = true;
    job_.reset();
    result_.reset();
  }
  condition_.notify_one();
  if (thread_.joinable())
    thread_.join(); // 不在锁内join；节点先完成归零再析构。
}
bool NmpcWorker::submit(NmpcJob job)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (quitting_ || solving_ || job_ || result_ || job.cycle.task != generation_)
    return false;
  job_ = std::move(job);
  condition_.notify_one();
  return true;
}
std::optional<NmpcReply> NmpcWorker::takeResult()
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto result = std::move(result_);
  result_.reset();
  return result;
}
bool NmpcWorker::acknowledge(PublishReceipt receipt)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (quitting_ || receipt_ || receipt.task != generation_)
    return false;
  receipt_ = std::move(receipt);
  condition_.notify_one();
  return true;
}
void NmpcWorker::reset(std::uint64_t task, const ControlInput &initial, const std::string &source)
{
  std::lock_guard<std::mutex> lock(mutex_);
  generation_ = task;
  job_.reset();
  result_.reset();
  receipt_.reset();
  reset_ = PublishReceipt{task, 0, 0, initial, source};
  condition_.notify_one();
}
bool NmpcWorker::idle() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return !busy_ && !job_ && !result_ && !receipt_ && !reset_;
}
void NmpcWorker::run()
{
  Status history_status;
  while (true)
  {
    std::optional<PublishReceipt> reset, receipt;
    std::optional<NmpcJob> job;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      condition_.wait(lock, [&] { return quitting_ || reset_ || receipt_ || job_; });
      if (quitting_)
        return;
      reset.swap(reset_);
      receipt.swap(receipt_);
      job.swap(job_);
      busy_ = true;
      solving_ = job.has_value();
    }
    std::optional<NmpcReply> reply;
    try
    {
      if (reset)
        history_status = operations_.reset(reset->task, reset->input, reset->source);
      if (receipt && history_status.ok())
        history_status =
            operations_.commit(receipt->task, receipt->cycle, receipt->input, receipt->source);
      if (job)
      {
        if (job->shadow)
          history_status = operations_.reset(job->cycle.task, {}, "只算模式：零输入假设，未执行");
        CycleResult result;
        if (history_status.ok())
          result = operations_.compute(job->cycle);
        else
          result.status = history_status;
        reply = NmpcReply{std::move(*job), std::move(result), CycleClock::now()};
      }
    }
    catch (const std::exception &e)
    {
      history_status = {ErrorCode::INVALID_ARGUMENT, std::string("后台异常: ") + e.what()};
      if (job)
      {
        CycleResult result;
        result.status = history_status;
        reply = NmpcReply{std::move(*job), std::move(result), CycleClock::now()};
      }
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!quitting_ && reply && reply->job.cycle.task == generation_)
        result_ = std::move(reply);
      busy_ = false;
      solving_ = false;
    }
  }
}
} // namespace rov_control_ros
