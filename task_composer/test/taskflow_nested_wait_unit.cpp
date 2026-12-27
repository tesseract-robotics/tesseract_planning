#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <gtest/gtest.h>
#include <atomic>
#include <chrono>
#include <functional>
#include <future>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/task_composer/task_composer_context.h>
#include <tesseract/task_composer/task_composer_future.h>
#include <tesseract/task_composer/task_composer_graph.h>
#include <tesseract/task_composer/task_composer_pipeline.h>
#include <tesseract/task_composer/task_composer_task.h>
#include <tesseract/task_composer/taskflow/taskflow_task_composer_executor.h>

namespace tesseract::task_composer
{
namespace
{
// A deadlock guard, never a timing assertion about throughput.
constexpr std::chrono::seconds WAIT_LIMIT{ 10 };

class ActionTask final : public TaskComposerTask
{
public:
  explicit ActionTask(std::function<void()> action)
    : TaskComposerTask("action", TaskComposerNodePorts{}, false), action_(std::move(action))
  {
  }

private:
  std::function<void()> action_;

  TaskComposerNodeInfo runImpl(TaskComposerContext&, OptionalTaskComposerExecutor) const override
  {
    action_();
    TaskComposerNodeInfo info(*this);
    info.status_code = 1;
    info.return_value = 1;
    return info;
  }
};

TaskComposerGraph::UPtr graphWith(TaskComposerNode::UPtr child)
{
  auto graph = std::make_unique<TaskComposerGraph>();
  graph->setTerminals({ graph->addNode(std::move(child)) });
  return graph;
}

TEST(TaskflowNestedWait, SaturatedPipelinesRunEachChildOnce)  // NOLINT
{
  for (const std::size_t workers : { 1U, 2U, 4U, 8U })
  {
    SCOPED_TRACE(workers);
    std::promise<void> saturated;
    std::promise<void> release;
    const auto gate = release.get_future().share();
    std::atomic<std::size_t> arrived{ 0 };
    std::atomic<std::size_t> visited{ 0 };
    TaskComposerPipeline parent;
    const auto start = parent.addNode(std::make_unique<ActionTask>([&] {
      if (++arrived == workers)
        saturated.set_value();
      gate.wait();
    }));

    // The outer pipeline waits for a graph whose own pipeline waits for another graph.
    auto inner = std::make_unique<TaskComposerPipeline>();
    auto leaf = std::make_unique<ActionTask>([&] { ++visited; });
    const auto leaf_id = leaf->getUUID();
    inner->setTerminals({ inner->addNode(graphWith(std::move(leaf))) });
    const auto end = parent.addNode(graphWith(std::move(inner)));
    parent.addEdges(start, { end });
    parent.setTerminals({ end });
    ASSERT_TRUE(parent.isValid().first);

    TaskflowTaskComposerExecutor executor(workers);
    std::vector<TaskComposerFuture::UPtr> runs;
    for (std::size_t i = 0; i < workers; ++i)
      runs.push_back(executor.run(parent, std::make_shared<TaskComposerContext>("parent")));
    const auto status = saturated.get_future().wait_for(WAIT_LIMIT);
    for (const auto& run : runs)
      EXPECT_EQ(run->waitFor(std::chrono::seconds::zero()), std::future_status::timeout);
    release.set_value();
    ASSERT_EQ(status, std::future_status::ready);
    for (const auto& run : runs)
    {
      ASSERT_EQ(run->waitFor(WAIT_LIMIT), std::future_status::ready);
      EXPECT_TRUE(run->context->isSuccessful());
      EXPECT_TRUE(run->context->task_infos->getInfo(leaf_id).has_value());
    }
    EXPECT_EQ(visited.load(), workers);
  }
}

TEST(TaskflowNestedWait, ChildFailureStaysInItsContextAndExecutorCanRunAgain)  // NOLINT
{
  TaskComposerFuture::UPtr saved;
  {
    TaskComposerPipeline parent;
    auto leaf = std::make_unique<ActionTask>([] { throw std::runtime_error("child failed"); });
    const auto leaf_id = leaf->getUUID();
    parent.setTerminals({ parent.addNode(graphWith(std::move(leaf))) });
    TaskComposerPipeline next;
    next.setTerminals({ next.addNode(graphWith(std::make_unique<ActionTask>([] {}))) });
    TaskflowTaskComposerExecutor executor(1);
    auto run = executor.run(parent, std::make_shared<TaskComposerContext>("failure"));
    ASSERT_EQ(run->waitFor(WAIT_LIMIT), std::future_status::ready);
    EXPECT_TRUE(run->context->isAborted());
    EXPECT_EQ(run->context->task_infos->getAbortingNode(), leaf_id);
    const auto info = run->context->task_infos->getInfo(leaf_id);
    if (!info)
      FAIL() << "Missing info for the failing child";
    EXPECT_NE(info->status_message.find("child failed"), std::string::npos);
    saved = executor.run(next, std::make_shared<TaskComposerContext>("retry"))->copy();
    ASSERT_EQ(saved->waitFor(WAIT_LIMIT), std::future_status::ready);
  }
  saved->wait();
  EXPECT_TRUE(saved->context->isSuccessful());
}

TEST(TaskflowIdleWait, ObserveTopologiesDuringCompletion)  // NOLINT
{
  // Under ThreadSanitizer, exercise the gap between setting the promise and
  // retiring the topology. A ready future need not mean an idle executor.
  constexpr std::size_t REPETITIONS{ 100 };
  ActionTask task([] {});
  TaskflowTaskComposerExecutor executor(2);
  for (std::size_t i = 0; i < REPETITIONS; ++i)
  {
    auto run = executor.run(task, std::make_shared<TaskComposerContext>("observe"));
    const long count = executor.getTaskCount();
    EXPECT_TRUE(count == 0 || count == 1);
    run->wait();
    EXPECT_EQ(executor.getTaskCount(), 0);
  }
}

TEST(TaskflowIdleWait, CountIncludesQueuedRunsAndIdleWaitDrainsThem)  // NOLINT
{
  constexpr std::size_t WORKERS{ 2 };
  constexpr std::size_t RUNS{ WORKERS + 1 };
  std::promise<void> release;
  const auto gate = release.get_future().share();
  std::atomic<std::size_t> completed{ 0 };
  ActionTask task([&] {
    gate.wait();
    ++completed;
  });
  TaskflowTaskComposerExecutor executor(WORKERS);
  std::vector<TaskComposerFuture::UPtr> runs;
  for (std::size_t i = 0; i < RUNS; ++i)
    runs.push_back(executor.run(task, std::make_shared<TaskComposerContext>("drain")));
  EXPECT_EQ(executor.getTaskCount(), static_cast<long>(RUNS));
  release.set_value();
  executor.waitForIdle();
  EXPECT_EQ(completed.load(), RUNS);
  EXPECT_EQ(executor.getTaskCount(), 0);
  for (const auto& run : runs)
    EXPECT_TRUE(run->ready());
}

TEST(TaskflowIdleWait, WorkerCannotWaitForItsOwnPoolToBecomeIdle)  // NOLINT
{
  TaskflowTaskComposerExecutor executor(1);
  TaskflowTaskComposerExecutor other(1);
  EXPECT_FALSE(executor.isWorkerThread());
  ActionTask task([&] {
    EXPECT_TRUE(executor.isWorkerThread());
    EXPECT_FALSE(other.isWorkerThread());
    executor.waitForIdle();
  });
  auto run = executor.run(task, std::make_shared<TaskComposerContext>("worker"));
  ASSERT_EQ(run->waitFor(WAIT_LIMIT), std::future_status::ready);
  ASSERT_TRUE(run->context->isAborted());
  const auto info = run->context->task_infos->getInfo(task.getUUID());
  if (!info)
    FAIL() << "Missing info for the rejected wait";
  EXPECT_NE(info->status_message.find("waitForIdle"), std::string::npos);
  executor.waitForIdle();
}
}  // namespace
}  // namespace tesseract::task_composer
