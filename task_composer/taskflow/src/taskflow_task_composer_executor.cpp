/**
 * @file taskflow_task_composer_executor.hcpp
 * @brief The tasflow executor implementation
 *
 * @author Levi Armstrong
 * @date July 29. 2022
 *
 * @copyright Copyright (c) 2022, Levi Armstrong
 *
 * @par License
 * Software License Agreement (Apache License)
 * @par
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 * http://www.apache.org/licenses/LICENSE-2.0
 * @par
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include <tesseract/common/macros.h>
TESSERACT_COMMON_IGNORE_WARNINGS_PUSH
#include <tesseract/common/utils.h>
#include <tesseract/common/stopwatch.h>
#include <taskflow/taskflow.hpp>
#include <stdexcept>
#include <yaml-cpp/yaml.h>
#include <boost/uuid/uuid.hpp>
#include <boost/uuid/uuid_generators.hpp>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/task_composer/taskflow/taskflow_task_composer_executor.h>
#include <tesseract/task_composer/taskflow/taskflow_task_composer_future.h>
#include <tesseract/task_composer/task_composer_context.h>
#include <tesseract/task_composer/task_composer_node.h>
#include <tesseract/task_composer/task_composer_task.h>
#include <tesseract/task_composer/task_composer_pipeline.h>
#include <tesseract/common/property_tree.h>
#include <tesseract/task_composer/task_composer_graph.h>
#include <tesseract/task_composer/task_composer_node_info.h>

namespace tesseract::task_composer
{
tf::Task convertToTaskflow(const TaskComposerGraph& task_graph,
                           TaskComposerContext& task_context,
                           TaskComposerExecutor& task_executor,
                           tf::Taskflow* taskflow,
                           tf::Subflow* parent_sbf)
{
  auto fn = [&task_graph, &task_context, &task_executor](tf::Subflow& graph_scope) {
    struct GraphState
    {
      explicit GraphState(const TaskComposerGraph& graph) : info(graph) {}

      tesseract::common::Stopwatch stopwatch;
      TaskComposerNodeInfo info;
      TaskComposerDataStorage::Ptr parent_data_storage;
      TaskComposerDataStorage::Ptr local_data_storage;
      bool finalize{ false };
      bool copy_outputs{ false };
    };

    auto state = std::make_shared<GraphState>(task_graph);
    auto graph_task =
        graph_scope
            .emplace([state, &task_graph, &task_context, &task_executor](tf::Subflow& subflow) {
              state->stopwatch.start();
              state->info.color = "green";
              state->info.input_port_mappings = task_graph.getInputPortMappings();
              state->info.output_port_mappings = task_graph.getOutputPortMappings();
              state->info.start_time = std::chrono::system_clock::now();

              if (task_context.isAborted())
              {
                state->info.return_value = 0;
                state->info.color = "grey";
                state->info.status_code = 0;
                state->info.status_message = "Aborted";
                state->info.aborted = true;
                state->stopwatch.stop();
                state->info.elapsed_time = state->stopwatch.elapsedSeconds();
                task_context.task_infos->addInfo(state->info);
                return;
              }

              state->finalize = true;
              try
              {
                // Create local data storage for graph
                state->parent_data_storage = task_graph.getDataStorage(task_context);

                // Create a new data storage and copy the input data relevant to this graph.
                // Store the new data storage for access by child nodes of this graph.
                state->local_data_storage = std::make_shared<TaskComposerDataStorage>(task_graph.getUUIDString());
                state->local_data_storage->copyAsInputData(*state->parent_data_storage,
                                                           task_graph.getInputPortMappings(),
                                                           task_graph.getOverrideInputPortMappings());
                task_context.data_storage->setData(task_graph.getUUIDString(), state->local_data_storage);

                // Generate process tasks for each node
                std::map<boost::uuids::uuid, tf::Task> tasks;
                const auto& nodes = task_graph.getNodes();
                for (const auto& pair : nodes)
                {
                  auto edges = pair.second->getOutboundEdges();
                  if (pair.second->getType() == TaskComposerNodeType::TASK)
                  {
                    auto task = std::static_pointer_cast<const TaskComposerTask>(pair.second);
                    if (edges.size() > 1 && task->isConditional())
                      tasks[pair.first] = subflow
                                              .emplace([task, &task_context, &task_executor] {
                                                return task->run(task_context, task_executor);
                                              })
                                              .name(pair.second->getName());
                    else
                      tasks[pair.first] = subflow
                                              .emplace([task, &task_context, &task_executor] {
                                                task->run(task_context, task_executor);
                                              })
                                              .name(pair.second->getName());
                  }
                  else if (pair.second->getType() == TaskComposerNodeType::PIPELINE)
                  {
                    auto pipeline = std::static_pointer_cast<const TaskComposerPipeline>(pair.second);
                    if (edges.size() > 1 && pipeline->isConditional())
                      tasks[pair.first] = subflow
                                              .emplace([pipeline, &task_context, &task_executor] {
                                                return pipeline->run(task_context, task_executor);
                                              })
                                              .name(pair.second->getName());
                    else
                      tasks[pair.first] = subflow
                                              .emplace([pipeline, &task_context, &task_executor] {
                                                pipeline->run(task_context, task_executor);
                                              })
                                              .name(pair.second->getName());
                  }
                  else if (pair.second->getType() == TaskComposerNodeType::GRAPH)
                  {
                    const auto& graph = static_cast<const TaskComposerGraph&>(*pair.second);
                    tasks[pair.first] = convertToTaskflow(graph, task_context, task_executor, nullptr, &subflow);
                  }
                  else
                    throw std::runtime_error("convertToTaskflow, unsupported node type!");
                }

                for (const auto& pair : nodes)
                {
                  // Ensure the current task precedes the tasks that it is connected to
                  auto edges = pair.second->getOutboundEdges();
                  for (const auto& e : edges)
                    tasks[pair.first].precede(tasks[e]);
                }
                state->copy_outputs = true;
              }
              catch (const std::exception& e)
              {
                state->info.color = "red";
                state->info.status_code = -1;
                state->info.status_message = "Exception thrown: " + std::string(e.what());
                state->info.return_value = 0;
                state->info.status_message += " (Abort Triggered)";
                task_context.abort(task_graph.getUUID());
              }
            })
            .name(task_graph.getName() + " [graph]");

    auto finalize_task =
        graph_scope
            .emplace([state, &task_graph, &task_context] {
              if (!state->finalize)
                return;

              try
              {
                if (state->copy_outputs)
                  state->parent_data_storage->copyAsOutputData(*state->local_data_storage,
                                                               task_graph.getOutputPortMappings(),
                                                               task_graph.getOverrideOutputPortMappings());
              }
              catch (const std::exception& e)
              {
                state->info.color = "red";
                state->info.status_code = -1;
                state->info.status_message = "Exception thrown: " + std::string(e.what());
                state->info.return_value = 0;
                state->info.status_message += " (Abort Triggered)";
                task_context.abort(task_graph.getUUID());
              }

              state->stopwatch.stop();
              state->info.elapsed_time = state->stopwatch.elapsedSeconds();
              task_context.task_infos->addInfo(state->info);
            })
            .name(task_graph.getName() + " [finalize]");
    graph_task.precede(finalize_task);
  };

  if (parent_sbf != nullptr)
    return parent_sbf->emplace(fn).name(task_graph.getName());

  return taskflow->emplace(fn).name(task_graph.getName());
}

void convertToTaskflow(const TaskComposerPipeline& task_pipeline,
                       TaskComposerContext& task_context,
                       TaskComposerExecutor& task_executor,
                       tf::Taskflow* taskflow)
{
  taskflow
      ->emplace(
          [&task_pipeline, &task_context, &task_executor] { return task_pipeline.run(task_context, task_executor); })
      .name(task_pipeline.getName());
}

void convertToTaskflow(const TaskComposerTask& task,
                       TaskComposerContext& task_context,
                       TaskComposerExecutor& task_executor,
                       tf::Taskflow* taskflow)
{
  taskflow->emplace([&task, &task_context, &task_executor] { return task.run(task_context, task_executor); })
      .name(task.getName());
}

TaskflowTaskComposerExecutor::TaskflowTaskComposerExecutor(size_t num_threads)
  : TaskComposerExecutor("TaskflowExecutor")
  , num_threads_(num_threads)
  , executor_(std::make_shared<tf::Executor>(num_threads_))
{
}
TaskflowTaskComposerExecutor::TaskflowTaskComposerExecutor(std::string name, size_t num_threads)
  : TaskComposerExecutor(std::move(name))
  , num_threads_(num_threads)
  , executor_(std::make_shared<tf::Executor>(num_threads_))
{
}

TaskflowTaskComposerExecutor::TaskflowTaskComposerExecutor(std::string name, const YAML::Node& config)
  : TaskComposerExecutor(std::move(name)), num_threads_(std::thread::hardware_concurrency())
{
  try
  {
    if (YAML::Node n = config["threads"])
    {
      auto t = n.as<int>();
      if (t > 0)
        num_threads_ = static_cast<std::size_t>(t);
      else
        throw std::runtime_error("TaskflowTaskComposerExecutor: entry 'threads' must be greater than zero");
    }

    executor_ = std::make_shared<tf::Executor>(num_threads_);
  }
  catch (const std::exception& e)
  {
    throw std::runtime_error("TaskflowTaskComposerExecutor: Failed to parse yaml config data! Details: " +
                             std::string(e.what()));
  }
}

TaskflowTaskComposerExecutor::~TaskflowTaskComposerExecutor()
{
  // Drain while nested waits can still identify this pool and completion callbacks
  // can still remove their entries from futures_.
  executor_->wait_for_all();
}

void TaskflowTaskComposerExecutor::removeFuture(const boost::uuids::uuid& uuid)
{
  std::unique_lock<std::mutex> lock(futures_mutex_);
  futures_.erase(uuid);
}

std::unique_ptr<TaskComposerFuture> TaskflowTaskComposerExecutor::runImpl(const TaskComposerNode& node,
                                                                          std::shared_ptr<TaskComposerContext> context)
{
  auto taskflow = std::make_unique<tf::Taskflow>(node.getName());
  if (node.getType() == TaskComposerNodeType::TASK)
    convertToTaskflow(static_cast<const TaskComposerTask&>(node), *context, *this, taskflow.get());
  else if (node.getType() == TaskComposerNodeType::PIPELINE)
    convertToTaskflow(static_cast<const TaskComposerPipeline&>(node), *context, *this, taskflow.get());
  else if (node.getType() == TaskComposerNodeType::GRAPH)
    convertToTaskflow(static_cast<const TaskComposerGraph&>(node), *context, *this, taskflow.get(), nullptr);
  else
    throw std::runtime_error("TaskComposerExecutor, unsupported node type!");

  // Inorder to better support dynamic tasking within pipelines we store all futures internally
  // and cleanup when finished because the data cannot go out of scope.
  std::unique_lock<std::mutex> lock(futures_mutex_);
  boost::uuids::uuid uuid = boost::uuids::random_generator()();
  std::shared_future<void> f = executor_->run(*taskflow, [this, uuid]() { removeFuture(uuid); });
  auto future = std::make_unique<TaskflowTaskComposerFuture>(f, std::move(taskflow), std::move(context));
  future->executor_ = executor_;
  futures_[uuid] = future->copy();
  return future;
}

long TaskflowTaskComposerExecutor::getWorkerCount() const { return static_cast<long>(executor_->num_workers()); }

long TaskflowTaskComposerExecutor::getTaskCount() const
{
  // In Taskflow 3.11 under C++17, num_topologies() reads a non-atomic counter
  // without the lock used by its writers. We already track each submission.
  const std::lock_guard<std::mutex> lock(futures_mutex_);
  return static_cast<long>(futures_.size());
}

bool TaskflowTaskComposerExecutor::isWorkerThread() const { return executor_->this_worker_id() >= 0; }

void TaskflowTaskComposerExecutor::waitForIdle() const
{
  if (isWorkerThread())
    throw std::logic_error("TaskflowTaskComposerExecutor::waitForIdle cannot wait for the calling worker");

  // Completion callbacks need futures_mutex_. Never hold it while waiting.
  executor_->wait_for_all();
}

tesseract::common::PropertyTree TaskflowTaskComposerExecutor::schema()
{
  using namespace tesseract::common;
  // clang-format off
  return PropertyTreeBuilder()
      .attribute(property_attribute::TYPE, property_type::CONTAINER)
      .int32("threads").minimum(1).done()
      .build();
  // clang-format on
}

}  // namespace tesseract::task_composer
