/**
 * @file taskflow_task_composer_future.cpp
 * @brief A taskflow task composer future implementation
 *
 * @author Levi Armstrong
 * @date August 18, 2020
 *
 * @copyright Copyright (c) 2020, Southwest Research Institute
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
#include <taskflow/taskflow.hpp>
TESSERACT_COMMON_IGNORE_WARNINGS_POP

#include <tesseract/task_composer/taskflow/taskflow_task_composer_future.h>
#include <tesseract/task_composer/task_composer_context.h>

namespace tesseract::task_composer
{
TaskflowTaskComposerFuture::TaskflowTaskComposerFuture(std::shared_future<void> future,
                                                       std::unique_ptr<tf::Taskflow> taskflow,
                                                       std::shared_ptr<TaskComposerContext> context)
  : TaskComposerFuture(std::move(context)), future_(std::move(future)), taskflow_(std::move(taskflow))
{
}

TaskflowTaskComposerFuture::~TaskflowTaskComposerFuture() = default;

void TaskflowTaskComposerFuture::clear()
{
  executor_.reset();
  future_ = std::shared_future<void>();
  taskflow_ = nullptr;
  context = nullptr;
}

bool TaskflowTaskComposerFuture::valid() const { return future_.valid(); }

bool TaskflowTaskComposerFuture::ready() const
{
  return (future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready);
}

void TaskflowTaskComposerFuture::wait() const
{
  // A pipeline may occupy the last worker that can execute its child graph.
  // Help the submitting pool until the existing run completes. Resubmission
  // would execute the child twice. External and foreign workers simply wait.
  if (auto executor = executor_.lock(); executor && executor->this_worker_id() >= 0)
  {
    // Taskflow 3.6 renamed loop_until to corun_until. Jammy ships 3.5.
#if TF_MAJOR_VERSION == 3 && TF_MINOR_VERSION < 6
    executor->loop_until([this] { return ready(); });
#else
    executor->corun_until([this] { return ready(); });
#endif
  }
  else
    future_.wait();
}

std::future_status TaskflowTaskComposerFuture::waitFor(const std::chrono::duration<double>& duration) const
{
  return future_.wait_for(duration);
}

std::future_status
TaskflowTaskComposerFuture::waitUntil(const std::chrono::time_point<std::chrono::high_resolution_clock>& abs) const
{
  return future_.wait_until(abs);
}

TaskComposerFuture::UPtr TaskflowTaskComposerFuture::copy() const
{
  return std::make_unique<TaskflowTaskComposerFuture>(*this);
}

void TaskflowTaskComposerFuture::dump(std::ostream& os) const { taskflow_->dump(os); }
}  // namespace tesseract::task_composer
