/*
 * Copyright 2018 The Cartographer Authors
 * Modified by livo-atlas to use C++ standard-library synchronization and
 * isolate symbols from upstream Cartographer and cancel unsubmitted
 * dependencies.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "livo_atlas/common/task.h"

#include "livo_atlas/common/logging.h"
#include "livo_atlas/common/thread_pool.h"

namespace livo_atlas {

Task::~Task() {
  for (const auto& dependency : dependencies_)
    dependency->RemoveDependentTask(this);
  // TODO(gaschler): Relax some checks after testing.
  if (state_ != NEW && state_ != COMPLETED) {
    LOG(WARNING) << "Delete Task between dispatch and completion.";
  }
}

Task::State Task::GetState() {
  std::lock_guard<std::mutex> locker(mutex_);
  return state_;
}

void Task::SetWorkItem(const WorkItem& work_item) {
  std::lock_guard<std::mutex> locker(mutex_);
  CHECK_EQ(state_, NEW);
  work_item_ = work_item;
}

void Task::AddDependency(std::weak_ptr<Task> dependency) {
  std::shared_ptr<Task> shared_dependency;
  {
    std::lock_guard<std::mutex> locker(mutex_);
    CHECK_EQ(state_, NEW);
    if ((shared_dependency = dependency.lock())) {
      dependencies_.push_back(shared_dependency);
      ++uncompleted_dependencies_;
    }
  }
  if (shared_dependency) {
    shared_dependency->AddDependentTask(this);
  }
}

void Task::SetThreadPool(ThreadPoolInterface* thread_pool) {
  std::vector<std::shared_ptr<Task>> dependencies;
  {
    std::lock_guard<std::mutex> locker(mutex_);
    CHECK_EQ(state_, NEW);
    state_ = DISPATCHED;
    thread_pool_to_notify_ = thread_pool;
    // The pool now owns this task through completion. Predecessors may keep
    // their raw dependent pointers; release our temporary registration owners.
    dependencies.swap(dependencies_);
    if (uncompleted_dependencies_ == 0) {
      state_ = DEPENDENCIES_COMPLETED;
      CHECK(thread_pool_to_notify_);
      thread_pool_to_notify_->NotifyDependenciesCompleted(this);
    }
  }
}

void Task::AddDependentTask(Task* dependent_task) {
  std::lock_guard<std::mutex> locker(mutex_);
  if (state_ == COMPLETED) {
    dependent_task->OnDependencyCompleted();
    return;
  }
  bool inserted = dependent_tasks_.insert(dependent_task).second;
  CHECK(inserted) << "Given dependency is already a dependency.";
}

void Task::RemoveDependentTask(Task* dependent_task) {
  std::lock_guard<std::mutex> locker(mutex_);
  dependent_tasks_.erase(dependent_task);
}

void Task::OnDependencyCompleted() {
  std::lock_guard<std::mutex> locker(mutex_);
  CHECK(state_ == NEW || state_ == DISPATCHED);
  --uncompleted_dependencies_;
  if (uncompleted_dependencies_ == 0 && state_ == DISPATCHED) {
    state_ = DEPENDENCIES_COMPLETED;
    CHECK(thread_pool_to_notify_);
    thread_pool_to_notify_->NotifyDependenciesCompleted(this);
  }
}

void Task::Execute() {
  {
    std::lock_guard<std::mutex> locker(mutex_);
    CHECK_EQ(state_, DEPENDENCIES_COMPLETED);
    state_ = RUNNING;
  }

  // Execute the work item.
  if (work_item_) {
    work_item_();
  }

  std::lock_guard<std::mutex> locker(mutex_);
  state_ = COMPLETED;
  for (Task* dependent_task : dependent_tasks_) {
    dependent_task->OnDependencyCompleted();
  }
}

}  // namespace livo_atlas
