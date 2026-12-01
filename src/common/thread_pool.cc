/*
 * Copyright 2016 The Cartographer Authors
 * Modified by livo-atlas to use C++ standard-library synchronization,
 * isolate symbols from upstream Cartographer and lower priority best-effort.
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

#include "livo_atlas/common/thread_pool.h"

#ifdef __linux__
#include <unistd.h>
#endif

#include <cerrno>
#include <utility>

#include "livo_atlas/common/logging.h"
#include "livo_atlas/common/task.h"

namespace livo_atlas {

void ThreadPoolInterface::Execute(Task* task) { task->Execute(); }

void ThreadPoolInterface::SetThreadPool(Task* task) {
  task->SetThreadPool(this);
}

ThreadPool::ThreadPool(int num_threads) {
  CHECK_GT(num_threads, 0) << "ThreadPool requires a positive num_threads!";
  std::unique_lock<std::mutex> locker(mutex_);
  try {
    for (int i = 0; i != num_threads; ++i) {
      pool_.emplace_back([this]() { ThreadPool::DoWork(); });
    }
  } catch (...) {
    // Construction must join its partial pool before thread objects unwind.
    running_ = false;
    locker.unlock();
    task_ready_.notify_all();
    for (std::thread& thread : pool_) {
      thread.join();
    }
    throw;
  }
}

ThreadPool::~ThreadPool() {
  {
    std::lock_guard<std::mutex> locker(mutex_);
    CHECK(running_);
    running_ = false;
  }
  task_ready_.notify_all();
  for (std::thread& thread : pool_) {
    thread.join();
  }
}

void ThreadPool::NotifyDependenciesCompleted(Task* task) {
  {
    std::lock_guard<std::mutex> locker(mutex_);
    auto it = tasks_not_ready_.find(task);
    CHECK(it != tasks_not_ready_.end());
    task_queue_.push_back(it->second);
    tasks_not_ready_.erase(it);
  }
  task_ready_.notify_one();
}

std::weak_ptr<Task> ThreadPool::Schedule(std::unique_ptr<Task> task) {
  std::shared_ptr<Task> shared_task;
  {
    std::lock_guard<std::mutex> locker(mutex_);
    auto insert_result =
        tasks_not_ready_.insert(std::make_pair(task.get(), std::move(task)));
    CHECK(insert_result.second) << "Schedule called twice";
    shared_task = insert_result.first->second;
  }
  SetThreadPool(shared_task.get());
  return shared_task;
}

void ThreadPool::DoWork() {
#ifdef __linux__
  // This changes the per-thread nice level of the current thread on Linux. We
  // do this so that the background work done by the thread pool is not taking
  // away CPU resources from more important foreground threads.
  errno = 0;
  if (nice(10) == -1 && errno != 0) {
    PLOG(WARNING) << "Could not lower the thread pool worker priority";
  }
#endif
  for (;;) {
    std::shared_ptr<Task> task;
    {
      std::unique_lock<std::mutex> locker(mutex_);
      task_ready_.wait(locker,
                       [this] { return !task_queue_.empty() || !running_; });
      if (!task_queue_.empty()) {
        task = std::move(task_queue_.front());
        task_queue_.pop_front();
      } else if (!running_) {
        return;
      }
    }
    CHECK(task);
    CHECK_EQ(task->GetState(), Task::DEPENDENCIES_COMPLETED);
    Execute(task.get());
  }
}

}  // namespace livo_atlas
