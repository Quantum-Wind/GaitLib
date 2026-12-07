// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <chrono>
#include <filesystem>
#include <functional>
#include <string>
#include <string_view>
#include <thread>

namespace bench::test {

/**
 * The robot program and Phoenix's simulation run on wall-clock time, so how
 * long anything takes depends on the machine and on what else it is doing (a
 * cold first start, a parallel build). Polls `condition` until it holds or
 * `timeout` passes, instead of sleeping a fixed time and hoping.
 */
inline bool WaitFor(const std::function<bool()>& condition,
                    std::chrono::milliseconds timeout) {
  auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    if (condition()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds{20});
  }
  return condition();
}

/**
 * A path under the system temp directory that no other run uses, so a file
 * left by an aborted run (or by another user on a shared machine) can't get in
 * the way.
 */
inline std::filesystem::path UniqueTempPath(std::string_view name) {
  auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
  return std::filesystem::temp_directory_path() /
         (std::string{name} + "-" + std::to_string(stamp));
}

}  // namespace bench::test
