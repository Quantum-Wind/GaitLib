// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <chrono>
#include <functional>
#include <thread>

namespace gaitlib::phoenix6::test {

/**
 * Phoenix simulation publishes device signals asynchronously, so a value set
 * on a sim state shows up a few signal periods later. Polls `condition`
 * (which should refresh the IO) until it holds or `timeout` passes.
 */
inline bool WaitFor(
    const std::function<bool()>& condition,
    std::chrono::milliseconds timeout = std::chrono::milliseconds{2000}) {
  auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    if (condition()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds{10});
  }
  return condition();
}

}  // namespace gaitlib::phoenix6::test
