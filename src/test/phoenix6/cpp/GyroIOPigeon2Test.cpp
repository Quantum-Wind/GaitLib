// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include <cmath>

#include <gtest/gtest.h>

#include "PhoenixTestUtil.h"
#include "gaitlib/phoenix6/GyroIOPigeon2.h"

using namespace gaitlib;
using namespace gaitlib::phoenix6;

TEST(GyroIOPigeon2Test, ReadsYaw) {
  GyroIOPigeon2 io{30};
  io.GetPigeon().GetSimState().SetSupplyVoltage(12_V);
  io.GetPigeon().GetSimState().SetRawYaw(45_deg);

  GyroIOInputs inputs;
  ASSERT_TRUE(test::WaitFor([&] {
    io.UpdateInputs(inputs);
    return inputs.connected &&
           std::abs(inputs.yaw.Degrees().value() - 45.0) < 1e-3;
  }));
  EXPECT_NEAR(inputs.yawVelocity.value(), 0.0, 1e-6);
}
