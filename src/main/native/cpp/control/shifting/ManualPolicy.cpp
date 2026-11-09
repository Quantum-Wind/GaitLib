// Copyright (c) 2026 Quantum Wind
// SPDX-License-Identifier: BSD-3-Clause

#include "gaitlib/control/shifting/ManualPolicy.h"

namespace gaitlib {

double ManualPolicy::Calculate(const ShiftContext&) { return m_ratio; }

}  // namespace gaitlib
