// SPDX-License-Identifier: GPL-3.0-or-later
// Filter: minimal replacement for OnAir's dect2/common/ring.h. Only the sample type is needed by the extracted filters.
#pragma once
#include <complex>

namespace dect2 {
using cf32 = std::complex<float>;
}  // namespace dect2
