/*
 *   Copyright (c) 2026 VEXU GHOST
 *   All rights reserved.

 *   Permission is hereby granted, free of charge, to any person obtaining a copy
 *   of this software and associated documentation files (the "Software"), to deal
 *   in the Software without restriction, including without limitation the rights
 *   to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 *   copies of the Software, and to permit persons to whom the Software is
 *   furnished to do so, subject to the following conditions:

 *   The above copyright notice and this permission notice shall be included in all
 *   copies or substantial portions of the Software.

 *   THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 *   IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 *   FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *   AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 *   LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 *   OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 *   SOFTWARE.
 */

// CI smoke test: proves the workspace builds, links and runs a gtest binary.
// Deeper unit tests live in the other test_*.cpp files.

#include <cmath>

#include "ghost_util/angle_util.hpp"
#include "gtest/gtest.h"

using namespace ghost_util;

TEST(TestSmoke, AngleUtilLinksAndRuns) {
  EXPECT_DOUBLE_EQ(WrapAngle360(370.0), 10.0);
  EXPECT_DOUBLE_EQ(WrapAngle180(190.0), -170.0);
  EXPECT_NEAR(WrapAnglePI(3.0 * M_PI), M_PI, 1e-9);
}
