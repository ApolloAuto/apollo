/******************************************************************************
 * Copyright 2026 The Apollo Authors. All Rights Reserved.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *****************************************************************************/

/**
 * @file
 **/

#include "modules/planning/planning_base/common/util/util.h"

#include <cmath>

#include "gtest/gtest.h"

namespace apollo {
namespace planning {
namespace util {

TEST(ArcBoundReverseKappaTest, LeftReverseKappaNoNaNAndContinuous) {
  const double r = 5.0;
  const double kappa = 0.2;

  // No NaN for heading < -30 deg.
  for (double heading : {-0.55, -0.60, -0.90, -1.10}) {
    const double dx = -r * std::sin(heading) - 0.01;
    double res = 0.0;
    EXPECT_TRUE(left_arc_bound_with_heading_with_reverse_kappa(
        dx, r, heading, kappa, &res));
    EXPECT_TRUE(std::isfinite(res));
    EXPECT_LT(res, 0.0);
  }

  // Initial slope dy/dx = tan(heading) and continuity at x_sw = -r * sin(h).
  const double h = -0.30;
  const double x_sw = -r * std::sin(h);
  double y0 = 0.0;
  double y_eps = 0.0;
  double y_left = 0.0;
  double y_right = 0.0;
  EXPECT_TRUE(left_arc_bound_with_heading_with_reverse_kappa(
      0.0, r, h, kappa, &y0));
  EXPECT_TRUE(left_arc_bound_with_heading_with_reverse_kappa(
      1e-3, r, h, kappa, &y_eps));
  EXPECT_TRUE(left_arc_bound_with_heading_with_reverse_kappa(
      x_sw - 1e-5, r, h, kappa, &y_left));
  EXPECT_TRUE(left_arc_bound_with_heading_with_reverse_kappa(
      x_sw + 1e-5, r, h, kappa, &y_right));

  EXPECT_NEAR(y0, 0.0, 1e-9);
  EXPECT_NEAR((y_eps - y0) / 1e-3, std::tan(h), 1e-3);
  EXPECT_NEAR(y_left, y_right, 1e-6);
  EXPECT_NEAR(y_left, r * (std::cos(h) - 1.0), 1e-6);
}

TEST(ArcBoundReverseKappaTest, RightReverseKappaDomainAndMirrorSymmetry) {
  const double r = 5.0;
  const double h = 0.50;
  const double kappa = 0.2;

  const double max_x = r * (1.0 + std::sin(h));
  for (double dx : {0.5, 2.0, 2.7, 4.0, 5.0, 7.0}) {
    ASSERT_LT(dx, max_x - 1e-5);
    double left_res = 0.0;
    double right_res = 0.0;
    EXPECT_TRUE(left_arc_bound_with_heading_with_reverse_kappa(
        dx, r, -h, kappa, &left_res));
    EXPECT_TRUE(right_arc_bound_with_heading_with_reverse_kappa(
        dx, r, h, -kappa, &right_res));
    EXPECT_TRUE(std::isfinite(left_res));
    EXPECT_TRUE(std::isfinite(right_res));
    EXPECT_NEAR(left_res, -right_res, 1e-9);
  }

  double out_res = 0.0;
  EXPECT_FALSE(right_arc_bound_with_heading_with_reverse_kappa(
      max_x + 0.01, r, h, -kappa, &out_res));
}

}  // namespace util
}  // namespace planning
}  // namespace apollo
