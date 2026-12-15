// Copyright (c) 2023 Direct Drive Technology Co., Ltd. All rights reserved.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef D1_UTILS__D1_UTILS_HPP_
#define D1_UTILS__D1_UTILS_HPP_

#include <cmath>

namespace d1_utils
{

struct Quaternion
{
  double w, x, y, z;
};

constexpr double DEG_TO_RAD = 3.14159265358979323846 / 180.0;

/// \brief Convert angle in degrees to radians.
constexpr double degToRad(double deg) { return deg * DEG_TO_RAD; }

/// \brief Convert roll angle (radians) to quaternion.
Quaternion rollToQuaternion(double roll_rad);

/// \brief Convert pitch angle (radians) to quaternion.
Quaternion pitchToQuaternion(double pitch_rad);

/// \brief Convert yaw angle (radians) to quaternion.
Quaternion yawToQuaternion(double yaw_rad);

/// \brief Multiply two quaternions (q1 * q2).
Quaternion multiplyQuaternions(const Quaternion & q1, const Quaternion & q2);

}  // namespace d1_utils

#endif  // D1_UTILS__D1_UTILS_HPP_
