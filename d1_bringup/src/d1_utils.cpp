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

#include "d1_utils/d1_utils.hpp"

namespace d1_utils
{

Quaternion rollToQuaternion(double roll_rad)
{
  Quaternion q;
  q.w = std::cos(roll_rad / 2.0);
  q.x = std::sin(roll_rad / 2.0);
  q.y = 0.0;
  q.z = 0.0;
  return q;
}

Quaternion pitchToQuaternion(double pitch_rad)
{
  Quaternion q;
  q.w = std::cos(pitch_rad / 2.0);
  q.x = 0.0;
  q.y = std::sin(pitch_rad / 2.0);
  q.z = 0.0;
  return q;
}

Quaternion yawToQuaternion(double yaw_rad)
{
  Quaternion q;
  q.w = std::cos(yaw_rad / 2.0);
  q.x = 0.0;
  q.y = 0.0;
  q.z = std::sin(yaw_rad / 2.0);
  return q;
}

Quaternion multiplyQuaternions(const Quaternion & q1, const Quaternion & q2)
{
  Quaternion q;
  q.w = q1.w * q2.w - q1.x * q2.x - q1.y * q2.y - q1.z * q2.z;
  q.x = q1.w * q2.x + q1.x * q2.w + q1.y * q2.z - q1.z * q2.y;
  q.y = q1.w * q2.y - q1.x * q2.z + q1.y * q2.w + q1.z * q2.x;
  q.z = q1.w * q2.z + q1.x * q2.y - q1.y * q2.x + q1.z * q2.w;
  return q;
}

}  // namespace d1_utils
