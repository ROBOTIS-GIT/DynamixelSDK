/*******************************************************************************
* Copyright 2026 ROBOTIS CO., LTD.
*
* Licensed under the Apache License, Version 2.0 (the "License");
* you may not use this file except in compliance with the License.
* You may obtain a copy of the License at
*
*     http://www.apache.org/licenses/LICENSE-2.0
*
* Unless required by applicable law or agreed to in writing, software
* distributed under the License is distributed on an "AS IS" BASIS,
* WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
* See the License for the specific language governing permissions and
* limitations under the License.
*******************************************************************************/

#ifndef DYNAMIXEL_SDK_OPTIMIZED_SYNC_LIMITS_H
#define DYNAMIXEL_SDK_OPTIMIZED_SYNC_LIMITS_H

#include <stdint.h>
#include <stddef.h>
#include <vector>

namespace dynamixel {
namespace optimized_sync {
constexpr unsigned packet_capacity = 1024;

// A combined status has an eight-byte prefix and error, ID and CRC per slot.
inline bool replyFits(uint16_t count, uint16_t width)
{
  return count > 0 && count <= (packet_capacity - 8u) / (4u + static_cast<uint32_t>(width));
}

inline bool matchesSlots(const uint8_t *packet, const std::vector<uint8_t> &ids, uint16_t width)
{
  const size_t stride = 4u + width;
  const unsigned length = packet[5] | (static_cast<unsigned>(packet[6]) << 8);
  if (length != 1 + ids.size() * stride)
    return false;
  const uint8_t *slot = packet + 8;
  for (uint8_t id : ids) {
    if (slot[1] != id)
      return false;
    slot += stride;
  }
  return true;
}

// The option byte is part of the parameters. Reserve room for byte stuffing.
inline bool requestFits(uint32_t parameters)
{
  return parameters <= packet_capacity && 10u + parameters + parameters / 3u <= packet_capacity;
}
}
}
#endif
