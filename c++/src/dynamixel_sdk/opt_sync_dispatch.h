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

#ifndef DYNAMIXEL_SDK_OPT_SYNC_DISPATCH_H
#define DYNAMIXEL_SDK_OPT_SYNC_DISPATCH_H

#include <tuple>
#include "../../include/dynamixel_sdk/packet_handler.h"

namespace dynamixel {
namespace optimized_sync {

// The group holds the port through the ACK. Allow a virtual handler to
// forward the same request to Protocol 2 once, before I/O can reenter it.
class GroupTx
{
  using Key = std::tuple<uint8_t, uint16_t, uint16_t, uint8_t *, uint16_t, uint32_t>;

  static Key key(uint8_t option, uint16_t address, uint16_t length, uint8_t *ids, uint16_t count)
  {
    return Key(option, address, length, ids, count, 0);
  }

  static Key key(uint16_t length, uint16_t count)
  {
    return Key(OPTIMIZED_SYNC_READ, 0, length, nullptr, count, 0);
  }

  static Key key(uint8_t *data, uint16_t length)
  {
    return Key(OPTIMIZED_SYNC_WRITE, 0, length, data, 0, 0);
  }

  static Key key(uint8_t *data, uint16_t length, uint16_t read_length, uint16_t count, uint32_t delay)
  {
    return Key(OPTIMIZED_SYNC_READ_AND_WRITE, read_length, length, data, count, delay);
  }

  PortHandler *port_;
  Key request_;

 public:
  template<class... Args>
  explicit GroupTx(PortHandler *port, Args... args) : port_(port), request_(key(args...))
  {
    port_->group_tx_ = this;
  }

  ~GroupTx() { port_->group_tx_ = nullptr; }
  GroupTx(const GroupTx &) = delete;
  GroupTx &operator=(const GroupTx &) = delete;

  template<class... Args>
  static bool consume(PortHandler *port, Args... args)
  {
    if (!port || !port->group_tx_ || port->group_tx_->request_ != key(args...)) return false;
    port->group_tx_ = nullptr;
    return true;
  }
};

template<class... Args>
inline int dispatch(PacketHandler *ph, int (PacketHandler::*fn)(Args...), Args... args)
{
  GroupTx tx(args...);
  return (ph->*fn)(args...);
}

}  // namespace optimized_sync
}  // namespace dynamixel
#endif
