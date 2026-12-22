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

namespace dynamixel {
class PacketHandler;

namespace optimized_sync {

// The group holds the port through the ACK and configuration update. A
// virtual handler can forward its call to Protocol 2 exactly once. The
// four TX signatures differ, and the tuple includes the port and buffer
// pointers. Consume the matching call before any I/O can re-enter the SDK.
template<class... Args>
class GroupTx
{
  using Key = std::tuple<Args...>;
  static const Key *&pending()
  {
#if defined(ARDUINO_OpenRB)
    // Same foreground-only model as PortHandler::OptimizedSyncAccess.
    static const Key *tx = nullptr;
#else
    static thread_local const Key *tx = nullptr;
#endif
    return tx;
  }

  Key key;
  const Key *previous;

 public:
  static bool consume(Args... args)
  {
    const Key *&tx = pending();
    if (!tx || *tx != Key(args...)) return false;
    tx = nullptr;
    return true;
  }

  explicit GroupTx(Args... args) : key(args...), previous(pending()) { pending() = &key; }
  ~GroupTx() { pending() = previous; }
  GroupTx(const GroupTx &) = delete;
  GroupTx &operator=(const GroupTx &) = delete;
};

template<class... Args>
inline int dispatch(PacketHandler *ph, int (PacketHandler::*fn)(Args...), Args... args)
{
  GroupTx<Args...> tx(args...);
  return (ph->*fn)(args...);
}

template<class... Args>
inline bool consume(Args... args) { return GroupTx<Args...>::consume(args...); }

}  // namespace optimized_sync
}  // namespace dynamixel
#endif
