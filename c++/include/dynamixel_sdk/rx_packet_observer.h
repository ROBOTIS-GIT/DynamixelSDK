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

#ifndef DYNAMIXEL_SDK_RX_PACKET_OBSERVER_H_
#define DYNAMIXEL_SDK_RX_PACKET_OBSERVER_H_

#include "port_handler.h"

namespace dynamixel
{
using RxPacketObserver = void (*)(
  PortHandler *port, const uint8_t *bytes, uint16_t received_bytes,
  uint16_t expected_bytes, int result, bool skip_stuffing) noexcept;

WINDECLSPEC void setRxPacketObserver(RxPacketObserver observer) noexcept;
}
#endif
