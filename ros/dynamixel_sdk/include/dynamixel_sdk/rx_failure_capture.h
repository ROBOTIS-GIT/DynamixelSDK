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

#ifndef DYNAMIXEL_SDK_RX_FAILURE_CAPTURE_H_
#define DYNAMIXEL_SDK_RX_FAILURE_CAPTURE_H_
#include <cstdint>
#include <cstring>
#include "port_handler.h"
namespace dynamixel {
struct RxFailureSnapshot {
  static constexpr unsigned capacity = 256;
  uint64_t sequence = 0;
  int result = 0;
  uint16_t received_bytes = 0, parser_wait_target = 0, stored_bytes = 0;
  bool skip_stuffing = false;
  uint8_t bytes[capacity] = {};
};
struct RxFailureCapture {
  PortHandler * port = nullptr;
  RxFailureSnapshot snapshot{};
  bool current_failure = false;
  void observe(const uint8_t * data, uint16_t n, uint16_t target, int rc, bool skip) noexcept {
    if (rc == 0) { current_failure = false; return; }
    if (!current_failure || snapshot.result != rc || snapshot.received_bytes != n ||
        snapshot.parser_wait_target != target || snapshot.skip_stuffing != skip) {
      ++snapshot.sequence; snapshot.result = rc; snapshot.received_bytes = n;
      snapshot.parser_wait_target = target; snapshot.skip_stuffing = skip;
      snapshot.stored_bytes = n < RxFailureSnapshot::capacity ? n : RxFailureSnapshot::capacity;
      if (snapshot.stored_bytes) std::memcpy(snapshot.bytes, data, snapshot.stored_bytes);
    }
    current_failure = true;
  }
};
// Capture starts on the port selected at construction. A null sink or a
// sink without a port leaves existing captures unchanged. Both the sink
// and its port must outlive this scope.
class WINDECLSPEC ScopedRxFailureCapture {
  PortHandler * port_;
  RxFailureCapture * previous_;
public:
  explicit ScopedRxFailureCapture(RxFailureCapture * sink) noexcept;
  ~ScopedRxFailureCapture();
  ScopedRxFailureCapture(const ScopedRxFailureCapture &) = delete;
  ScopedRxFailureCapture & operator=(const ScopedRxFailureCapture &) = delete;
};
}
#endif
