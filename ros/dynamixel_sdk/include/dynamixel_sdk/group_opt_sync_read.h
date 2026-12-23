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

////////////////////////////////////////////////////////////////////////////////
/// @file Dynamixel Optimized Sync Read.
/// @author Hyungyu Kim
////////////////////////////////////////////////////////////////////////////////

#ifndef DYNAMIXEL_SDK_INCLUDE_DYNAMIXEL_SDK_GROUPOPTIMIZEDSYNCREAD_H
#define DYNAMIXEL_SDK_INCLUDE_DYNAMIXEL_SDK_GROUPOPTIMIZEDSYNCREAD_H

#include <array>
#include <bitset>
#include <memory>
#include "group_handler.h"

namespace dynamixel
{

////////////////////////////////////////////////////////////////////////////////
/// @brief Group handler for Optimized Sync Read.
/// One group at a time may configure a PortHandler. The devices retain the ID
/// order for all Optimized Sync operations, including write-only requests.
/// Finish pending replies before clearing or destroying the group. Closing the
/// port invalidates the configuration. Serialize transport changes, other I/O
/// and changes to a group's parameters with its requests. On OpenRB-150
/// call the SDK from the main loop only, never from an interrupt.
////////////////////////////////////////////////////////////////////////////////
class WINDECLSPEC GroupOptimizedSyncRead : public GroupHandler
{
private:
  using Access = PortHandler::OptimizedSyncAccess;
  std::shared_ptr<PortHandler::OptimizedSyncOwner> owner_;
  uint16_t read_start_address_;
  uint16_t read_data_length_;

  // A validated combined frame is the snapshot. Slot order is fixed until
  // the next configuration. UINT8_MAX denotes an ID outside this group.
  enum class Reply : uint8_t { None, Configuration, Data };
  Reply reply_ = Reply::None;
  std::array<uint8_t, UINT8_MAX + 1> slot_by_id_{};

  uint16_t write_data_length_;
  bool     write_configured_;
  std::bitset<MAX_ID + 1> pending_write_ids_;
  std::unique_ptr<uint8_t[]> write_data_;

  static constexpr uint16_t OPTIMIZED_RXPACKET_MAX_LEN = 1024;
  uint8_t rxpacket_[OPTIMIZED_RXPACKET_MAX_LEN]{};

  bool configured() const { return owner_ && owner_->valid; }
  bool hasData(uint8_t id, uint16_t address, uint16_t length) const
  {
    return reply_ == Reply::Data && configured() && slot_by_id_[id] != UINT8_MAX &&
           address >= read_start_address_ &&
           static_cast<uint32_t>(address) + length <=
           static_cast<uint32_t>(read_start_address_) + read_data_length_;
  }
  int receiveSlots(Reply kind);

public:
  GroupOptimizedSyncRead(PortHandler *port, PacketHandler *ph);
  GroupOptimizedSyncRead(const GroupOptimizedSyncRead &) = delete;
  GroupOptimizedSyncRead &operator=(const GroupOptimizedSyncRead &) = delete;
  ~GroupOptimizedSyncRead() = default;

  ////////////////////////////////////////////////////////////////////////////////
  /// @brief Set write payload for the given motor ID.
  ///        Call after configureWrite.
  /// @param id Dynamixel ID
  /// @param data Write bytes (write_data_length bytes)
  ////////////////////////////////////////////////////////////////////////////////
  bool  addParam   (uint8_t id, uint8_t *data);

  ////////////////////////////////////////////////////////////////////////////////
  /// @brief Replace write payload for the given motor ID.
  /// @param id Dynamixel ID
  /// @param data Write bytes (write_data_length bytes)
  ////////////////////////////////////////////////////////////////////////////////
  bool  changeParam(uint8_t id, uint8_t *data);

  ////////////////////////////////////////////////////////////////////////////////
  /// @brief Clear the group configuration if the ID is registered.
  /// @param id Dynamixel ID
  ////////////////////////////////////////////////////////////////////////////////
  void  removeParam(uint8_t id);

  ////////////////////////////////////////////////////////////////////////////////
  /// @brief Clear the group configuration.
  ////////////////////////////////////////////////////////////////////////////////
  void  clearParam ();

  ////////////////////////////////////////////////////////////////////////////////
  /// @brief Register IDs and set the read address and length.
  ///        Replaces this group's configuration. A different group must first
  ///        call clearParam() or be destroyed, otherwise returns COMM_PORT_BUSY.
  ////////////////////////////////////////////////////////////////////////////////
  int   configureRead (uint8_t *id_list, uint16_t id_count,
                       uint16_t start_address, uint16_t data_length);

  ////////////////////////////////////////////////////////////////////////////////
  /// @brief Set the write address and length after configureRead().
  ///        Set a value for each ID before the first write after configuration.
  ///        Subsequent writes reuse each ID's last value until it is changed.
  ///        Does not change which motors are registered.
  ////////////////////////////////////////////////////////////////////////////////
  int   configureWrite(uint8_t *id_list, uint16_t id_count,
                       uint16_t start_address, uint16_t data_length);

  ////////////////////////////////////////////////////////////////////////////////
  /// @brief Read the bundled status packet.
  ////////////////////////////////////////////////////////////////////////////////
  int   txRxRead    ();

  ////////////////////////////////////////////////////////////////////////////////
  /// @brief Write without receiving a status packet.
  ////////////////////////////////////////////////////////////////////////////////
  int   txWrite     ();

  ////////////////////////////////////////////////////////////////////////////////
  /// @brief Send the write request. Call rxPacket() to receive the reply.
  /// @param tRD_usec Packet return delay (microseconds)
  ////////////////////////////////////////////////////////////////////////////////
  int   txReadAfterWrite(uint32_t tRD_usec);

  ////////////////////////////////////////////////////////////////////////////////
  /// @brief Receive bundled status packet(s).
  ////////////////////////////////////////////////////////////////////////////////
  int   rxPacket    ();

  bool     isAvailable(uint8_t id, uint16_t address, uint16_t data_length);
  uint32_t getData    (uint8_t id, uint16_t address, uint16_t data_length);
  bool     getError   (uint8_t id, uint8_t *error);
};

}

#endif // DYNAMIXEL_SDK_INCLUDE_DYNAMIXEL_SDK_GROUPOPTIMIZEDSYNCREAD_H
