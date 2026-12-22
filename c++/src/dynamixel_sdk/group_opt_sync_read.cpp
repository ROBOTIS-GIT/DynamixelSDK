/*******************************************************************************
* Copyright 2017 ROBOTIS CO., LTD.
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

/* Author: Hyungyu Kim */

#include <algorithm>
#include "opt_sync_limits.h"

#if defined(__linux__)
#include "group_opt_sync_read.h"
#elif defined(__APPLE__)
#include "group_opt_sync_read.h"
#elif defined(_WIN32) || defined(_WIN64)
#define WINDLLEXPORT
#include "group_opt_sync_read.h"
#elif defined(ARDUINO) || defined(__OPENCR__) || defined(__OPENCM904__) || defined(ARDUINO_OpenRB)
#include "../../include/dynamixel_sdk/group_opt_sync_read.h"
#endif

const int PKT_PARAMETER0   = 8;

using namespace dynamixel;

class GroupOptimizedSyncRead::Access
{
public:
  explicit Access(GroupOptimizedSyncRead &group)
  {
    if (group.port_ == nullptr)
      return;
    lock_ = std::unique_lock<PortHandler::OptimizedSyncMutex>(
      group.port_->optimized_sync_mutex_, std::try_to_lock);
    if (lock_.owns_lock())
    {
      owner_ = group.port_->optimized_sync_owner_.lock();
      if (owner_ && owner_ != group.owner_)
        lock_.unlock();
    }
  }

  bool busy() const { return !lock_.owns_lock(); }
  bool configured() const { return !busy() && owner_ != nullptr; }

  void authorize(uint8_t option)
  {
    owner_->authorized_option = option;
  }

  ~Access()
  {
    if (configured())
      owner_->authorized_option = 0;
  }

private:
  std::unique_lock<PortHandler::OptimizedSyncMutex> lock_;
  std::shared_ptr<PortHandler::OptimizedSyncOwner> owner_;
};

GroupOptimizedSyncRead::GroupOptimizedSyncRead(PortHandler *port, PacketHandler *ph)
  : GroupHandler(port, ph),
    read_start_address_(0),
    read_data_length_(0),
    write_data_length_(0),
    write_configured_(false)
{
  slot_by_id_.fill(UINT8_MAX);
}

bool GroupOptimizedSyncRead::addParam(uint8_t id, uint8_t *data)
{
  if (!write_configured_ || !configured() || data == nullptr)
    return false;

  const uint8_t slot = slot_by_id_[id];
  if (slot == UINT8_MAX)
    return false;

  const size_t offset = static_cast<size_t>(slot) * write_data_length_;
  std::copy_n(data, write_data_length_, write_data_.get() + offset);
  pending_write_ids_.reset(id);
  return true;
}

bool GroupOptimizedSyncRead::changeParam(uint8_t id, uint8_t *data)
{
  return addParam(id, data);
}

void GroupOptimizedSyncRead::removeParam(uint8_t id)
{
  if (!owner_ || slot_by_id_[id] == UINT8_MAX)
    return;

  // Every device stores the complete ordered slot list.
  clearParam();
}

void GroupOptimizedSyncRead::clearParam()
{
  owner_.reset();
  id_list_.clear();
  slot_by_id_.fill(UINT8_MAX);
  write_data_.reset();

  reply_ = Reply::None;
  write_configured_ = false;
  pending_write_ids_.reset();
}

int GroupOptimizedSyncRead::rxPacket()
{
  Access access(*this);
  if (!access.configured())
    return COMM_NOT_AVAILABLE;
  return receiveSlots(Reply::Data);
}

int GroupOptimizedSyncRead::receiveSlots(Reply kind)
{
  reply_ = Reply::None;
  for (;;)
  {
    const int result = ph_->rxPacket(port_, rxpacket_, true);
    if (result != COMM_SUCCESS)
      return result;
    if (rxpacket_[4] == BROADCAST_ID)
      break;
    if (port_->isPacketTimeout())
      return COMM_RX_TIMEOUT;
  }

  const uint16_t length = kind == Reply::Data ? read_data_length_ : 0;
  if (!optimized_sync::matchesSlots(rxpacket_, id_list_, length))
    return COMM_RX_CORRUPT;

  // Keep valid error bytes available even if a device rejected the configuration.
  reply_ = kind;
  if (kind == Reply::Configuration)
  {
    for (size_t i = 0; i < id_list_.size(); ++i)
    {
      if (rxpacket_[PKT_PARAMETER0 + 4 * i] & 0x7f)
        return COMM_DEVICE_REJECTED;  // Hardware Alert alone is allowed.
    }
  }
  return COMM_SUCCESS;
}

int GroupOptimizedSyncRead::configureRead(uint8_t *id_list, uint16_t id_count,
                                    uint16_t start_address, uint16_t data_length)
{
  if (port_ == nullptr || ph_ == nullptr || ph_->getProtocolVersion() == 1.0 ||
      id_list == nullptr || id_count == 0)
    return COMM_NOT_AVAILABLE;

  if (data_length == 0 || !optimized_sync::replyFits(id_count, data_length) ||
      static_cast<uint32_t>(start_address) + data_length > 0x10000u)
    return COMM_TX_ERROR;

  std::bitset<MAX_ID + 1> seen;
  for (uint16_t i = 0; i < id_count; ++i)
  {
    const uint8_t id = id_list[i];
    if (id > MAX_ID || seen[id])
      return COMM_NOT_AVAILABLE;
    seen[id] = true;
  }

  Access access(*this);
  if (access.busy() || port_->is_using_)
    return COMM_PORT_BUSY;

  clearParam();

  read_start_address_ = start_address;
  read_data_length_   = data_length;

  id_list_.assign(id_list, id_list + id_count);
  for (uint16_t i = 0; i < id_count; ++i)
    slot_by_id_[id_list[i]] = static_cast<uint8_t>(i);

  auto owner = std::make_shared<PortHandler::OptimizedSyncOwner>();
  port_->optimized_sync_owner_ = owner;
  owner->authorized_option = OPTIMIZED_SYNC_CONFIG_READ;
  int result = ph_->optimizedSyncConfigTx(port_, OPTIMIZED_SYNC_CONFIG_READ, read_start_address_,
                                         read_data_length_, id_list, id_count);
  owner->authorized_option = 0;
  if (result != COMM_SUCCESS)
    return result;

  result = receiveSlots(Reply::Configuration);
  if (result != COMM_SUCCESS)
    return result;

  owner_ = owner;
  return result;
}

int GroupOptimizedSyncRead::configureWrite(uint8_t *id_list, uint16_t id_count,
                                     uint16_t start_address, uint16_t data_length)
{
  Access access(*this);
  if (!access.configured())
    return COMM_NOT_AVAILABLE;

  if (ph_->getProtocolVersion() == 1.0 || id_list == nullptr || id_count == 0)
    return COMM_NOT_AVAILABLE;

  if (id_list_.size() != id_count)
    return COMM_NOT_AVAILABLE;
  for (uint16_t i = 0; i < id_count; i++)
  {
    if (id_list_[i] != id_list[i])
      return COMM_NOT_AVAILABLE;
  }

  const uint32_t payload_length = static_cast<uint32_t>(id_count) * data_length;
  if (data_length == 0 || !optimized_sync::requestFits(payload_length + 1u) ||
      static_cast<uint32_t>(start_address) + data_length > 0x10000u)
    return COMM_TX_ERROR;

  if (port_->is_using_)
    return COMM_PORT_BUSY;

  // Once a configuration packet goes out, a missing ACK leaves device state unknown.
  write_configured_ = false;
  reply_ = Reply::None;
  write_data_length_ = data_length;

  write_data_ = std::unique_ptr<uint8_t[]>(new uint8_t[payload_length]());
  for (uint8_t id : id_list_)
    pending_write_ids_.set(id);

  access.authorize(OPTIMIZED_SYNC_CONFIG_WRITE);
  int result = ph_->optimizedSyncConfigTx(port_, OPTIMIZED_SYNC_CONFIG_WRITE, start_address,
                                        write_data_length_, id_list, id_count);
  if (result != COMM_SUCCESS)
    return result;

  result = receiveSlots(Reply::Configuration);
  if (result != COMM_SUCCESS)
    return result;

  write_configured_ = true;
  return result;
}

int GroupOptimizedSyncRead::txRxRead()
{
  Access access(*this);
  if (!access.configured())
    return COMM_NOT_AVAILABLE;

  reply_ = Reply::None;
  int result = ph_->optimizedSyncReadTx(port_, read_data_length_, (uint16_t)id_list_.size());
  if (result != COMM_SUCCESS)
    return result;

  return receiveSlots(Reply::Data);
}

int GroupOptimizedSyncRead::txWrite()
{
  Access access(*this);
  if (!access.configured() || !write_configured_ || pending_write_ids_.any())
    return COMM_NOT_AVAILABLE;

  const auto length = static_cast<uint16_t>(id_list_.size() * write_data_length_);
  access.authorize(OPTIMIZED_SYNC_WRITE);
  return ph_->optimizedSyncWriteTx(port_, write_data_.get(), length);
}

int GroupOptimizedSyncRead::txReadAfterWrite(uint32_t tRD_usec)
{
  Access access(*this);
  if (!access.configured() || !write_configured_ || pending_write_ids_.any())
    return COMM_NOT_AVAILABLE;

  reply_ = Reply::None;
  const auto count = static_cast<uint16_t>(id_list_.size());
  const auto length = static_cast<uint16_t>(count * write_data_length_);
  access.authorize(OPTIMIZED_SYNC_READ_AND_WRITE);
  return ph_->optimizedSyncReadAndWriteTx(port_, write_data_.get(), length,
                                          read_data_length_, count, tRD_usec);
}

bool GroupOptimizedSyncRead::isAvailable(uint8_t id, uint16_t address, uint16_t data_length)
{
  return hasData(id, address, data_length);
}

uint32_t GroupOptimizedSyncRead::getData(uint8_t id, uint16_t address, uint16_t data_length)
{
  if (data_length > 4 || !hasData(id, address, data_length))
    return 0;

  const size_t offset = slot_by_id_[id] * (4u + read_data_length_) + (address - read_start_address_);
  const uint8_t *data = rxpacket_ + PKT_PARAMETER0 + offset + 2;  // Skip error and ID.
  uint32_t result = 0;
  for (uint16_t i = 0; i < data_length; ++i)
    result |= static_cast<uint32_t>(data[i]) << (8 * i);
  return result;
}

bool GroupOptimizedSyncRead::getError(uint8_t id, uint8_t *error)
{
  if (reply_ == Reply::None || !error || (owner_ && !owner_->valid) || slot_by_id_[id] == UINT8_MAX)
    return false;

  const size_t stride = 4u + (reply_ == Reply::Data ? read_data_length_ : 0);
  *error = rxpacket_[PKT_PARAMETER0 + slot_by_id_[id] * stride];
  return true;
}
