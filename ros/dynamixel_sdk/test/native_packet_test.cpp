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

#include <dynamixel_sdk/dynamixel_sdk.h>
#include <dynamixel_sdk/protocol2_packet_handler.h>
#include <dynamixel_sdk/group_opt_sync_read.h>
#if defined(__linux__) || defined(__APPLE__)
#include <dynamixel_sdk/port_handler_dynamixel_hub.h>
#endif
#include <algorithm>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <type_traits>
#include <vector>

void check(bool ok, const char * msg)
{
  if (!ok) {
    throw std::runtime_error(msg);
  }
}
uint16_t crc16(const uint8_t * p, size_t n)
{
  uint16_t crc = 0;
  for (size_t i = 0; i < n; ++i) {
    crc ^= static_cast<uint16_t>(p[i]) << 8;
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000) ? (crc << 1) ^ 0x8005 : crc << 1;
    }
  }
  return crc;
}
class MemoryPort : public dynamixel::PortHandler
{
public:
  std::vector<std::vector<uint8_t>> sent;
  std::vector<uint8_t> rx;
  int baudrate = 6000000;
  uint16_t timeout_bytes = 0;
  double timeout_msec = 0.0;
  uint8_t ack_error = 0;
  bool drop_ack = false;
  std::vector<uint8_t> ack_ids{1};
  MemoryPort() {is_using_ = false;}
  bool openPort() override {return true;}
  void closePort() override {resetOptimizedSync();}
  void clearPort() override {rx.clear();}
  void setPortName(const char *) override {}
  char * getPortName() override {static char name[] = "memory"; return name;}
  bool setBaudRate(int) override {return true;}
  int getBaudRate() override {return baudrate;}
  int getBytesAvailable() override {return static_cast<int>(rx.size());}
  void setPacketTimeout(uint16_t n) override {timeout_bytes = n; timeout_msec = 0.0;}
  void setPacketTimeout(double ms) override {timeout_bytes = 0; timeout_msec = ms;}
  bool isPacketTimeout() override {return rx.empty();}
  int readPort(uint8_t * p, int n) override
  {
    const int count = std::min(n, static_cast<int>(rx.size()));
    std::copy_n(rx.begin(), count, p);
    rx.erase(rx.begin(), rx.begin() + count);
    return count;
  }
  void bundle(const std::vector<uint8_t> &ids, bool data)
  {
    const auto length = 1 + ids.size() * (data ? 6 : 4);
    rx = {0xff, 0xff, 0xfd, 0, 0xfe, DXL_LOBYTE(length), DXL_HIBYTE(length), 0x55};
    for (auto id : ids) {
      rx.push_back(ack_error);
      rx.push_back(id);
      if (data) {
        rx.push_back(0x34);
        rx.push_back(0x12);
      }
      auto crc = crc16(rx.data(), rx.size());
      rx.push_back(DXL_LOBYTE(crc));
      rx.push_back(DXL_HIBYTE(crc));
    }
  }
  void response(bool data) {bundle(ack_ids, data);}
  int writePort(uint8_t * p, int n) override
  {
    sent.emplace_back(p, p + n);
    if (!drop_ack && n > 8 && p[7] == 0x70 && (p[8] == 0x82 || p[8] == 0x83)) {response(false);}
    return n;
  }
};

static_assert(std::is_same<decltype(MemoryPort::is_using_), bool>::value,
  "PortHandler::is_using_ must remain a bool");
static_assert(!std::is_copy_constructible<MemoryPort>::value &&
  !std::is_copy_assignable<MemoryPort>::value, "port state cannot be copied");

#if defined(__linux__) || defined(__APPLE__)
using HubService = dynamixel::PortHandlerDynamixelHubService;
using HubBridge = dynamixel::PortHandlerDynamixelHubBridge;
static_assert(!std::is_copy_constructible<HubService>::value &&
  !std::is_copy_assignable<HubService>::value, "HUB service sockets have one owner");
static_assert(!std::is_copy_constructible<HubBridge>::value &&
  !std::is_copy_assignable<HubBridge>::value, "HUB bridge sockets have one owner");
#endif

void testStatusBuffer()
{
  MemoryPort port;
  auto * ph = dynamixel::Protocol2PacketHandler::getInstance();
  uint8_t ping[10] = {0, 0, 0, 0, 1, 3, 0, INST_PING};
  check(ph->txRxPacket(&port, ping, nullptr) == COMM_TX_ERROR &&
    port.sent.empty() && !port.is_using_, "reject a missing status buffer before sending");

  uint8_t params[] = {1, 0};
  check(ph->action(&port, 1) == COMM_SUCCESS &&
    ph->syncWriteTxOnly(&port, 65, 1, params, sizeof(params)) == COMM_SUCCESS &&
    port.sent.size() == 2 && !port.is_using_, "ACTION and broadcast writes need no status buffer");
}

void testReplySlots()
{
  using namespace dynamixel;
  MemoryPort port;
  GroupOptimizedSyncRead group(&port, Protocol2PacketHandler::getInstance());
  uint8_t ids[] = {MAX_ID, 0, 17};
  port.ack_ids = {MAX_ID, 0, 17};
  check(group.configureRead(ids, 3, 65534, 2) == COMM_SUCCESS &&
    group.configureWrite(ids, 3, 600, 1) == COMM_SUCCESS, "sparse IDs and last two addresses");
  for (uint8_t id : ids)
    check(group.addParam(id, &id), "map ID to write slot");
  check(group.txReadAfterWrite(0) == COMM_SUCCESS && port.sent.back()[9] == MAX_ID &&
    port.sent.back()[10] == 0 && port.sent.back()[11] == 17, "writes follow configured order");

  // Different errors and payloads ensure each lookup uses the correct stride.
  port.rx = {0xff, 0xff, 0xfd, 0, BROADCAST_ID, 19, 0, INST_STATUS};
  for (uint8_t id : ids) {
    port.rx.insert(port.rx.end(), {static_cast<uint8_t>(id == 17 ? 0x80 : 0), id, id, 0x12});
    const uint16_t crc = crc16(port.rx.data(), port.rx.size());
    port.rx.push_back(DXL_LOBYTE(crc));
    port.rx.push_back(DXL_HIBYTE(crc));
  }
  check(group.rxPacket() == COMM_SUCCESS, "valid sparse group");
  uint8_t error = 0;
  for (uint8_t id : ids) {
    check(group.getData(id, 65534, 2) == 0x1200u + id && group.getData(id, 65535, 1) == 0x12 &&
      group.getError(id, &error) && error == (id == 17 ? 0x80 : 0), "slot-specific data and errors");
  }
  check(!group.isAvailable(17, 65535, 2) && !group.isAvailable(255, 65534, 1) &&
    !group.getError(255, &error) && group.getData(19, 65534, 1) == 0, "invalid ID or offset");
  check(group.txWrite() == COMM_SUCCESS && group.getData(17, 65534, 2) == 0x1211,
    "a write-only command preserves the current sample");
  port.ack_error = 3;
  check(group.configureWrite(ids, 3, 610, 2) == COMM_DEVICE_REJECTED &&
    group.getError(17, &error) && error == 3 && !group.isAvailable(17, 65534, 2),
    "configuration error has no data and uses its own slot width");
  port.ack_ids = {17};
  port.ack_error = 0;
  check(group.configureRead(ids + 2, 1, 700, 2) == COMM_SUCCESS &&
    !group.getError(MAX_ID, &error) && group.getError(17, &error) && error == 0,
    "reconfiguration discards the old ID mapping");
  port.response(true);
  check(group.rxPacket() == COMM_SUCCESS && group.getData(17, 700, 2) == 0x1234,
    "new layout");
  port.response(true);
  port.rx.back() ^= 1;
  check(group.rxPacket() == COMM_RX_CORRUPT && !group.getError(17, &error) &&
    group.getData(17, 700, 2) == 0, "stale reply hidden on CRC error");
}

void testPendingReply()
{
  MemoryPort port;
  auto * ph = dynamixel::PacketHandler::getPacketHandler(2.0);
  dynamixel::GroupOptimizedSyncRead group(&port, ph);
  uint8_t id = 1, value = 7;
  check(group.configureRead(&id, 1, 700, 2) == COMM_SUCCESS &&
    group.configureWrite(&id, 1, 600, 1) == COMM_SUCCESS && group.addParam(id, &value) &&
    group.txReadAfterWrite(300) == COMM_SUCCESS, "start a split request");
  port.response(true);
  const auto sent = port.sent.size();
  for (auto version : {1.0f, 2.0f}) {
    auto * handler = dynamixel::PacketHandler::getPacketHandler(version);
    check(handler->write1ByteTxOnly(&port, id, 65, value) == COMM_PORT_BUSY &&
      handler->regWriteTxOnly(&port, id, 65, 1, &value) == COMM_PORT_BUSY &&
      port.is_using_, "rejected writes preserve the pending reply");
  }
  std::vector<uint8_t> ids;
  check(ph->broadcastPing(&port, ids) == COMM_PORT_BUSY && group.txWrite() == COMM_PORT_BUSY &&
    port.sent.size() == sent && group.rxPacket() == COMM_SUCCESS &&
    group.getData(id, 700, 2) == 0x1234 && !port.is_using_, "pending reply survives contention");
  group.clearParam();
  check(ph->optimizedSyncConfigTx(&port, OPTIMIZED_SYNC_WRITE, 600, 1, &id, 1) == COMM_TX_ERROR &&
    port.sent.size() == sent, "configuration API rejects write requests");
}

void testWriteInitialization()
{
  MemoryPort port;
  port.ack_ids = {1, 2};
  uint8_t ids[] = {1, 2}, data[] = {0x12, 0x34}, zero[] = {0, 0};
  dynamixel::GroupOptimizedSyncRead group(&port, dynamixel::Protocol2PacketHandler::getInstance());
  check(group.configureRead(ids, 2, 700, 2) == COMM_SUCCESS, "read slots");
  check(group.configureWrite(ids, 2, 600, 2) == COMM_SUCCESS, "write slots");
  const auto sent = port.sent.size();
  check(group.txWrite() == COMM_NOT_AVAILABLE, "empty write");
  check(group.addParam(1, data) && group.changeParam(1, data), "update the same ID twice");
  check(!group.addParam(2, nullptr) && !group.addParam(3, zero), "reject invalid input");
  check(group.txWrite() == COMM_NOT_AVAILABLE && group.txReadAfterWrite(0) == COMM_NOT_AVAILABLE &&
    port.sent.size() == sent && !port.is_using_, "missing slot must not transmit");
  check(group.changeParam(2, zero) && group.txWrite() == COMM_SUCCESS, "explicit zero");
  check(group.txReadAfterWrite(0) == COMM_SUCCESS, "reuse all initialized slots");
  const auto & p = port.sent.back();
  check(p.size() == 17 && p[9] == 0x12 && p[10] == 0x34 && p[11] == 0 && p[12] == 0,
    "slot order and explicit zero");
  port.response(true);
  check(group.rxPacket() == COMM_SUCCESS, "read after initialized write");
  check(group.configureWrite(ids, 2, 600, 2) == COMM_SUCCESS, "reconfigure slots");
  check(group.changeParam(2, data) && group.txWrite() == COMM_NOT_AVAILABLE &&
    group.txReadAfterWrite(0) == COMM_NOT_AVAILABLE && port.sent.size() == sent + 3,
    "reconfiguration requires a new value for each ID");
  check(group.addParam(1, zero) && group.txWrite() == COMM_SUCCESS, "fill slots in reverse order");
  const auto & updated = port.sent.back();
  check(updated.size() == 15 && updated[9] == 0 && updated[10] == 0 &&
    updated[11] == 0x12 && updated[12] == 0x34, "update order does not change slot order");
}

void testOptimizedPortOwnership()
{
  using Group = dynamixel::GroupOptimizedSyncRead;
  auto * ph = dynamixel::Protocol2PacketHandler::getInstance();
  MemoryPort port, second;
  port.ack_ids = {1, 2};
  second.ack_ids = {2, 1};
  uint8_t ids[] = {1, 2}, reverse[] = {2, 1}, unrelated[] = {3, 4};
  uint8_t values[] = {0x11, 0x11, 0x22, 0x22};
  auto configure = [&](Group & group, uint8_t * order) {
      check(group.configureRead(order, 2, 700, 2) == COMM_SUCCESS &&
        group.configureWrite(order, 2, 600, 2) == COMM_SUCCESS &&
        group.changeParam(1, values) && group.changeParam(2, values + 2), "configure both slots");
    };
  auto inactive = [&](Group & group) {
      const auto count = port.sent.size();
      check(group.configureWrite(ids, 2, 600, 2) == COMM_NOT_AVAILABLE &&
        group.txRxRead() == COMM_NOT_AVAILABLE && group.txWrite() == COMM_NOT_AVAILABLE &&
        group.txReadAfterWrite(0) == COMM_NOT_AVAILABLE &&
        group.rxPacket() == COMM_NOT_AVAILABLE && port.sent.size() == count,
        "a stale group must not access the port");
    };

  Group first(&port, ph), other(&port, ph), independent(&second, ph), detached(nullptr, ph);
  inactive(detached);
  configure(first, ids);
  configure(independent, reverse);
  const auto before = port.sent.size();
  for (auto * order : {ids, reverse, unrelated}) {
    check(other.configureRead(order, 2, 700, 2) == COMM_PORT_BUSY,
      "only one Optimized configuration per port");
  }
  inactive(other);
  uint8_t raw[] = {0, 0, 0, 0, BROADCAST_ID, 10, 0, INST_OPTIMIZED_SYNC_READ,
    OPTIMIZED_SYNC_CONFIG_WRITE, 0, 0, 2, 0, 2, 1, 0, 0};
  check(ph->optimizedSyncConfigTx(&port, OPTIMIZED_SYNC_CONFIG_READ, 700, 2, reverse, 2) ==
    COMM_PORT_BUSY &&
    ph->optimizedSyncConfigTx(&port, OPTIMIZED_SYNC_CONFIG_WRITE, 600, 2, reverse, 2) ==
    COMM_PORT_BUSY && ph->txPacket(&port, raw) == COMM_PORT_BUSY &&
    ph->optimizedSyncWriteTx(&port, values, 4) == COMM_PORT_BUSY &&
    ph->optimizedSyncReadAndWriteTx(&port, values, 4, 2, 2, 0) == COMM_PORT_BUSY &&
    port.sent.size() == before && !port.is_using_, "direct packets cannot bypass ownership");

  check(first.txWrite() == COMM_SUCCESS && port.sent.back()[9] == 0x11 &&
    independent.txWrite() == COMM_SUCCESS && second.sent.back()[9] == 0x22,
    "rejected configuration preserves each port's slot order");
  uint8_t sync[] = {1, 42}, bulk[] = {1, 65, 0, 1, 0, 42};
  check(ph->syncWriteTxOnly(&port, 65, 1, sync, sizeof(sync)) == COMM_SUCCESS &&
    ph->bulkWriteTxOnly(&port, bulk, sizeof(bulk)) == COMM_SUCCESS, "ordinary group I/O");
  check(ph->optimizedSyncReadTx(&port, 2, 2) == COMM_SUCCESS, "standalone read request");
  port.response(true);
  check(first.rxPacket() == COMM_SUCCESS && first.getData(1, 700, 2) == 0x1234,
    "standalone read can be received by the active group");

  port.ack_ids = {2, 1};
  configure(first, reverse);
  check(first.txWrite() == COMM_SUCCESS && port.sent.back()[9] == 0x22, "owner can change order");
  first.clearParam();
  configure(other, reverse);
  inactive(first);
  port.response(true);
  check(other.rxPacket() == COMM_SUCCESS && other.isAvailable(2, 700, 2), "sample before close");
  port.closePort();
  check(port.openPort() && !other.isAvailable(2, 700, 2) && !other.changeParam(2, values),
    "reopening discards prior samples and configuration");
  inactive(other);
  port.ack_ids = {1, 2};
  configure(first, ids);
  inactive(other);
  other.clearParam();
  check(first.txReadAfterWrite(0) == COMM_SUCCESS, "stale clear preserves new owner");
  port.response(true);
  check(other.rxPacket() == COMM_NOT_AVAILABLE && first.rxPacket() == COMM_SUCCESS,
    "a stale receiver cannot consume the new owner's response");

  port.drop_ack = true;
  check(first.configureWrite(ids, 2, 600, 2) == COMM_RX_TIMEOUT &&
    first.txWrite() == COMM_NOT_AVAILABLE && first.txReadAfterWrite(0) == COMM_NOT_AVAILABLE &&
    other.configureRead(reverse, 2, 700, 2) == COMM_PORT_BUSY,
    "lost write configuration ACK disables writes but preserves the read configuration");
  check(first.configureRead(ids, 2, 700, 2) == COMM_RX_TIMEOUT, "lost configuration ACK");
  inactive(first);
  port.drop_ack = false;
  {
    Group temporary(&port, ph);
    configure(temporary, ids);
  }
  configure(other, ids);
  other.removeParam(1);
  check(ph->optimizedSyncConfigTx(&port, OPTIMIZED_SYNC_CONFIG_READ, 700, 2, ids, 2) ==
    COMM_SUCCESS, "direct configuration after release");
  uint8_t status[1024] = {};
  check(ph->rxPacket(&port, status, true) == COMM_SUCCESS, "direct configuration reply");
}

void testForwardedGroupTx()
{
  using namespace dynamixel;
  class Forwarder : public Protocol2PacketHandler
  {
  public:
    Forwarder() : Protocol2PacketHandler(*getInstance()) {}
    int optimizedSyncWriteTx(PortHandler *port, uint8_t *data, uint16_t length) override
    {
      auto *ph = getInstance();
      check(ph->optimizedSyncWriteTx(port, data, length - 1) == COMM_PORT_BUSY,
        "a different request cannot use the group's access");
      const int result = ph->optimizedSyncWriteTx(port, data, length);
      check(ph->optimizedSyncWriteTx(port, data, length) == COMM_PORT_BUSY,
        "a forwarder cannot use one call to send two packets");
      return result;
    }
  } handler;
  struct ReplyPort : MemoryPort
  {
    int writePort(uint8_t *packet, int length) override
    {
      const int result = MemoryPort::writePort(packet, length);
      if (length > 8 && packet[8] == OPTIMIZED_SYNC_READ) response(true);
      return result;
    }
  } port;
  GroupOptimizedSyncRead group(&port, &handler);
  uint8_t id = 1, data[] = {0x34, 0x12};
  check(group.configureRead(&id, 1, 700, 2) == COMM_SUCCESS &&
    group.configureWrite(&id, 1, 600, 2) == COMM_SUCCESS && group.addParam(id, data) &&
    group.txRxRead() == COMM_SUCCESS && group.txWrite() == COMM_SUCCESS &&
    group.txReadAfterWrite(300) == COMM_SUCCESS,
    "forwarding to the standard handler uses the group's access");
  port.response(true);
  check(group.rxPacket() == COMM_SUCCESS && group.getData(id, 700, 2) == 0x1234 &&
    port.sent.size() == 5, "one packet per forwarded operation");
}

void testConfigurationAccess()
{
  using namespace dynamixel;
  class Forwarder : public Protocol2PacketHandler
  {
  public:
    Forwarder() : Protocol2PacketHandler(*getInstance()) {}
    int optimizedSyncConfigTx(PortHandler *port, uint8_t option, uint16_t address,
                              uint16_t length, uint8_t *ids, uint16_t count) override
    {
      GroupOptimizedSyncRead nested(port, getInstance());
      check(nested.configureRead(ids, count, address, length) == COMM_PORT_BUSY,
        "a nested group cannot reconfigure the port before the first send");
      return getInstance()->optimizedSyncConfigTx(port, option, address, length, ids, count);
    }
  } handler;
  MemoryPort port;
  auto *ph = Protocol2PacketHandler::getInstance();
  GroupOptimizedSyncRead group(&port, &handler);
  uint8_t id = 1;
  check(ph->optimizedSyncConfigTx(&port, OPTIMIZED_SYNC_CONFIG_READ, 700, 2, &id, 1) ==
    COMM_SUCCESS && group.configureRead(&id, 1, 700, 2) == COMM_PORT_BUSY && port.is_using_,
    "a direct configuration must finish before a group can take over");
  uint8_t reply[1024] = {};
  check(ph->rxPacket(&port, reply, true) == COMM_SUCCESS &&
    group.configureRead(&id, 1, 700, 2) == COMM_SUCCESS && port.sent.size() == 2,
    "take over once the direct configuration reply is consumed");
}

void testSlowOptimizedPort()
{
  class SlowPort : public MemoryPort
  {
  public:
    int writePort(uint8_t * p, int n) override
    {
      const int written = MemoryPort::writePort(p, n);
      if (p[8] == OPTIMIZED_SYNC_READ) {response(true);}
      return written;
    }
    void setPacketTimeout(uint16_t n) override
    {
      MemoryPort::setPacketTimeout(n);
      const double byte_ms = 10000.0 / baudrate;
      // A buffered write returns before the request has left the serial port.
      const auto wire_bytes = static_cast<double>(sent.back().size() + rx.size());
      if (n * byte_ms + 2.0 < wire_bytes * byte_ms) {rx.clear();}
    }
  } port;
  port.baudrate = 9600;
  auto * ph = dynamixel::Protocol2PacketHandler::getInstance();
  dynamixel::GroupOptimizedSyncRead group(&port, ph);
  uint8_t ids[] = {1, 2};
  check(group.configureRead(ids, 1, 700, 2) == COMM_SUCCESS && port.timeout_bytes == 16 + 12,
    "9600 baud configuration includes request and acknowledgement");
  check(group.configureWrite(ids, 1, 600, 2) == COMM_SUCCESS && port.timeout_bytes == 16 + 12,
    "9600 baud write configuration");
  check(group.txRxRead() == COMM_SUCCESS && port.timeout_bytes == 11 + 14,
    "9600 baud single-slot read");
  port.ack_ids = {1, 2};
  check(group.configureRead(ids, 2, 700, 2) == COMM_SUCCESS && port.timeout_bytes == 17 + 16 &&
    group.txRxRead() == COMM_SUCCESS && port.timeout_bytes == 11 + 20,
    "one combined response prefix for multiple IDs");
  group.clearParam();
  check(ph->optimizedSyncConfigTx(&port, OPTIMIZED_SYNC_CONFIG_READ, 0xffff, 0xfd, ids, 2) ==
    COMM_SUCCESS && port.sent.back().size() == 18 && port.timeout_bytes == 18 + 16,
    "configuration budget uses the stuffed request size");
}

void testUnstuffedStatus()
{
  MemoryPort port;
  auto * ph = dynamixel::Protocol2PacketHandler::getInstance();
  uint8_t id = 1;
  dynamixel::GroupOptimizedSyncRead optimized(&port, ph);
  dynamixel::GroupFastSyncRead fast(&port, ph, 700, 4);
  check(optimized.configureRead(&id, 1, 700, 4) == COMM_SUCCESS && fast.addParam(id),
    "configure four-byte reads");

  std::vector<uint8_t> status = {0xff, 0xff, 0xfd, 0, BROADCAST_ID, 9, 0, INST_STATUS,
    0, id, 0xff, 0xff, 0xfd, 0xfd};
  const auto crc = crc16(status.data(), status.size());
  status.push_back(DXL_LOBYTE(crc));
  status.push_back(DXL_HIBYTE(crc));
  port.rx = status;
  check(optimized.rxPacket() == COMM_SUCCESS && optimized.getData(id, 700, 4) == 0xfdfdffffu,
    "optimized status preserves the final FD");
  port.rx = status;
  check(fast.rxPacket() == COMM_SUCCESS && fast.getData(id, 700, 4) == 0xfdfdffffu,
    "fast status preserves the final FD");
}

void testOptimizedWireLength()
{
  MemoryPort port;
  auto * ph = dynamixel::Protocol2PacketHandler::getInstance();
  uint8_t marker[] = {0xff, 0xff, 0xfd, 0xfd};
  check(ph->optimizedSyncWriteTx(&port, marker, 3) == COMM_SUCCESS, "short write");
  const auto & p = port.sent.back();
  check(p.size() == 15 && DXL_MAKEWORD(p[5], p[6]) == 8 &&
    p[9] == 0xff && p[10] == 0xff && p[11] == 0xfd && p[12] == 0xfd &&
    crc16(p.data(), 13) == DXL_MAKEWORD(p[13], p[14]), "short write stuffing, length and CRC");

  // The marker can also span the address and the first data byte.
  MemoryPort regular;
  check(ph->writeTxOnly(&regular, 1, 0xffff, 1, marker + 2) == COMM_SUCCESS &&
    regular.sent.back().size() == 14 && regular.sent.back()[11] == 0xfd, "short write across fields");
  check(ph->readTx(&regular, 1, 0xffff, 0xfd) == COMM_SUCCESS &&
    regular.sent.back().size() == 15 && regular.timeout_bytes == 0xfd + 11, "short read across fields");

  port.baudrate = 57600;
  uint8_t data[] = {1, 2, 3, 4};
  check(ph->optimizedSyncReadAndWriteTx(&port, data, 4, 2, 2, 0) == COMM_SUCCESS &&
    port.sent.back().size() == 17 && port.timeout_bytes == 17 + 20, "round-trip wire time");
  port.is_using_ = false;
  check(ph->optimizedSyncReadAndWriteTx(&port, marker, 4, 2, 2, 1000) == COMM_SUCCESS &&
    port.sent.back().size() == 18 && port.sent.back()[13] == 0xfd &&
    port.timeout_bytes == 18 + 20 + 6,
    "stuffed request, response and return delay rounded up to whole bytes");
  port.is_using_ = false;
  port.baudrate = 12000000;
  check(ph->optimizedSyncReadAndWriteTx(&port, data, 4, 2, 2, 100000) == COMM_SUCCESS &&
    port.timeout_msec > 65.535 && port.timeout_msec < 68.0, "large delay must not wrap");
  port.is_using_ = false;
  port.baudrate = 0;
  check(ph->optimizedSyncReadAndWriteTx(&port, data, 4, 2, 2, 0) == COMM_TX_ERROR &&
    port.sent.size() == 4, "invalid baud rate must not transmit");
}

int main()
{
  try {
    testStatusBuffer();
    testWriteInitialization();
    testPendingReply();
    testReplySlots();
    testOptimizedPortOwnership();
    testForwardedGroupTx();
    testConfigurationAccess();
    testSlowOptimizedPort();
    testUnstuffedStatus();
    testOptimizedWireLength();
    MemoryPort port;
    auto * ph = dynamixel::Protocol2PacketHandler::getInstance();
    dynamixel::GroupOptimizedSyncRead group(&port, ph);
    uint8_t id = 1, data[2] = {0x56, 0x78};
    check(group.configureRead(&id, 1, 700, 2) == COMM_SUCCESS, "configure read");
    check(group.configureWrite(&id, 1, 600, 2) == COMM_SUCCESS, "configure write");
    check(
      port.sent.size() == 2 && port.sent[0][7] == 0x70 && port.sent[0][8] == 0x82 &&
      port.sent[1][8] == 0x83, "native configuration packets");
    check(group.changeParam(1, data), "DHI changeParam compatibility");
    check(group.txReadAfterWrite(50000) == COMM_SUCCESS, "RAW transmit");
    check(port.sent.size() == 3, "exactly one RAW packet");
    const auto & p = port.sent.back();
    check(p.size() == 15 && p[7] == 0x70 && p[8] == 0x32, "native RAW instruction and length");
    check(
      p[9] == 0x56 && p[10] == 0x78 && p[11] == 0x50 && p[12] == 0xc3,
      "payload and little-endian 50000 us delay");
    check(crc16(p.data(), p.size() - 2) == DXL_MAKEWORD(p[p.size() - 2], p.back()), "TX CRC");
    port.response(true);
    check(
      group.rxPacket() == COMM_SUCCESS && group.getData(1, 700, 2) == 0x1234,
      "bundled response data");
    check(group.txReadAfterWrite(100000) == COMM_SUCCESS, "large delay transmit");
    check(port.sent.back()[11] == 0xff && port.sent.back()[12] == 0xff, "delay saturation");
    check(group.rxPacket() == COMM_RX_TIMEOUT, "missing response timeout");
    check(!group.isAvailable(1, 700, 2), "timeout must invalidate previous data");
    check(!group.changeParam(2, data), "unconfigured ID rejection");
    port.response(true);port.rx.back() ^= 1;
    check(group.rxPacket() == COMM_RX_CORRUPT, "bad CRC rejection");
    check(!group.isAvailable(1, 700, 2), "corrupt response must invalidate previous data");
    group.clearParam();
    check(group.txReadAfterWrite(0) == COMM_NOT_AVAILABLE, "unconfigured transmit rejection");
    uint8_t duplicates[2] = {1, 1};
    check(
      group.configureRead(duplicates, 2, 700, 2) == COMM_NOT_AVAILABLE,
      "duplicate configuration ID rejection");
    check(group.configureRead(&id, 1, 700, 2) == COMM_SUCCESS, "read configuration");
    port.ack_error = 4;
    check(group.configureWrite(&id, 1, 600, 2) == COMM_DEVICE_REJECTED, "device rejection");
    uint8_t error = 0;
    check(group.getError(id, &error) && error == 4, "device error diagnostics");
    check(group.txWrite() == COMM_NOT_AVAILABLE, "reject writes after rejected ACK");
    port.ack_error = 0x80;
    check(group.configureWrite(&id, 1, 600, 2) == COMM_SUCCESS, "alert alone accepts write");
    port.drop_ack = true;
    check(group.configureWrite(&id, 1, 600, 4) == COMM_RX_TIMEOUT, "reconfigure ACK lost");
    const auto tx_count = port.sent.size();
    check(!group.addParam(id, data) && group.txWrite() == COMM_NOT_AVAILABLE &&
      group.txReadAfterWrite(0) == COMM_NOT_AVAILABLE && port.sent.size() == tx_count,
      "failed reconfiguration must block writes");
    port.drop_ack = false;
    port.ack_error = 0;
    check(group.configureWrite(&id, 1, 600, 2) == COMM_SUCCESS, "can recover configuration");
    group.removeParam(id);
    check(group.txRxRead() == COMM_NOT_AVAILABLE && group.txWrite() == COMM_NOT_AVAILABLE,
      "membership change requires configuration");
    const auto before = port.sent.size();
    check(group.configureRead(&id, 1, 700, 1013) == COMM_TX_ERROR &&
      group.configureRead(&id, 1, 65535, 2) == COMM_TX_ERROR &&
      port.sent.size() == before, "over-limit read or address rejected locally");
    check(group.configureRead(&id, 1, 0, 1012) == COMM_SUCCESS, "maximum reply supported");
    uint8_t pair[] = {1, 2};
    port.ack_ids = {1, 2};
    check(group.configureRead(pair, 2, 700, 2) == COMM_SUCCESS, "two-slot configuration");
    for (const std::vector<uint8_t> &bad : std::vector<std::vector<uint8_t>>{
        {1, 1}, {2, 1}, {1}, {1, 2, 3}}) {
      port.response(true);
      check(group.rxPacket() == COMM_SUCCESS, "fresh two-slot sample");
      port.bundle(bad, true);
      check(group.rxPacket() == COMM_RX_CORRUPT && !group.isAvailable(1, 700, 2) &&
        !group.isAvailable(2, 700, 2) && !group.getError(1, &error),
        "reject the entire mismatched bundle");
    }
#if defined(__linux__) || defined(__APPLE__)
    using Port = std::unique_ptr<dynamixel::PortHandler>;
    for (const char *uri : {"dynamixel-hub:127.0.0.1:5001",
                            "dynamixel-hub-tcp:127.0.0.1:5001",
                            "dynamixel-hub-udp:127.0.0.1:5001"}) {
      Port bridge(dynamixel::PortHandler::getPortHandler(uri));
      check(dynamic_cast<dynamixel::PortHandlerDynamixelHubBridge *>(bridge.get()) != nullptr,
        "DYNAMIXEL HUB bridge URI");
    }
    Port service(dynamixel::PortHandler::getPortHandler("dynamixel-hub-svc:127.0.0.1:5008"));
    check(dynamic_cast<dynamixel::PortHandlerDynamixelHubService *>(service.get()) != nullptr,
      "DYNAMIXEL HUB service URI");
    for (const char *name : {"dynamixel-hub-udpX:127.0.0.1:5001", "dynamixel-hub-svc", "/dev/ttyUSB0"}) {
      Port serial(dynamixel::PortHandler::getPortHandler(name));
      check(!dynamic_cast<dynamixel::PortHandlerDynamixelHubBridge *>(serial.get()) &&
        !dynamic_cast<dynamixel::PortHandlerDynamixelHubService *>(serial.get()),
        "only complete DYNAMIXEL HUB prefixes select a network port");
    }
    dynamixel::PortHandlerDynamixelHubBridge endpoint("dynamixel-hub-udp:127.0.0.1:5010");
    check(endpoint.openPort(), "custom numeric UDP port");
    check(endpoint.setLocalBaudRate(4000000) && !endpoint.setLocalBaudRate(12345) &&
      endpoint.getBaudRate() == 4000000, "local timing with validated rate");
    for (const char *suffix : {"5001trailing", "+5001", " 5001", "0", "65536", ""}) {
      const auto name = std::string("dynamixel-hub-udp:127.0.0.1:") + suffix;
      endpoint.setPortName(name.c_str());
      check(!endpoint.openPort() && endpoint.getSocketFd() < 0, "invalid URI closes old route");
    }
#endif
    std::cout <<
      "PASS: native config/RAW packet, single TX, payload/delay/CRC, response and corrupt CRC\n";
  } catch (const std::exception & e) {
    std::cerr << e.what() << '\n';return 1;
  }
}
