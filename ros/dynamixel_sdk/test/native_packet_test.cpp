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
  uint8_t ack_error = 0;
  bool drop_ack = false;
  std::vector<uint8_t> ack_ids{1};
  MemoryPort() {is_using_ = false;}
  bool openPort() override {return true;}
  void closePort() override {}
  void clearPort() override {rx.clear();}
  void setPortName(const char *) override {}
  char * getPortName() override {static char name[] = "memory"; return name;}
  bool setBaudRate(int) override {return true;}
  int getBaudRate() override {return 6000000;}
  int getBytesAvailable() override {return rx.size();}
  void setPacketTimeout(uint16_t) override {}
  void setPacketTimeout(double) override {}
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
int main()
{
  try {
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
    dynamixel::GroupFastSyncRead fast(&port, ph, 700, 2);
    check(fast.addParam(1) && fast.addParam(2), "fast slot configuration");
    for (const std::vector<uint8_t> &bad : std::vector<std::vector<uint8_t>>{
        {1, 1}, {2, 1}, {1}, {1, 2, 3}}) {
      port.bundle({1, 2}, true);
      check(fast.rxPacket() == COMM_SUCCESS && fast.getData(2, 700, 2) == 0x1234,
        "fresh fast sample");
      port.bundle(bad, true);
      check(fast.rxPacket() == COMM_RX_CORRUPT && !fast.isAvailable(1, 700, 2) &&
        !fast.getError(2, &error), "discard entire fast sample");
    }
    port.bundle({1, 2}, true);
    check(fast.rxPacket() == COMM_SUCCESS, "recover on next fast sample");
    fast.removeParam(1);
    check(!fast.isAvailable(2, 700, 2), "membership change invalidates prior sample");
    check(fast.txPacket() == COMM_SUCCESS && port.sent.back()[12] == 2, "rebuilt fast ID list");
    port.bundle({2}, true);
    check(fast.rxPacket() == COMM_SUCCESS, "read after removing first slot");
    dynamixel::GroupFastSyncRead oversized(&port, ph, 0, 1013);
    const size_t previous = port.sent.size();
    check(oversized.addParam(1) && oversized.txPacket() == COMM_TX_ERROR &&
      port.sent.size() == previous, "reject oversized fast group before sending");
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
