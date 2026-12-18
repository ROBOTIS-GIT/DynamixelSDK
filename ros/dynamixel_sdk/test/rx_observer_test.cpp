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
#include <algorithm>
#include <iostream>
#include <stdexcept>
#include <vector>
#include <dynamixel_sdk/rx_packet_observer.h>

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
  MemoryPort() {is_using_ = false;}
  bool openPort() override {return true;}
  void closePort() override {}
  void clearPort() override {rx.clear();}
  void setPortName(const char *) override {}
  char * getPortName() override {static char name[] = "memory"; return name;}
  bool setBaudRate(int) override {return true;}
  int getBaudRate() override {return 6000000;}
  int getBytesAvailable() override {return static_cast<int>(rx.size());}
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
  void response(bool data)
  {
    rx = {0xff, 0xff, 0xfd, 0, 0xfe, static_cast<uint8_t>(data ? 7 : 5), 0, 0x55, 0, 1};
    if (data) {
      rx.push_back(0x34);
      rx.push_back(0x12);
    }
    auto crc = crc16(rx.data(), rx.size());
    rx.push_back(DXL_LOBYTE(crc));
    rx.push_back(DXL_HIBYTE(crc));
  }
  int writePort(uint8_t * p, int n) override
  {
    sent.emplace_back(p, p + n);
    if (n > 8 && p[7] == 0x70 && (p[8] == 0x82 || p[8] == 0x83)) {response(false);}
    return n;
  }
};

struct Evidence
{
  unsigned calls;
  uint16_t bytes;
  uint16_t expected;
  int result;
  bool skip;
  uint8_t id;
};

Evidence evidence{0, 0, 0, 123, false, 255};

void observe(dynamixel::PortHandler *, const uint8_t *packet, uint16_t received,
             uint16_t expected, int result, bool skip) noexcept
{
  const uint8_t id = result == COMM_SUCCESS && received > 4 ? packet[4] : 255;
  evidence = {evidence.calls + 1, received, expected, result, skip, id};
}

int main()
{
  try {
    MemoryPort port;
    auto *ph=dynamixel::Protocol2PacketHandler::getInstance();
    uint8_t packet[1024]={};
    port.response(true);
    check(ph->rxPacket(&port,packet,true)==COMM_SUCCESS && evidence.calls==0,"default observer disabled");
    dynamixel::setRxPacketObserver(observe);
    port.response(true);
    check(ph->rxPacket(&port,packet,true)==COMM_SUCCESS,"valid response");
    check(evidence.calls==1 && evidence.bytes==14 && evidence.expected==14 && evidence.result==0 && evidence.id==254 && evidence.skip,"valid byte extent and result");
    port.response(true);port.rx.back()^=1;
    check(ph->rxPacket(&port,packet,true)==COMM_RX_CORRUPT && evidence.result==COMM_RX_CORRUPT && evidence.id==255,"CRC failure cannot identify a trusted ID");
    port.response(true);port.rx.resize(10);
    check(ph->rxPacket(&port,packet,true)==COMM_RX_CORRUPT && evidence.bytes==10 && evidence.expected==11 && evidence.id==255,"partial response actual byte extent");
    check(ph->rxPacket(&port,packet,true)==COMM_RX_TIMEOUT && evidence.bytes==0 && evidence.id==255,"timeout has no trusted ID");
    const auto calls=evidence.calls;
    dynamixel::setRxPacketObserver(nullptr);
    port.response(true);check(ph->rxPacket(&port,packet,true)==0 && evidence.calls==calls,"disable observer");
    check(port.sent.empty(),"observer issued no transmit requests");
    std::cout<<"PASS: default OFF, accepted CRC, bad CRC, truncated response, timeout, disable, zero extra TX\n";
  } catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}
}
