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


#include <dynamixel_sdk/rx_failure_capture.h>
int main() {
 try {
  MemoryPort port, other; auto * ph=dynamixel::Protocol2PacketHandler::getInstance();
  uint8_t packet[1024]={}; dynamixel::RxFailureCapture capture; capture.port=&port;
  ph->rxPacket(&port,packet,true); check(capture.snapshot.sequence==0,"default no capture");
  {
   dynamixel::ScopedRxFailureCapture scope(&capture);
   check(ph->rxPacket(&other,packet,true)==COMM_RX_TIMEOUT && capture.snapshot.sequence==0,"bound port isolation");
   ph->rxPacket(&port,packet,true);check(capture.snapshot.sequence==1 && capture.snapshot.received_bytes==0,"empty failure");
   ph->rxPacket(&port,packet,true);check(capture.snapshot.sequence==1,"repeat does not overwrite evidence");
   port.response(true);port.rx.resize(10);ph->rxPacket(&port,packet,true);
   check(capture.snapshot.sequence==2 && capture.snapshot.received_bytes==10 && capture.snapshot.stored_bytes==10,"changed failure records actual extent");
   port.response(true);check(ph->rxPacket(&port,packet,true)==COMM_SUCCESS && !capture.current_failure,"success clears episode");
   ph->rxPacket(&port,packet,true);check(capture.snapshot.sequence==3,"next episode rearms");
   dynamixel::RxFailureCapture inner;inner.port=&port;
   {dynamixel::ScopedRxFailureCapture nested(&inner);ph->rxPacket(&port,packet,true);check(inner.snapshot.sequence==1,"nested sink");}
   port.response(true);ph->rxPacket(&port,packet,true);ph->rxPacket(&port,packet,true);check(capture.snapshot.sequence==4,"scope restores previous sink");
  }
  ph->rxPacket(&port,packet,true);check(capture.snapshot.sequence==4,"scope exit disables sink");
  dynamixel::RxFailureCapture bounded;
  uint8_t large[320]; for (unsigned i=0;i<320;++i) large[i]=static_cast<uint8_t>(i);
  bounded.observe(large,320,500,COMM_RX_CORRUPT,true);
  check(bounded.snapshot.received_bytes==320 && bounded.snapshot.stored_bytes==256,
        "raw length retained, copy capped at 256 bytes");
  check(std::memcmp(bounded.snapshot.bytes,large,256)==0,"bounded bytes intact");
  const auto retained=bounded.snapshot;
  bounded.observe(large,320,500,COMM_SUCCESS,true);
  const auto & current = bounded.snapshot;
  check(!bounded.current_failure && current.sequence == retained.sequence &&
        current.result == retained.result && current.received_bytes == retained.received_bytes &&
        current.parser_wait_target == retained.parser_wait_target &&
        current.stored_bytes == retained.stored_bytes && current.skip_stuffing == retained.skip_stuffing &&
        std::memcmp(current.bytes, retained.bytes, sizeof retained.bytes) == 0,
        "successful read retains snapshot without copy");
  dynamixel::RxFailureCapture first, second;
  first.port = &port;
  second.port = &other;
  {
    dynamixel::ScopedRxFailureCapture outer(&first);
    dynamixel::ScopedRxFailureCapture inner(&second);
    ph->rxPacket(&port, packet, true);
    check(first.snapshot.sequence == 1 && second.snapshot.sequence == 0,
      "a capture on another port leaves the first scope active");
    ph->rxPacket(&other, packet, true);
    check(second.snapshot.sequence == 1, "the second port captures its own failure");
  }
  check(port.sent.empty() && other.sent.empty(),"zero additional TX");
  std::cout<<"PASS: scoped capture, port isolation, bounded episode, success rearm, raw extent, no TX\n";
 }catch(const std::exception&e){std::cerr<<e.what()<<"\n";return 1;}
}
