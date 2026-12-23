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

#ifndef DYNAMIXEL_SDK_INCLUDE_DYNAMIXEL_SDK_PORT_HANDLER_DYNAMIXEL_HUB_H_
#define DYNAMIXEL_SDK_INCLUDE_DYNAMIXEL_SDK_PORT_HANDLER_DYNAMIXEL_HUB_H_

#include <stdint.h>

#include <string>

#include "port_handler.h"

namespace dynamixel
{

namespace dynamixel_hub
{
constexpr char kServicePrefix[] = "dynamixel-hub-svc:";
constexpr char kTcpPrefix[] = "dynamixel-hub-tcp:";
constexpr char kUdpPrefix[] = "dynamixel-hub-udp:";
constexpr char kDefaultPrefix[] = "dynamixel-hub:";  // TCP bridge
}

class WINDECLSPEC PortHandlerDynamixelHubService : public PortHandler
{
 public:
  explicit PortHandlerDynamixelHubService(const char *port_name);
  virtual ~PortHandlerDynamixelHubService();
  PortHandlerDynamixelHubService(const PortHandlerDynamixelHubService &) = delete;
  PortHandlerDynamixelHubService &operator=(const PortHandlerDynamixelHubService &) = delete;

  bool openPort() override;
  void closePort() override;
  void clearPort() override;
  void setPortName(const char *port_name) override;
  char *getPortName() override;
  bool setBaudRate(const int baudrate) override;
  int getBaudRate() override;
  int getBytesAvailable() override;
  int readPort(uint8_t *packet, int length) override;
  int writePort(uint8_t *packet, int length) override;
  int getSocketFd() const;
  void setPacketTimeout(uint16_t packet_length) override;
  void setPacketTimeout(double msec) override;
  bool isPacketTimeout() override;

 private:
  bool parsePortName(const char *port_name);
  int fillRecvBuffer();
  double getCurrentTimeMs() const;

  int socket_fd_;
  int baudrate_;
  char port_name_[200]{};
  std::string target_ip_;
  uint16_t target_port_;
  double packet_start_ms_;
  double packet_timeout_ms_;
  double tx_time_per_byte_ms_;
  uint8_t recv_buf_[4096]{};
  int recv_len_;
  int recv_pos_;
};

class WINDECLSPEC PortHandlerDynamixelHubBridge : public PortHandler
{
 public:
  explicit PortHandlerDynamixelHubBridge(const char *port_name);
  virtual ~PortHandlerDynamixelHubBridge();
  PortHandlerDynamixelHubBridge(const PortHandlerDynamixelHubBridge &) = delete;
  PortHandlerDynamixelHubBridge &operator=(const PortHandlerDynamixelHubBridge &) = delete;

  bool openPort() override;
  void closePort() override;
  void clearPort() override;
  void setPortName(const char *port_name) override;
  char *getPortName() override;
  // Best effort. Success confirms local timing even if the HUB cannot confirm its setting.
  bool setBaudRate(const int baudrate) override;
  // Local timing only. Baud changes are rejected while a request is pending.
  bool setLocalBaudRate(int baudrate);
  // Read the configured rate. The C5 UART may still be applying it.
  bool readRemoteBaudRate(uint8_t service_id, int *baudrate);
  // Verify the HUB setting before updating local timing. Channel 6 additionally
  // requires C5's applied rate and a clear pending flag. Reconfigure Optimized
  // Sync after a channel change, even if its write ACK was lost.
  bool setVerifiedBaudRate(uint8_t service_id, int baudrate);
  int getBaudRate() override;
  int getBytesAvailable() override;
  int readPort(uint8_t *packet, int length) override;
  int writePort(uint8_t *packet, int length) override;
  // Linux UDP only. Zero disables busy polling. Reapply after reopening the socket.
  bool setBusyPollUsec(int usec);
  bool enableRxTimestamps();
  // CLOCK_REALTIME stamp of the datagram most recently copied to a caller.
  int64_t lastReadTimestampNs() const {return last_read_stamp_ns_;}
  int getSocketFd() const;
  void setPacketTimeout(uint16_t packet_length) override;
  void setPacketTimeout(double msec) override;
  bool isPacketTimeout() override;

 private:
  enum Transport : uint8_t {
    TRANSPORT_TCP = 0,
    TRANSPORT_UDP = 1
  };

  struct ChannelSetting
  {
    uint8_t channel;
    uint8_t baud_index;
    bool applied;
  };

  bool parsePortName(const char *port_name);
  void applyLocalBaudRate(int baudrate);
  bool ensureRemoteBaudRate(uint8_t service_id, int baudrate);
  bool readChannelSetting(PortHandlerDynamixelHubService &service, uint8_t service_id,
                          ChannelSetting &setting) const;
  int fillUdpRecvBuffer();
  double getCurrentTimeMs() const;

  int socket_fd_;
  Transport transport_;
  bool timestamp_rx_ = false;
  int64_t datagram_stamp_ns_ = 0;
  int64_t last_read_stamp_ns_ = 0;
  int baudrate_;
  char port_name_[200]{};
  std::string target_ip_;
  uint16_t target_port_;
  uint8_t service_id_;
  double packet_start_ms_;
  double packet_timeout_ms_;
  double tx_time_per_byte_ms_;
  uint8_t recv_buf_[4096]{};
  int recv_len_;
  int recv_pos_;
};

}  // namespace dynamixel

#endif  // DYNAMIXEL_SDK_INCLUDE_DYNAMIXEL_SDK_PORT_HANDLER_DYNAMIXEL_HUB_H_
