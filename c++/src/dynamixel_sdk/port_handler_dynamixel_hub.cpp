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

#if defined(__linux__) || defined(__APPLE__)

#include "port_handler_dynamixel_hub.h"
#include <chrono>

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include "packet_handler.h"

#define DYNAMIXEL_HUB_SERVICE_PORT       5008
#define DYNAMIXEL_HUB_BRIDGE_BASE_PORT   5001
#define DYNAMIXEL_HUB_DEFAULT_SERVICE_ID 200
#define DYNAMIXEL_HUB_SERVICE_TIMEOUT_MARGIN_MS 10.0
#define DYNAMIXEL_HUB_BRIDGE_TIMEOUT_MARGIN_MS  10.0

using ConnectClock = std::chrono::steady_clock;
static constexpr auto kConnectRetry = std::chrono::milliseconds(1000);

using namespace dynamixel;

static bool splitIpPort(const char *prefix, const char *port_name,
                        std::string *ip, uint16_t *port)
{
  const size_t prefix_len = strlen(prefix);
  if (strncmp(port_name, prefix, prefix_len) != 0) {
    return false;
  }

  const char *rest = port_name + prefix_len;
  const char *colon = strrchr(rest, ':');
  if (colon == NULL || colon == rest) {
    return false;
  }

  unsigned parsed_port = 0;
  for (const char *digit = colon + 1; *digit; ++digit) {
    if (*digit < '0' || *digit > '9') return false;
    parsed_port = parsed_port * 10 + static_cast<unsigned>(*digit - '0');
    if (parsed_port > 65535) return false;
  }
  if (parsed_port == 0) return false;

  ip->assign(rest, colon - rest);
  *port = static_cast<uint16_t>(parsed_port);
  return true;
}

static double nowMs()
{
  using namespace std::chrono;
  return duration<double, std::milli>(steady_clock::now().time_since_epoch()).count();
}

// A blocking connect can outlive the entire retry window. Spend only the
// remaining time on each TCP attempt, including after an interrupted poll.
static bool finishConnect(int fd, ConnectClock::time_point deadline)
{
  pollfd pfd{fd, POLLOUT, 0};
  for (;;) {
    const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - ConnectClock::now());
    if (remaining.count() <= 0) return false;
    const int result = poll(&pfd, 1, static_cast<int>(remaining.count()));
    if (result < 0 && errno == EINTR) continue;
    if (result <= 0 || !(pfd.revents & POLLOUT)) return false;

    int error = 0;
    socklen_t len = sizeof(error);
    return getsockopt(fd, SOL_SOCKET, SO_ERROR, &error, &len) == 0 && error == 0;
  }
}

static int createConnectedSocket(int type, const std::string &ip, uint16_t port,
                                 ConnectClock::time_point deadline = {})
{
  int fd = socket(AF_INET, type, 0);
  if (fd < 0) return -1;

#ifdef SO_NOSIGPIPE
  if (type == SOCK_STREAM) {
    int one = 1;
    setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
  }
#endif

  struct sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(port);
  if (inet_pton(AF_INET, ip.c_str(), &addr.sin_addr) != 1) {
    close(fd);
    return -1;
  }
  const int flags = fcntl(fd, F_GETFL, 0);
  if (flags < 0 || fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0) {
    close(fd);
    return -1;
  }
  if (connect(fd, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) < 0 &&
      !(type == SOCK_STREAM && errno == EINPROGRESS && finishConnect(fd, deadline))) {
    close(fd);
    return -1;
  }
  return fd;
}

// Both recv and timestamped recvmsg use the same nonblocking error contract.
static int receiveResult(ssize_t n)
{
  if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR))
    return 0;
  return static_cast<int>(n);
}

static ssize_t sendNoSigpipe(int fd, const uint8_t *packet, size_t length)
{
#ifdef MSG_NOSIGNAL
  return send(fd, packet, length, MSG_NOSIGNAL);
#else
  return send(fd, packet, length, 0);
#endif
}

static void closeTcpAbortive(int fd)
{
  struct linger linger_opt{};
  linger_opt.l_onoff = 1;
  linger_opt.l_linger = 0;
  (void)setsockopt(fd, SOL_SOCKET, SO_LINGER, &linger_opt, sizeof(linger_opt));
  (void)shutdown(fd, SHUT_RDWR);
  (void)close(fd);
}

PortHandlerDynamixelHubService::PortHandlerDynamixelHubService(const char *port_name)
    : socket_fd_(-1),
      baudrate_(1000000),
      target_port_(DYNAMIXEL_HUB_SERVICE_PORT),
      packet_start_ms_(0.0),
      packet_timeout_ms_(0.0),
      tx_time_per_byte_ms_(0.01),
      recv_len_(0),
      recv_pos_(0)
{
  is_using_ = false;
  PortHandlerDynamixelHubService::setPortName(port_name);
}

PortHandlerDynamixelHubService::~PortHandlerDynamixelHubService()
{
  PortHandlerDynamixelHubService::closePort();
}

bool PortHandlerDynamixelHubService::parsePortName(const char *port_name)
{
  std::string ip;
  uint16_t port = 0;
  if (!splitIpPort(dynamixel_hub::kServicePrefix, port_name, &ip, &port)) {
    return false;
  }
  target_ip_ = ip;
  target_port_ = port;
  return true;
}

bool PortHandlerDynamixelHubService::openPort()
{
  closePort();
  if (!parsePortName(port_name_)) {
    return false;
  }

  socket_fd_ = createConnectedSocket(SOCK_DGRAM, target_ip_, target_port_);
  if (socket_fd_ < 0) {
    return false;
  }

  clearPort();
  return true;
}

void PortHandlerDynamixelHubService::closePort()
{
  resetOptimizedSync();
  if (socket_fd_ >= 0) {
    close(socket_fd_);
    socket_fd_ = -1;
  }
  recv_len_ = recv_pos_ = 0;
}

void PortHandlerDynamixelHubService::clearPort()
{
  if (socket_fd_ < 0) return;
  uint8_t trash[512];
  while (recv(socket_fd_, trash, sizeof(trash), MSG_DONTWAIT) > 0) {}
  recv_len_ = 0;
  recv_pos_ = 0;
}

void PortHandlerDynamixelHubService::setPortName(const char *port_name)
{
  if (port_name == nullptr || strlen(port_name) >= sizeof(port_name_)) {
    port_name_[0] = '\0';
    return;
  }
  memmove(port_name_, port_name, strlen(port_name) + 1);
}

char *PortHandlerDynamixelHubService::getPortName()
{
  return port_name_;
}

bool PortHandlerDynamixelHubService::setBaudRate(const int baudrate)
{
  baudrate_ = baudrate;
  tx_time_per_byte_ms_ = (baudrate > 0) ? (10.0 * 1000.0 / baudrate) : 0.0;
  return true;
}

int PortHandlerDynamixelHubService::getBaudRate()
{
  return baudrate_;
}

int PortHandlerDynamixelHubService::fillRecvBuffer()
{
  if (socket_fd_ < 0) return 0;
  if (recv_pos_ < recv_len_) return recv_len_ - recv_pos_;

  const int n = receiveResult(recv(socket_fd_, recv_buf_, sizeof(recv_buf_), MSG_DONTWAIT));
  if (n <= 0) return n;
  recv_len_ = n;
  recv_pos_ = 0;
  return n;
}

int PortHandlerDynamixelHubService::getBytesAvailable()
{
  fillRecvBuffer();
  return recv_len_ - recv_pos_;
}

int PortHandlerDynamixelHubService::readPort(uint8_t *packet, int length)
{
  if (packet == NULL || length <= 0) return 0;
  const int avail = fillRecvBuffer();
  if (avail <= 0) return avail;
  if (length > avail) length = avail;
  memcpy(packet, &recv_buf_[recv_pos_], static_cast<size_t>(length));
  recv_pos_ += length;
  if (recv_pos_ >= recv_len_) {
    recv_pos_ = 0;
    recv_len_ = 0;
  }
  return length;
}

int PortHandlerDynamixelHubService::writePort(uint8_t *packet, int length)
{
  if (socket_fd_ < 0 || packet == NULL || length <= 0) return -1;
  ssize_t n = sendNoSigpipe(socket_fd_, packet, static_cast<size_t>(length));
  return (n >= 0) ? static_cast<int>(n) : -1;
}

int PortHandlerDynamixelHubService::getSocketFd() const
{
  return socket_fd_;
}

double PortHandlerDynamixelHubService::getCurrentTimeMs() const
{
  return nowMs();
}

void PortHandlerDynamixelHubService::setPacketTimeout(uint16_t packet_length)
{
  packet_start_ms_ = getCurrentTimeMs();
  packet_timeout_ms_ = tx_time_per_byte_ms_ * packet_length +
                       DYNAMIXEL_HUB_SERVICE_TIMEOUT_MARGIN_MS;
}

void PortHandlerDynamixelHubService::setPacketTimeout(double msec)
{
  packet_start_ms_ = getCurrentTimeMs();
  packet_timeout_ms_ = msec;
}

bool PortHandlerDynamixelHubService::isPacketTimeout()
{
  if (packet_timeout_ms_ <= 0.0) return false;
  return (getCurrentTimeMs() - packet_start_ms_) > packet_timeout_ms_;
}

PortHandlerDynamixelHubBridge::PortHandlerDynamixelHubBridge(const char *port_name)
    : socket_fd_(-1),
      transport_(TRANSPORT_TCP),
      baudrate_(1000000),
      target_port_(DYNAMIXEL_HUB_BRIDGE_BASE_PORT),
      service_id_(DYNAMIXEL_HUB_DEFAULT_SERVICE_ID),
      packet_start_ms_(0.0),
      packet_timeout_ms_(0.0),
      tx_time_per_byte_ms_(0.01),
      recv_len_(0),
      recv_pos_(0)
{
  is_using_ = false;
  PortHandlerDynamixelHubBridge::setPortName(port_name);
}

PortHandlerDynamixelHubBridge::~PortHandlerDynamixelHubBridge()
{
  PortHandlerDynamixelHubBridge::closePort();
}

bool PortHandlerDynamixelHubBridge::parsePortName(const char *port_name)
{
  std::string ip;
  uint16_t port = 0;
  if (splitIpPort(dynamixel_hub::kTcpPrefix, port_name, &ip, &port) ||
      splitIpPort(dynamixel_hub::kDefaultPrefix, port_name, &ip, &port)) {
    transport_ = TRANSPORT_TCP;
  } else if (splitIpPort(dynamixel_hub::kUdpPrefix, port_name, &ip, &port)) {
    transport_ = TRANSPORT_UDP;
  } else {
    return false;
  }

  target_ip_ = ip;
  target_port_ = port;
  return true;
}

bool PortHandlerDynamixelHubBridge::openPort()
{
  closePort();
  if (!parsePortName(port_name_)) {
    return false;
  }

  if (transport_ == TRANSPORT_TCP) {
    const auto deadline = ConnectClock::now() + kConnectRetry;
    do {
      socket_fd_ = createConnectedSocket(SOCK_STREAM, target_ip_, target_port_, deadline);
      if (socket_fd_ >= 0) {
        break;
      }
      if (ConnectClock::now() + std::chrono::milliseconds(1) >= deadline) break;
      usleep(1000);
    } while (ConnectClock::now() < deadline);
  } else {
    socket_fd_ = createConnectedSocket(SOCK_DGRAM, target_ip_, target_port_);
  }
  if (socket_fd_ < 0) {
    return false;
  }

  if (transport_ == TRANSPORT_TCP) {
    int one = 1;
    setsockopt(socket_fd_, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
  }
  clearPort();
  return true;
}

void PortHandlerDynamixelHubBridge::closePort()
{
  resetOptimizedSync();
  timestamp_rx_ = false;
  last_read_stamp_ns_ = 0;
  if (socket_fd_ >= 0) {
    if (transport_ == TRANSPORT_TCP) {
      closeTcpAbortive(socket_fd_);
    } else {
      close(socket_fd_);
    }
    socket_fd_ = -1;
  }
  recv_len_ = 0;
  recv_pos_ = 0;
}

void PortHandlerDynamixelHubBridge::clearPort()
{
  last_read_stamp_ns_ = 0;
  if (socket_fd_ < 0) return;
  uint8_t trash[512];
  while (recv(socket_fd_, trash, sizeof(trash), MSG_DONTWAIT) > 0) {}
  recv_len_ = 0;
  recv_pos_ = 0;
}

void PortHandlerDynamixelHubBridge::setPortName(const char *port_name)
{
  if (port_name == nullptr || strlen(port_name) >= sizeof(port_name_)) {
    port_name_[0] = '\0';
    return;
  }
  memmove(port_name_, port_name, strlen(port_name) + 1);
}

char *PortHandlerDynamixelHubBridge::getPortName()
{
  return port_name_;
}

static const int channel_baudrates[] = {
  9600, 57600, 115200, 1000000, 2000000, 3000000, 4000000, 4500000, 6000000
};
static constexpr unsigned baud_count = sizeof(channel_baudrates) / sizeof(channel_baudrates[0]);

static int baudIndex(int baudrate)
{
  for (unsigned i = 0; i < baud_count; ++i) {
    if (channel_baudrates[i] == baudrate) return static_cast<int>(i);
  }
  return -1;
}

bool PortHandlerDynamixelHubBridge::setLocalBaudRate(int baudrate)
{
  if (baudIndex(baudrate) < 0) return false;
  OptimizedSyncAccess access(this);
  if (!access || is_using_) return false;
  applyLocalBaudRate(baudrate);
  return true;
}

void PortHandlerDynamixelHubBridge::applyLocalBaudRate(int baudrate)
{
  baudrate_ = baudrate;
  tx_time_per_byte_ms_ = 10.0 * 1000.0 / baudrate;
}

bool PortHandlerDynamixelHubBridge::readChannelSetting(
  PortHandlerDynamixelHubService &service, uint8_t service_id, ChannelSetting &setting) const
{
  uint8_t config[26];
  uint8_t error = 0;
  PacketHandler *ph = PacketHandler::getPacketHandler(2.0);
  if (ph->readTxRx(&service, service_id, 34, sizeof(config), config, &error) != COMM_SUCCESS ||
      error != 0) return false;

  uint8_t match = 0;
  for (uint8_t i = 0; i < 6; ++i) {
    if (config[i] != static_cast<uint8_t>(transport_) ||
        DXL_MAKEWORD(config[6 + 2 * i], config[7 + 2 * i]) != target_port_) continue;
    if (match != 0) return false;
    match = i + 1;
  }
  if (match == 0 || config[20 + match - 1] >= baud_count) return false;
  setting = {match, config[20 + match - 1]};
  return true;
}

bool PortHandlerDynamixelHubBridge::readRemoteBaudRate(uint8_t service_id, int *baudrate)
{
  if (socket_fd_ < 0 || service_id > MAX_ID || !baudrate) return false;
  const std::string name = dynamixel_hub::kServicePrefix + target_ip_ + ":" + std::to_string(DYNAMIXEL_HUB_SERVICE_PORT);
  PortHandlerDynamixelHubService service(name.c_str());
  ChannelSetting setting{};
  if (!service.openPort() || !readChannelSetting(service, service_id, setting))
    return false;
  *baudrate = channel_baudrates[setting.baud_index];
  return true;
}

bool PortHandlerDynamixelHubBridge::setVerifiedBaudRate(uint8_t service_id, int baudrate)
{
  OptimizedSyncAccess access(this);
  if (!access || is_using_ || !ensureRemoteBaudRate(service_id, baudrate)) return false;
  applyLocalBaudRate(baudrate);
  return true;
}

bool PortHandlerDynamixelHubBridge::ensureRemoteBaudRate(uint8_t service_id, int baudrate)
{
  const int wanted = service_id <= MAX_ID ? baudIndex(baudrate) : -1;
  if (socket_fd_ < 0 || wanted < 0) return false;
  const std::string name = dynamixel_hub::kServicePrefix + target_ip_ + ":" + std::to_string(DYNAMIXEL_HUB_SERVICE_PORT);
  PortHandlerDynamixelHubService service(name.c_str());
  ChannelSetting setting{};
  if (!service.openPort() || !readChannelSetting(service, service_id, setting))
    return false;
  // Firmware version 1 ships with two layouts. Identify the bridge before writing.
  PacketHandler *ph = PacketHandler::getPacketHandler(2.0);
  uint8_t layout = 0, error = 0;
  if (ph->read1ByteTxRx(&service, service_id, 768, &layout, &error) != COMM_SUCCESS ||
      error != 0 || (layout != 1 && layout != 2)) return false;

  if (setting.baud_index != wanted) {
    // Once the write leaves this host the old slot order is unsafe, even
    // when the new baud rate cannot be confirmed.
    resetOptimizedSync();
    ChannelSetting verified{};
    if (ph->write1ByteTxRx(&service, service_id, 54 + setting.channel - 1, wanted, &error) != COMM_SUCCESS ||
        error != 0 || !readChannelSetting(service, service_id, verified) ||
        verified.channel != setting.channel || verified.baud_index != wanted) return false;
  }

  // Layout 1 reports applied baud and pending only for the C5 link.
  // Layout 2 reports all six applied indices (60..65) and a pending mask (66).
  if (layout == 1 && setting.channel != 6) return true;
  const unsigned slot = setting.channel - 1;
  const bool legacy = layout == 1;
  for (unsigned attempt = 0; attempt < 3; ++attempt) {
    uint8_t state[13];
    if (ph->readTxRx(&service, service_id, legacy ? 59 : 54, legacy ? 3 : 13,
                     state, &error) != COMM_SUCCESS ||
        error != 0) return false;
    if (state[legacy ? 0 : slot] != wanted || (legacy && state[2] > 1)) return false;
    const bool pending = legacy ? state[2] != 0 : (state[12] & (1u << slot)) != 0;
    if (!pending && state[legacy ? 1 : 6 + slot] == wanted) return true;
    resetOptimizedSync();
    if (!pending) return false;
  }
  return false;
}

bool PortHandlerDynamixelHubBridge::setBaudRate(const int baudrate)
{
  // Success only confirms local packet timing.
  OptimizedSyncAccess access(this);
  if (!access || is_using_ || baudIndex(baudrate) < 0) return false;
  applyLocalBaudRate(baudrate);
  if (!ensureRemoteBaudRate(service_id_, baudrate)) {
    fprintf(stderr, "[PortHandlerDynamixelHubBridge] Local timing set to %d bps; remote baud unconfirmed for %s.\n",
            baudrate, port_name_);
  }
  return true;
}

int PortHandlerDynamixelHubBridge::getBaudRate()
{
  return baudrate_;
}

int PortHandlerDynamixelHubBridge::getBytesAvailable()
{
  if (socket_fd_ < 0) return 0;
  if (transport_ == TRANSPORT_UDP) {
    fillUdpRecvBuffer();
    return recv_len_ - recv_pos_;
  }
  int bytes_available = 0;
  ioctl(socket_fd_, FIONREAD, &bytes_available);
  return bytes_available;
}

int PortHandlerDynamixelHubBridge::readPort(uint8_t *packet, int length)
{
  if (socket_fd_ < 0 || packet == NULL || length <= 0) return -1;
  if (transport_ == TRANSPORT_UDP) {
    const int avail = fillUdpRecvBuffer();
    if (avail <= 0) return avail;
    if (length > avail) length = avail;
    memcpy(packet, &recv_buf_[recv_pos_], static_cast<size_t>(length));
    last_read_stamp_ns_ = datagram_stamp_ns_;
    recv_pos_ += length;
    if (recv_pos_ >= recv_len_) {
      recv_pos_ = 0;
      recv_len_ = 0;
    }
    return length;
  }
  const ssize_t n = recv(socket_fd_, packet, static_cast<size_t>(length), MSG_DONTWAIT);
  // A zero-length stream read is EOF. EAGAIN still means no bytes yet.
  if (n == 0) return -1;
  return receiveResult(n);
}

int PortHandlerDynamixelHubBridge::writePort(uint8_t *packet, int length)
{
  if (socket_fd_ < 0 || packet == NULL || length <= 0) return -1;
  ssize_t n = sendNoSigpipe(socket_fd_, packet, static_cast<size_t>(length));
  return (n >= 0) ? static_cast<int>(n) : -1;
}

bool PortHandlerDynamixelHubBridge::enableRxTimestamps()
{
#if defined(__linux__) && defined(SO_TIMESTAMPNS)
  const int on = 1;
  timestamp_rx_ = socket_fd_ >= 0 && transport_ == TRANSPORT_UDP &&
    setsockopt(socket_fd_, SOL_SOCKET, SO_TIMESTAMPNS, &on, sizeof(on)) == 0;
#endif
  return timestamp_rx_;
}

bool PortHandlerDynamixelHubBridge::setBusyPollUsec(int usec)
{
#if defined(__linux__) && defined(SO_BUSY_POLL)
  if (socket_fd_ < 0 || transport_ != TRANSPORT_UDP || usec < 0) {
    errno = EINVAL;
    return false;
  }
  return setsockopt(socket_fd_, SOL_SOCKET, SO_BUSY_POLL, &usec, sizeof(usec)) == 0;
#else
  (void)usec;
  errno = ENOTSUP;
  return false;
#endif
}

int PortHandlerDynamixelHubBridge::getSocketFd() const
{
  return socket_fd_;
}

double PortHandlerDynamixelHubBridge::getCurrentTimeMs() const
{
  return nowMs();
}

int PortHandlerDynamixelHubBridge::fillUdpRecvBuffer()
{
  if (recv_pos_ < recv_len_) return recv_len_ - recv_pos_;

  ssize_t n;
  datagram_stamp_ns_ = 0;
#if defined(__linux__) && defined(SO_TIMESTAMPNS)
  if (timestamp_rx_) {
    iovec data = {recv_buf_, sizeof(recv_buf_)};
    alignas(cmsghdr) char ancillary[CMSG_SPACE(sizeof(timespec))];
    msghdr msg = {};
    msg.msg_iov = &data;
    msg.msg_iovlen = 1;
    msg.msg_control = ancillary;
    msg.msg_controllen = sizeof(ancillary);
    n = recvmsg(socket_fd_, &msg, MSG_DONTWAIT);
    if (n > 0 && !(msg.msg_flags & MSG_CTRUNC)) {
      for (auto *hdr = CMSG_FIRSTHDR(&msg); hdr; hdr = CMSG_NXTHDR(&msg, hdr)) {
        if (hdr->cmsg_level == SOL_SOCKET && hdr->cmsg_type == SCM_TIMESTAMPNS &&
            hdr->cmsg_len >= CMSG_LEN(sizeof(timespec))) {
          timespec stamp{};
          memcpy(&stamp, CMSG_DATA(hdr), sizeof(stamp));
          datagram_stamp_ns_ = static_cast<int64_t>(stamp.tv_sec) * 1000000000 + stamp.tv_nsec;
          break;
        }
      }
    }
  } else
#endif
  {
    n = recv(socket_fd_, recv_buf_, sizeof(recv_buf_), MSG_DONTWAIT);
  }
  if (n <= 0) return receiveResult(n);
  recv_len_ = static_cast<int>(n);
  recv_pos_ = 0;
  return recv_len_;
}

void PortHandlerDynamixelHubBridge::setPacketTimeout(uint16_t packet_length)
{
  packet_start_ms_ = getCurrentTimeMs();
  packet_timeout_ms_ = tx_time_per_byte_ms_ * packet_length +
                       DYNAMIXEL_HUB_BRIDGE_TIMEOUT_MARGIN_MS;
}

void PortHandlerDynamixelHubBridge::setPacketTimeout(double msec)
{
  packet_start_ms_ = getCurrentTimeMs();
  packet_timeout_ms_ = msec;
}

bool PortHandlerDynamixelHubBridge::isPacketTimeout()
{
  if (packet_timeout_ms_ <= 0.0) return false;
  return (getCurrentTimeMs() - packet_start_ms_) > packet_timeout_ms_;
}

#endif  // defined(__linux__) || defined(__APPLE__)
