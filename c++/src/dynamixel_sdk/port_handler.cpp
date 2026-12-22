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

/* Author: zerom, Ryu Woon Jung (Leon) */

#include <memory>
#include <string.h>

#if defined(__linux__)
#include "port_handler.h"
#include "port_handler_dynamixel_hub.h"
#include "port_handler_linux.h"
#elif defined(__APPLE__)
#include "port_handler.h"
#include "port_handler_dynamixel_hub.h"
#include "port_handler_mac.h"
#elif defined(_WIN32) || defined(_WIN64)
#define WINDLLEXPORT
#include "port_handler.h"
#include "port_handler_windows.h"
#elif defined(ARDUINO) || defined(__OPENCR__) || defined(__OPENCM904__) || defined(ARDUINO_OpenRB)
#include "../../include/dynamixel_sdk/port_handler.h"
#include "../../include/dynamixel_sdk/port_handler_arduino.h"
#endif

using namespace dynamixel;

PortHandler *PortHandler::getPortHandler(const char *port_name)
{
#if defined(__linux__) || defined(__APPLE__)
  const auto starts_with = [port_name](const char *prefix) {
    return strncmp(port_name, prefix, strlen(prefix)) == 0;
  };
  // Ownership passes to the caller through the existing raw-pointer API.
  using Port = std::unique_ptr<PortHandler>;
  if (starts_with(dynamixel_hub::kServicePrefix))
    return Port(new PortHandlerDynamixelHubService(port_name)).release();
  if (starts_with(dynamixel_hub::kDefaultPrefix) || starts_with(dynamixel_hub::kTcpPrefix) ||
      starts_with(dynamixel_hub::kUdpPrefix))
    return Port(new PortHandlerDynamixelHubBridge(port_name)).release();
#endif

#if defined(__linux__)
  return (PortHandler *)(new PortHandlerLinux(port_name));
#elif defined(__APPLE__)
  return (PortHandler *)(new PortHandlerMac(port_name));
#elif defined(_WIN32) || defined(_WIN64)
  return (PortHandler *)(new PortHandlerWindows(port_name));
#elif defined(ARDUINO) || defined(__OPENCR__) || defined(__OPENCM904__) || defined(ARDUINO_OpenRB)
  return (PortHandler *)(new PortHandlerArduino(port_name));
#endif
}
