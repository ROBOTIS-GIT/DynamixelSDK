################################################################################
# Copyright 2026 ROBOTIS CO., LTD.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
################################################################################

cmake_minimum_required(VERSION 3.10)

if(NOT TARGET dynamixel_sdk)
  project(dynamixel_sdk_tests LANGUAGES CXX)
  set(_dxl_root "${CMAKE_CURRENT_SOURCE_DIR}/..")

  set(_dxl_common_sources
    ${_dxl_root}/src/dynamixel_sdk/group_bulk_read.cpp
    ${_dxl_root}/src/dynamixel_sdk/group_bulk_write.cpp
    ${_dxl_root}/src/dynamixel_sdk/group_sync_read.cpp
    ${_dxl_root}/src/dynamixel_sdk/group_sync_write.cpp
    ${_dxl_root}/src/dynamixel_sdk/group_fast_bulk_read.cpp
    ${_dxl_root}/src/dynamixel_sdk/group_fast_sync_read.cpp
    ${_dxl_root}/src/dynamixel_sdk/group_opt_sync_read.cpp
    ${_dxl_root}/src/dynamixel_sdk/group_handler.cpp
    ${_dxl_root}/src/dynamixel_sdk/packet_handler.cpp
    ${_dxl_root}/src/dynamixel_sdk/port_handler.cpp
    ${_dxl_root}/src/dynamixel_sdk/port_handler_dynamixel_hub.cpp
    ${_dxl_root}/src/dynamixel_sdk/protocol1_packet_handler.cpp
    ${_dxl_root}/src/dynamixel_sdk/protocol2_packet_handler.cpp
  )

  if(APPLE)
    set(_dxl_platform_sources ${_dxl_root}/src/dynamixel_sdk/port_handler_mac.cpp)
  elseif(WIN32)
    set(_dxl_platform_sources ${_dxl_root}/src/dynamixel_sdk/port_handler_windows.cpp)
  else()
    set(_dxl_platform_sources
      ${_dxl_root}/src/dynamixel_sdk/port_handler_linux.cpp
      ${_dxl_root}/src/dynamixel_easy_sdk/connector.cpp
      ${_dxl_root}/src/dynamixel_easy_sdk/control_table.cpp
      ${_dxl_root}/src/dynamixel_easy_sdk/motor.cpp
      ${_dxl_root}/src/dynamixel_easy_sdk/dynamixel_error.cpp
      ${_dxl_root}/src/dynamixel_easy_sdk/group_executor.cpp
    )
  endif()

  add_library(dynamixel_sdk SHARED ${_dxl_common_sources} ${_dxl_platform_sources})
  target_include_directories(dynamixel_sdk PUBLIC
    ${_dxl_root}/include
    ${_dxl_root}/include/dynamixel_sdk
    ${_dxl_root}/include/dynamixel_easy_sdk
  )
  if(NOT APPLE)
    target_compile_definitions(dynamixel_sdk PUBLIC
      CONTROL_TABLE_PATH="${_dxl_root}/../control_table"
    )
  endif()
  if(UNIX AND NOT APPLE)
    target_link_libraries(dynamixel_sdk PRIVATE rt)
  endif()
  set_target_properties(dynamixel_sdk PROPERTIES
    CXX_STANDARD 17
    CXX_STANDARD_REQUIRED ON
    OUTPUT_NAME "dxl_cpp"
  )
  set(_dxl_link_target dynamixel_sdk)
else()
  set(_dxl_link_target dynamixel_sdk)
endif()

enable_testing()
add_executable(rx_observer_test rx_observer_test.cpp)
target_link_libraries(rx_observer_test PRIVATE ${_dxl_link_target})
add_test(NAME rx_observer_packets COMMAND rx_observer_test)

add_executable(rx_failure_capture_test rx_failure_capture_test.cpp)
find_package(Threads REQUIRED)
target_link_libraries(rx_failure_capture_test PRIVATE ${_dxl_link_target} Threads::Threads)
add_test(NAME rx_failure_capture_packets COMMAND rx_failure_capture_test)

add_executable(native_packet_test native_packet_test.cpp)
target_link_libraries(native_packet_test PRIVATE ${_dxl_link_target} Threads::Threads)
add_test(NAME native_optimized_packets COMMAND native_packet_test)
