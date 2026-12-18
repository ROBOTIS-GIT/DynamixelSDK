################################################################################
# Set minimum required version of cmake, project name and compile options
################################################################################
cmake_minimum_required(VERSION 3.5)
project(dynamixel_sdk)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Wno-unused-but-set-variable -Wno-unused-parameter -Wno-unused-variable)
endif()

################################################################################
# Find ament packages and libraries for ament and system dependencies
################################################################################
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

################################################################################
# Build
################################################################################
include_directories(
  include/${PROJECT_NAME}
  include
)

set(DYNAMIXEL_SDK_SOURCES
  src/dynamixel_sdk/packet_handler.cpp
  src/dynamixel_sdk/protocol1_packet_handler.cpp
  src/dynamixel_sdk/protocol2_packet_handler.cpp
  src/dynamixel_sdk/group_sync_read.cpp
  src/dynamixel_sdk/group_sync_write.cpp
  src/dynamixel_sdk/group_bulk_read.cpp
  src/dynamixel_sdk/group_bulk_write.cpp
  src/dynamixel_sdk/group_fast_bulk_read.cpp
  src/dynamixel_sdk/group_fast_sync_read.cpp
  src/dynamixel_sdk/group_opt_sync_read.cpp
  src/dynamixel_sdk/group_handler.cpp
  src/dynamixel_sdk/port_handler.cpp
  src/dynamixel_sdk/port_handler_dynamixel_hub.cpp
)

set(DYNAMIXEL_EASY_SDK_SOURCES
  src/dynamixel_easy_sdk/connector.cpp
  src/dynamixel_easy_sdk/control_table.cpp
  src/dynamixel_easy_sdk/dynamixel_error.cpp
  src/dynamixel_easy_sdk/group_executor.cpp
  src/dynamixel_easy_sdk/motor.cpp
)

if(APPLE)
  add_library(dynamixel_sdk SHARED
    ${DYNAMIXEL_SDK_SOURCES}
    src/dynamixel_sdk/port_handler_mac.cpp
  )
elseif(WIN32)
  add_library(dynamixel_sdk SHARED
    ${DYNAMIXEL_SDK_SOURCES}
    src/dynamixel_sdk/port_handler_windows.cpp
  )
else()
  add_library(dynamixel_sdk SHARED
    ${DYNAMIXEL_SDK_SOURCES}
    ${DYNAMIXEL_EASY_SDK_SOURCES}
    src/dynamixel_sdk/port_handler_linux.cpp
  )
endif()

################################################################################
# Install
################################################################################
set_target_properties(dynamixel_sdk PROPERTIES VERSION 5.0.0 SOVERSION 3)

install(
  DIRECTORY include/
  DESTINATION include/
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

install(
  DIRECTORY control_table/
  DESTINATION share/${PROJECT_NAME}/control_table
)

target_compile_definitions(dynamixel_sdk
  PUBLIC
    CONTROL_TABLE_PATH="${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/control_table"
)

################################################################################
# Install Python Package
################################################################################
ament_python_install_package(${PROJECT_NAME} PACKAGE_DIR "src/dynamixel_sdk")
ament_python_install_package(dynamixel_easy_sdk PACKAGE_DIR "src/dynamixel_easy_sdk")

if(BUILD_TESTING)
  enable_testing()
  find_package(Threads REQUIRED)
  add_executable(native_packet_test test/native_packet_test.cpp)
  target_link_libraries(native_packet_test PRIVATE dynamixel_sdk Threads::Threads)
  add_test(NAME native_optimized_packets COMMAND native_packet_test)
  add_executable(rx_observer_test test/rx_observer_test.cpp)
  target_link_libraries(rx_observer_test PRIVATE dynamixel_sdk)
  add_test(NAME rx_observer_packets COMMAND rx_observer_test)
  add_executable(rx_failure_capture_test test/rx_failure_capture_test.cpp)
  target_link_libraries(rx_failure_capture_test PRIVATE dynamixel_sdk Threads::Threads)
  add_test(NAME rx_failure_capture_packets COMMAND rx_failure_capture_test)
  if(UNIX AND NOT APPLE)
    # A sourced ROS underlay can otherwise load an older SDK with the same SONAME.
    set_tests_properties(native_optimized_packets rx_observer_packets rx_failure_capture_packets PROPERTIES
      ENVIRONMENT "LD_LIBRARY_PATH=$<TARGET_FILE_DIR:dynamixel_sdk>:$ENV{LD_LIBRARY_PATH}"
    )
  endif()
endif()

################################################################################
# Macro for ament package
################################################################################
ament_export_targets(${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_package()
