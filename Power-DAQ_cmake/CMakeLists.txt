# file-format: 1.0.0
cmake_minimum_required(VERSION 3.30)

set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)
set(CMAKE_C_COMPILER_FORCED TRUE)
set(CMAKE_CXX_COMPILER_FORCED TRUE)

include(cmake/target.cmake)
include(cmake/${TOOLCHAIN_FILE})

project(Power-DAQ)
add_executable(Power-DAQ)
include(cmake/files.cmake)
include(cmake/flags.cmake)
include(cmake/components.cmake)

# Stubs to be able to add compiler flag overrides, e.g. -Os
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
  middleware/lwip/src/apps/mqtt/mqtt.c
  app/ptp/eth_ptp.c
  app/ptp/ptp_protocol.c
  app/ptp/ptp_slave.c
  app/ptp/ptp_servo.c
  app/ptp/ptp_eth_hooks.c
  app/daq/daq_task.c
  app/mqtt/mqtt_task.c
  app/rtos_hooks.c
)

target_include_directories(${CMAKE_PROJECT_NAME} PUBLIC
  # Add additional include directories here
  app
  app/ptp
  app/daq
  app/mqtt
)

target_compile_definitions(${CMAKE_PROJECT_NAME} PUBLIC
  # Add additional defined symbols here
  # lwIP/MQTT buffer sizes are in generated/middleware/lwipopts_user.h
)

# Sampling layout at boot: six = VA..VC + IA..IC; backend = also raw VN/IN; mcu = also subtract
# interpolated VN from the phase voltages on the MCU
set(DAQ_SHIELD_PROFILE "six" CACHE STRING "Shield sampling: six, backend or mcu")
set_property(CACHE DAQ_SHIELD_PROFILE PROPERTY STRINGS six backend mcu)
if(DAQ_SHIELD_PROFILE STREQUAL "six")
  set(DAQ_BOOT_NEUTRAL_MODE 0)
elseif(DAQ_SHIELD_PROFILE STREQUAL "backend")
  set(DAQ_BOOT_NEUTRAL_MODE 1)
elseif(DAQ_SHIELD_PROFILE STREQUAL "mcu")
  set(DAQ_BOOT_NEUTRAL_MODE 2)
else()
  message(FATAL_ERROR "DAQ_SHIELD_PROFILE must be six, backend or mcu")
endif()
target_compile_definitions(${CMAKE_PROJECT_NAME} PUBLIC DAQ_BOOT_NEUTRAL_MODE=${DAQ_BOOT_NEUTRAL_MODE})

# Publish every raw DAQ2 packet (~470/s, ~6.3 Mbit/s) to daq2/<node>/samples, which the
# historian's daq2-ingest service stores at full rate (uG-Historian README section 10).
option(MQTT_PUBLISH_DAQ2 "Publish raw binary DAQ2 packets over MQTT" ON)
target_compile_definitions(${CMAKE_PROJECT_NAME} PUBLIC MQTT_PUBLISH_DAQ2=$<BOOL:${MQTT_PUBLISH_DAQ2}>)

# Node identity, set per build so every board is built from the same commit without editing
# source. One build directory per node, e.g.
#   cmake --preset debug_GCC_NUCLEO-C5A3ZG -B build/node_02 -DNODE_ID=node_02 -DNODE_IP_LAST=51
set(NODE_ID "node_01" CACHE STRING "Node name in MQTT topics and the client ID; unique per board")
set(NODE_IP_LAST "50" CACHE STRING "Last octet of the node's static IP (subnet in app/node_config.h)")
if(NOT NODE_ID MATCHES "^[A-Za-z0-9_-]+$")
  message(FATAL_ERROR "NODE_ID may only contain letters, digits, _ and - (it is an MQTT topic level)")
endif()
if(NOT NODE_IP_LAST MATCHES "^[0-9]+$" OR NODE_IP_LAST LESS 2 OR NODE_IP_LAST GREATER 254)
  message(FATAL_ERROR "NODE_IP_LAST must be 2..254")
endif()
target_compile_definitions(${CMAKE_PROJECT_NAME} PUBLIC NODE_ID="${NODE_ID}" NODE_IP_ADDR3=${NODE_IP_LAST})
message(STATUS "Node ${NODE_ID}, IP last octet ${NODE_IP_LAST}")

# Firmware version from git, refreshed on every build: printed at boot and published retained on
# microgrid/<node>/status/firmware
set(FW_VERSION_DIR ${CMAKE_BINARY_DIR}/fw_version)
add_custom_target(fw_version
  COMMAND ${CMAKE_COMMAND} -DSOURCE_DIR=${CMAKE_SOURCE_DIR} -DOUTPUT=${FW_VERSION_DIR}/fw_version.h
          -P ${CMAKE_SOURCE_DIR}/cmake/fw_version.cmake
  BYPRODUCTS ${FW_VERSION_DIR}/fw_version.h)
add_dependencies(${CMAKE_PROJECT_NAME} fw_version)
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE ${FW_VERSION_DIR})

target_compile_options(${CMAKE_PROJECT_NAME} PUBLIC
  # Add additional compiler flags here
  -O2
)

target_link_options(${CMAKE_PROJECT_NAME} PUBLIC
  # Add additional linker flags here
)

target_link_directories(${CMAKE_PROJECT_NAME} PUBLIC
  # Add additional linker search directories here
)

target_link_libraries(${CMAKE_PROJECT_NAME} PUBLIC
  # Add additional linker libraries here
)
