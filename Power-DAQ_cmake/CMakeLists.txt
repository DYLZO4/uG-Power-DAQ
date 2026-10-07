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
  # lwIP MQTT: room for one publish per channel (6 x ~250 B) per cycle; lwipopts_user.h is regen-owned
  MQTT_OUTPUT_RINGBUF_SIZE=2048
  MQTT_REQ_MAX_IN_FLIGHT=8
)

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
