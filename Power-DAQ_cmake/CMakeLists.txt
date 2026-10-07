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
  # lwIP/MQTT buffer sizes live in generated/middleware/lwipopts_user.h (a CubeMX "config"
  # file: generated once, not overwritten)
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

# Also publish every raw DAQ2 packet (~470/s, ~6.5 Mbit/s) to daq2/<node>/samples. Off: the
# historian only ingests the JSON topics, and nothing decodes DAQ2 yet.
option(MQTT_PUBLISH_DAQ2 "Publish raw binary DAQ2 packets over MQTT" OFF)
target_compile_definitions(${CMAKE_PROJECT_NAME} PUBLIC MQTT_PUBLISH_DAQ2=$<BOOL:${MQTT_PUBLISH_DAQ2}>)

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
