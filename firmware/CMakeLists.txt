cmake_minimum_required(VERSION 3.13)
set(PICO_BOARD pico_w CACHE STRING "Board")
if(NOT PICO_SDK_PATH)
  set(PICO_SDK_PATH ${CMAKE_CURRENT_LIST_DIR}/../third_party/pico-sdk)
endif()
include(${PICO_SDK_PATH}/pico_sdk_init.cmake)
project(gps_compass_firmware C CXX ASM)
set(CMAKE_C_STANDARD 11)
pico_sdk_init()

if(NOT EXISTS ${CMAKE_CURRENT_LIST_DIR}/secrets.h)
  message(FATAL_ERROR "firmware/secrets.h is missing: copy firmware/secrets.example.h "
                      "to firmware/secrets.h and fill in the WiFi network name and password")
endif()

# Shared core; sources are compiled into each app (INTERFACE library).
add_library(fw_core INTERFACE)
target_sources(fw_core INTERFACE
  ${CMAKE_CURRENT_LIST_DIR}/core/usb_cdc.c
  ${CMAKE_CURRENT_LIST_DIR}/core/usb_descriptors.c
  ${CMAKE_CURRENT_LIST_DIR}/core/sys.c
  ${CMAKE_CURRENT_LIST_DIR}/core/ring.c
  ${CMAKE_CURRENT_LIST_DIR}/core/net.c
  ${CMAKE_CURRENT_LIST_DIR}/core/stream_server.c
  ${CMAKE_CURRENT_LIST_DIR}/core/status.c
  ${CMAKE_CURRENT_LIST_DIR}/core/settings.c
  ${CMAKE_CURRENT_LIST_DIR}/core/settings_flash.c
  ${CMAKE_CURRENT_LIST_DIR}/core/i2c_bus.c)
target_include_directories(fw_core INTERFACE ${CMAKE_CURRENT_LIST_DIR} ${CMAKE_CURRENT_LIST_DIR}/core)
target_link_libraries(fw_core INTERFACE
  pico_stdlib pico_cyw43_arch_lwip_poll pico_lwip_mdns tinyusb_device hardware_watchdog pico_unique_id
  hardware_i2c hardware_flash pico_flash)

set(RELAY_HOSTNAME gnss-compass)
add_executable(gnss_relay apps/gnss_relay/main.c apps/gnss_relay/receiver.c apps/gnss_relay/rawimu.c
  apps/gnss_relay/ahrs.c apps/gnss_relay/magcal.c apps/gnss_relay/clockfit.c apps/gnss_relay/commands.c
  apps/gnss_relay/skdelta.c apps/gnss_relay/imu.c apps/gnss_relay/imu_app.c)
target_include_directories(gnss_relay PRIVATE ${CMAKE_CURRENT_LIST_DIR}/apps/gnss_relay)
target_link_libraries(gnss_relay fw_core)
target_compile_definitions(gnss_relay PRIVATE
  CYW43_HOST_NAME=\"${RELAY_HOSTNAME}\" FW_HOSTNAME=\"${RELAY_HOSTNAME}\" "FW_USB_PRODUCT=\"GNSS relay\"")
pico_enable_stdio_usb(gnss_relay 0)
pico_enable_stdio_uart(gnss_relay 0)
pico_add_extra_outputs(gnss_relay)

# Heading solver experiment (docs/superpowers/specs/2026-12-17-pico-fusion-design.md): pure-C sources, also
# built by the host tests.
add_library(fx_fusion INTERFACE)
target_sources(fx_fusion INTERFACE ${CMAKE_CURRENT_LIST_DIR}/fusion/fx_search.c ${CMAKE_CURRENT_LIST_DIR}/fusion/fx_lsq.c
  ${CMAKE_CURRENT_LIST_DIR}/fusion/fx_track.c ${CMAKE_CURRENT_LIST_DIR}/fusion/fx_solver.c)
target_include_directories(fx_fusion INTERFACE ${CMAKE_CURRENT_LIST_DIR}/fusion)
target_compile_definitions(fx_fusion INTERFACE FX_ON_PICO=1)

add_executable(search_bench apps/search_bench/main.c)
target_link_libraries(search_bench fx_fusion pico_stdlib)
pico_enable_stdio_usb(search_bench 1)
pico_enable_stdio_uart(search_bench 0)
pico_add_extra_outputs(search_bench)

# Strict warnings for our own sources only (SDK sources are compiled into the same target).
file(GLOB FW_OWN_SOURCES ${CMAKE_CURRENT_LIST_DIR}/core/*.c ${CMAKE_CURRENT_LIST_DIR}/apps/*/*.c
     ${CMAKE_CURRENT_LIST_DIR}/fusion/*.c)
set_source_files_properties(${FW_OWN_SOURCES} PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra;-Wno-unused-parameter")
