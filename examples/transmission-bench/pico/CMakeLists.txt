# Load cell firmware for the transmission bench's Raspberry Pi Pico (Pico SDK).
#
#   cmake -S . -B build && cmake --build build      # -> build/load_cell.uf2
#
# Options: -DLOAD_CELL_LINK=UART to send over UART0 (GP0 TX) instead of USB;
# -DPICO_BOARD=pico (etc.) for a board other than the bench's Pico 2. PICO_SDK_PATH (environment or
# cache) uses an existing SDK checkout instead of downloading one.
cmake_minimum_required(VERSION 3.13)

if(NOT PICO_SDK_PATH AND DEFINED ENV{PICO_SDK_PATH})
  set(PICO_SDK_PATH $ENV{PICO_SDK_PATH})
endif()
if(NOT PICO_SDK_PATH)
  include(FetchContent)
  FetchContent_Declare(pico_sdk
    GIT_REPOSITORY https://github.com/raspberrypi/pico-sdk.git
    GIT_TAG 2.1.1
    GIT_SHALLOW TRUE
    GIT_SUBMODULES lib/tinyusb
    # The SDK isn't added as a subdirectory; pico_sdk_init.cmake below sets it up.
    SOURCE_SUBDIR do-not-add)
  FetchContent_MakeAvailable(pico_sdk)
  set(PICO_SDK_PATH ${pico_sdk_SOURCE_DIR})
endif()

# The bench's board is a Pico 2 (RP2350). Must come before the SDK is included.
set(PICO_BOARD pico2 CACHE STRING "Board the firmware is built for")

# Must come before project().
include(${PICO_SDK_PATH}/pico_sdk_init.cmake)

project(load_cell C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
pico_sdk_init()

set(LOAD_CELL_LINK USB CACHE STRING "Where readings go: USB (CDC serial) or UART (UART0)")
set_property(CACHE LOAD_CELL_LINK PROPERTY STRINGS USB UART)

add_executable(load_cell src/main.cpp)
target_include_directories(load_cell PRIVATE include)
target_link_libraries(load_cell PRIVATE pico_stdlib hardware_watchdog)
set_source_files_properties(src/main.cpp PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra")

if(LOAD_CELL_LINK STREQUAL "USB")
  pico_enable_stdio_usb(load_cell 1)
  pico_enable_stdio_uart(load_cell 0)
elseif(LOAD_CELL_LINK STREQUAL "UART")
  # UART0 on GP0 (TX) / GP1 (RX) at the SDK's default 115200 baud, which
  # matches kLoadCellBaudRate on the roboRIO.
  pico_enable_stdio_usb(load_cell 0)
  pico_enable_stdio_uart(load_cell 1)
else()
  message(FATAL_ERROR "LOAD_CELL_LINK must be USB or UART, not ${LOAD_CELL_LINK}")
endif()

pico_add_extra_outputs(load_cell)
