# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.3.1)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
# ################## BEGIN AI-GENERATED CODE ##################
cmake_minimum_required(VERSION 3.18)

# Xbox and DualSense Bluetooth control; default to the leader's Pico 2 W.
if(NOT DEFINED PICO_BOARD)
    set(PICO_BOARD pico2_w CACHE STRING "Pico board")
endif()

# Use a local SDK import if present, or the installed SDK via PICO_SDK_PATH.
if(EXISTS "${CMAKE_CURRENT_LIST_DIR}/pico_sdk_import.cmake")
    include("${CMAKE_CURRENT_LIST_DIR}/pico_sdk_import.cmake")
elseif(DEFINED PICO_SDK_PATH)
    include("${PICO_SDK_PATH}/external/pico_sdk_import.cmake")
elseif(DEFINED ENV{PICO_SDK_PATH})
    include("$ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake")
else()
    message(FATAL_ERROR "Set PICO_SDK_PATH to your installed Raspberry Pi Pico SDK directory")
endif()

project(sesame C CXX ASM)
set(CMAKE_C_STANDARD 11)
pico_sdk_init()

if(NOT PICO_CYW43_SUPPORTED)
    message(FATAL_ERROR "Bluetooth control requires Pico W or Pico 2 W. Configure with -DPICO_BOARD=pico_w or pico2_w")
endif()

# Pin Bluepad32 so future downloads use the version tested with this firmware.
# A local checkout avoids downloading again on subsequent configurations.
set(BLUEPAD32_ROOT "${CMAKE_CURRENT_LIST_DIR}/vendor/bluepad32")
if(NOT EXISTS "${BLUEPAD32_ROOT}/src/components/bluepad32/CMakeLists.txt")
    include(FetchContent)
    FetchContent_Declare(bluepad32_source
        GIT_REPOSITORY https://github.com/ricardoquesada/bluepad32.git
        GIT_TAG d49ff7afb30ea29317d913b1fdea4434515cfe6e
        SOURCE_DIR "${BLUEPAD32_ROOT}"
        SOURCE_SUBDIR unused-cmake-entry
    )
    FetchContent_MakeAvailable(bluepad32_source)
endif()
set(BTSTACK_ROOT "${PICO_SDK_PATH}/lib/btstack")
# These headers must be visible to both BTstack and Bluepad32.
include_directories("${CMAKE_CURRENT_LIST_DIR}" "${BTSTACK_ROOT}/src")
add_subdirectory("${BLUEPAD32_ROOT}/src/components/bluepad32" libbluepad32)

add_executable(sesame
    sesame.c
    oled_face.c
)
target_link_libraries(sesame PRIVATE
    pico_stdlib hardware_pwm hardware_clocks
    pico_cyw43_arch_none pico_btstack_classic pico_btstack_ble
    pico_btstack_cyw43 bluepad32
    hardware_i2c
)
target_compile_options(sesame PRIVATE -Wall -Wextra)
# USB logging must not stall the Bluetooth event loop when the monitor closes.
target_compile_definitions(sesame PRIVATE PICO_STDIO_USB_STDOUT_TIMEOUT_US=0)
# USB CDC serial through the Pico's USB connector; no UART adapter needed.
pico_enable_stdio_usb(sesame 1)
pico_enable_stdio_uart(sesame 0)
pico_add_extra_outputs(sesame)
# ################## END AI-GENERATED CODE ##################
