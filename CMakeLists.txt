# Generated CMake Pico project file

cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.2.0)
set(toolchainVersion 14_2_Rel1)
set(picotoolVersion 2.2.0-a4)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico_w CACHE STRING "Board type")

# Use non-striped SRAM0..3 mapping (0x21000000) so our ~13 KB of .data/.bss/heap
# pack entirely into SRAM0 (64 KB), allowing 212 KB (SRAM1..3 192 KB + SRAM4 4 KB
# + BootROM 16 KB) to be hard power-gated via SYSCFG_MEMPOWERDOWN alongside the
# 16 KB XIP cache SRAM powered down via XIP_CTRL_POWER_DOWN (228 KB total).
set(PICO_USE_BLOCKED_RAM 1)

# Pull in Raspberry Pi Pico SDK (must be before project)
include(pico_sdk_import.cmake)

project(picow_cheeky_wifi C CXX ASM)

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()

add_executable(picow_cheeky_wifi
        picow_cheeky_wifi.c
        low_power.c
        )

set_source_files_properties(
        picow_cheeky_wifi.c
        low_power.c
        PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra;-Wshadow;-Wundef;-Wformat=2"
        )

pico_set_binary_type(picow_cheeky_wifi blocked_ram)

target_include_directories(picow_cheeky_wifi PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}
        )

# - CYW43_USE_OTP_MAC=0 + wrapped cyw43_hal_get_mac: assign a fresh locally
#   administered MAC/BSSID on each wake without overlapping-memcpy UB.
# - PICO_STACK_SIZE=0x1000 + PICO_USE_STACK_GUARDS=1: dedicate the full 4 KB
#   SRAM5 (SCRATCH_Y) bank to Core 0's stack with a 32-byte Cortex-M0+ MPU guard
#   at 0x20041000 (immediately above powered-down SRAM4).
target_compile_definitions(picow_cheeky_wifi PRIVATE
        CYW43_USE_OTP_MAC=0
        PICO_STACK_SIZE=0x1000
        PICO_USE_STACK_GUARDS=1
        )

# Note: pico_wrap_function() sets INTERFACE link options (for SDK INTERFACE
# libraries), so executables must pass LINKER:--wrap=... with PRIVATE scope.
target_link_options(picow_cheeky_wifi PRIVATE
        "LINKER:--wrap=cyw43_hal_get_mac"
        )

target_link_libraries(picow_cheeky_wifi
        pico_stdlib
        pico_cyw43_arch_none
        pico_rand
        hardware_clocks
        hardware_pll
        hardware_rtc
        hardware_ticks
        hardware_vreg
        hardware_xosc
        )

# Enable USB CDC serial logs + hands-free picotool USB reboot/flashing;
# disable UART0 pins to save peripheral power.
pico_enable_stdio_usb(picow_cheeky_wifi 1)
pico_enable_stdio_uart(picow_cheeky_wifi 0)

pico_add_extra_outputs(picow_cheeky_wifi)
