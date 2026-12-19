# SPDX-License-Identifier: Apache-2.0
#
# cc3501e-bridge firmware top-level CMake.
#
# Builds the Cortex-M33 firmware that runs on the TI CC3501E Wi-Fi 6 +
# BLE 5.4 coprocessor on the E1M-AEN module family.  This is a SEPARATE
# COMPILE ARTIFACT from the Zephyr-side alp-sdk library (the Zephyr
# build never descends here) -- embedded in alp-sdk for single-source
# protocol + atomic cross-side changes, the same way firmware/gd32-bridge/
# is.  Invoke directly:
#
#   # Host-side / CI compile smoke (no TI SDK needed).  The Arm toolchain file
#   # is NOT optional: these sources are built -mcpu=cortex-m33 -mthumb, so the
#   # host compiler cannot produce them even with the HAL stubbed.
#   # ALP_SDK_ROOT points at an alp-sdk checkout -- this firmware compiles the
#   # CANONICAL <alp/protocol/cc3501e.h> rather than a mirrored copy, so the
#   # wire contract cannot fork, and a build with no alp-sdk cannot work.
#   cmake -B build/stub -S . \
#     -DCMAKE_TOOLCHAIN_FILE=toolchain/arm-none-eabi.cmake \
#     -DCC3501E_HAL_BACKEND=stub \
#     -DALP_SDK_ROOT=<path-to-alp-sdk>
#   cmake --build build/stub
#
#   # Production image (bench: needs TI ticlang + SimpleLink CC33xx SDK):
#   cmake -B build/ti -S . \
#     -DCMAKE_TOOLCHAIN_FILE=toolchain/ticlang.cmake \
#     -DCC3501E_HAL_BACKEND=ti \
#     -DALP_SDK_ROOT=<path-to-alp-sdk>
#   cmake --build build/ti
#
# The output image lives at build/<dir>/cc3501e-bridge(.hex/.bin on ti).

cmake_minimum_required(VERSION 3.20)
project(cc3501e-bridge LANGUAGES C ASM)

# ----------------------------------------------------------------- #
# Backend selection                                                  #
# ----------------------------------------------------------------- #
#
# CC3501E_HAL_BACKEND controls which cc3501e_hw_* implementation links:
#   * stub -- hal/cc3501e_hw_stub.c only; every HW-touching op reports
#             CC3501E_HW_ERR_NOTIMPL.  Silicon-free; this is what CI and
#             the host unit test build.
#   * ti   -- hal/ti/* against TI's SimpleLink CC33xx SDK (vendored as a
#             submodule).  Built on the bench with ticlang.
set(CC3501E_HAL_BACKEND "stub" CACHE STRING "CC3501E HAL backend (stub | ti)")

# ----------------------------------------------------------------- #
# Host-control transport selection (customer-selectable)             #
# ----------------------------------------------------------------- #
#
# CC3501E_CONTROL_TRANSPORT picks which slave link main() brings up:
#   * spi  -- DEFAULT + always-available baseline/fallback.
#   * sdio -- OPTIONAL, higher throughput.  Only for boards that route
#             the Alif's single SDIO controller to the CC3501E (no SD
#             card).  See docs/cc3501e-bridge.md.
# Both transports always COMPILE (cheap; the framing is shared); this
# only selects which one main() starts.  The choice is sourced from the
# customer board.yaml in a full studio build; the firmware default is spi.
set(CC3501E_CONTROL_TRANSPORT "spi" CACHE STRING "Active host-control transport (spi | sdio)")

# ----------------------------------------------------------------- #
# Wire CRC trailer (customer-selectable)                             #
# ----------------------------------------------------------------- #
#
# CC3501E_WIRE_CRC picks which wire shape this image speaks:
#   * ON  -- DEFAULT.  Wire MAJOR 4 (#2035): a mandatory 2-byte
#            CRC-16/CCITT-FALSE trailer on every frame, both directions.
#            Exists because a dead SPI phase was observed on real silicon
#            returning RESP_OK with a corrupted payload (#1378) -- the CRC
#            is what makes that detectable instead of silently accepted.
#   * OFF -- wire MAJOR 3 (@ref ALP_CC3501E_PROTOCOL_MAJOR_LEGACY): no
#            trailer, byte-identical to the 3.1 wire.  For boards that will
#            not pay the CRC's flash/cycle cost.  Turning this OFF removes
#            the #1378 guard, which is why it is NOT the default -- opting
#            out is a deliberate act, not an oversight.
# This is a WIRE MAJOR selector, not a cosmetic toggle: a build with this
# OFF reports ALP_CC3501E_PROTOCOL_MAJOR_LEGACY (3) from GET_VERSION, never
# 4 -- see src/protocol_meta.c's CC3501E_FW_IMPLEMENTS_PROTOCOL_MAJOR
# _Static_assert.  Reporting 4 without actually emitting/requiring the CRC
# would make a MAJOR-4 host append CRCs this firmware ignores and demand
# CRCs it never sends: a silent, total link failure that looks like a
# hardware fault.  The HOST needs no change either way -- alp-sdk's
# chips/cc3501e/cc3501e_core.c is already bilingual (accepts fw_major 3 OR
# 4) for exactly this migration window.  The choice is sourced from the
# customer board.yaml in a full studio build; the firmware default is ON.
set(CC3501E_WIRE_CRC ON CACHE BOOL "Emit/require the wire-MAJOR-4 CRC-16/CCITT-FALSE frame trailer")

# ----------------------------------------------------------------- #
# Source layout                                                      #
# ----------------------------------------------------------------- #

set(CC3501E_BRIDGE_SOURCES
    src/main.c
    src/protocol.c
    src/protocol_meta.c
    src/protocol_gpio.c
    src/protocol_spi.c
    src/protocol_camera.c
    src/protocol_wifi.c
    src/protocol_sockets.c
    src/protocol_ble.c
    src/protocol_power.c
    src/protocol_diag.c
    src/protocol_ota.c
    src/worker.c
    src/event_ring.c
    src/sock_recv_commit.c
    src/transport_spi.c
    src/transport_sdio.c
    src/wifi_retry.c
    src/wifi_connect_fail_skip.c
)

if(CC3501E_HAL_BACKEND STREQUAL "stub")
    list(APPEND CC3501E_BRIDGE_SOURCES hal/cc3501e_hw_stub.c)
    # Tell the SOURCES which backend they are, so CMD_GET_CAPABILITIES can
    # report what this build actually implements instead of what the opcode
    # table suggests.  The stub HAL answers NOTIMPL to every hardware body, so
    # a bitmap that claimed OTA/GPIO/camera here would be lying to whoever asks
    # -- and the whole point of the capability query (ADR 0033) is that it is
    # the one answer a host can trust without knowing the build flags.
    add_compile_definitions(CC3501E_HAL_STUB=1)
elseif(CC3501E_HAL_BACKEND STREQUAL "ti")
    # The real TI SimpleLink / driverlib hooks (bench build).
    list(APPEND CC3501E_BRIDGE_SOURCES
        hal/ti/cc3501e_hw_ti.c
        hal/ti/transport_hw_ti_spi.c
        hal/ti/transport_hw_ti_sdio.c
    )
    # TI's SimpleLink CC33xx SDK is vendored as a submodule.  It is
    # BSD-3-licensed and obtained from TI (alp-sdk does not redistribute
    # it).  Fatal-error with a clear instruction when it's missing so an
    # unconfigured workspace doesn't fall through to a confusing error.
    set(_TI_SDK_DIR ${CMAKE_CURRENT_SOURCE_DIR}/vendor/simplelink-cc33xx)
    if(NOT EXISTS ${_TI_SDK_DIR}/CMakeLists.txt)
        message(FATAL_ERROR
            "CC3501E_HAL_BACKEND=ti selected but "
            "${_TI_SDK_DIR}/CMakeLists.txt is missing.\n"
            "Check out the TI SimpleLink CC33xx SDK submodule under "
            "firmware/cc3501e/vendor/simplelink-cc33xx/ (see README.md "
            "\"Build\").  CI builds the stub backend instead.")
    endif()
    add_subdirectory(${_TI_SDK_DIR} ${CMAKE_BINARY_DIR}/vendor/simplelink-cc33xx)
else()
    message(FATAL_ERROR "Unknown CC3501E_HAL_BACKEND='${CC3501E_HAL_BACKEND}' (expected: stub | ti).")
endif()

if(CC3501E_CONTROL_TRANSPORT STREQUAL "sdio")
    add_compile_definitions(CC3501E_CONTROL_TRANSPORT_SDIO=1)
elseif(NOT CC3501E_CONTROL_TRANSPORT STREQUAL "spi")
    message(FATAL_ERROR "Unknown CC3501E_CONTROL_TRANSPORT='${CC3501E_CONTROL_TRANSPORT}' (expected: spi | sdio).")
endif()

# Always defined (1 or 0), never merely #ifdef'd: src/protocol.c and
# src/protocol_meta.c branch on its VALUE (#if CC3501E_WIRE_CRC) to select
# between the two wire shapes, not just its presence.
if(CC3501E_WIRE_CRC)
    add_compile_definitions(CC3501E_WIRE_CRC=1)
else()
    add_compile_definitions(CC3501E_WIRE_CRC=0)
endif()

# Firmware *release* version (own semver; source of truth firmware-version.txt).
# Parse the SemVer and pack MINOR/PATCH into the u16 marker reported by
# GET_DIAG_INFO.fw_version, so the runtime value is DERIVED from this file and
# can never drift (see the CC3501E_BRIDGE_FW_VERSION_U16 comment in src/protocol.c).
# Pre-1.0 packing: (MINOR << 8) | PATCH -> 0.2.0 = 0x0200.  ti/build_ti.sh mirrors
# this for the TI build (that path does not go through CMake).
file(STRINGS ${CMAKE_CURRENT_SOURCE_DIR}/firmware-version.txt CC3501E_BRIDGE_FW_VERSION LIMIT_COUNT 1)
if(NOT CC3501E_BRIDGE_FW_VERSION MATCHES "^([0-9]+)\\.([0-9]+)\\.([0-9]+)")
    message(FATAL_ERROR "firmware-version.txt not SemVer major.minor.patch: '${CC3501E_BRIDGE_FW_VERSION}'")
endif()
math(EXPR CC3501E_BRIDGE_FW_VERSION_U16 "(${CMAKE_MATCH_2} << 8) | ${CMAKE_MATCH_3}" OUTPUT_FORMAT HEXADECIMAL)
message(STATUS "cc3501e-bridge firmware version: ${CC3501E_BRIDGE_FW_VERSION} (fw_version marker ${CC3501E_BRIDGE_FW_VERSION_U16})")
message(STATUS "cc3501e-bridge HAL backend: ${CC3501E_HAL_BACKEND}; transport: ${CC3501E_CONTROL_TRANSPORT}; wire CRC: ${CC3501E_WIRE_CRC}")

add_executable(cc3501e-bridge ${CC3501E_BRIDGE_SOURCES})

# Feed the derived fw_version marker to protocol.c (overrides its #ifndef fallback).
target_compile_definitions(cc3501e-bridge PRIVATE
    CC3501E_BRIDGE_FW_VERSION_U16=${CC3501E_BRIDGE_FW_VERSION_U16})

# Include paths: firmware src + hal, plus an alp-sdk include root so the
# firmware compiles the CANONICAL <alp/protocol/cc3501e.h> directly -- no
# mirrored header, no drift.  That was free while this tree lived INSIDE
# alp-sdk; extracted, the header has to be located explicitly, because
# ../../include now points at whatever sibling checkout happens to sit there,
# on whatever branch.  ALP_SDK_ROOT overrides; the default preserves the
# pre-extraction layout.  A missing header is refused here rather than
# surfacing as a confusing "no such file" mid-compile, and src/protocol_meta.c
# additionally asserts the header's protocol version at compile time, which is
# what catches a header that is present but WRONG.
set(ALP_SDK_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." CACHE PATH
    "Root of an alp-sdk checkout (the directory containing include/alp/)")
if(NOT EXISTS "${ALP_SDK_ROOT}/include/alp/protocol/cc3501e.h")
    message(FATAL_ERROR
        "cannot find <alp/protocol/cc3501e.h> under '${ALP_SDK_ROOT}'.\n"
        "This firmware compiles the canonical header from an alp-sdk checkout.\n"
        "Configure with -DALP_SDK_ROOT=<path-to-alp-sdk>.")
endif()
message(STATUS "cc3501e-bridge: alp-sdk include root: ${ALP_SDK_ROOT}")
target_include_directories(cc3501e-bridge PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/hal
    ${ALP_SDK_ROOT}/include)

# Hard-float, the same ABI ti/build_ti.sh and ti/build_ti.ps1 build the shipped
# image with.  Every SimpleLink Wi-Fi SDK 10.10.01.08 library that image links
# (the lib/ticlang/m33f/ set, the Wi-Fi/BLE stacks, driverlib, FWU and the
# ticlang runtime) is built Tag_ABI_VFP_args: VFP registers, Tag_FP_arch:
# FPv5/FP-D16, so a soft-float build of these sources could never link against
# them.  The FPU is enabled by the ticlang _c_int00 (CPACR CP10/CP11) before
# main(); the FreeRTOS ARM_CM33_NTZ port saves s16-s31 on context switch.
set(CC3501E_FPU_FLAGS -mcpu=cortex-m33 -mthumb -mfpu=fpv5-sp-d16 -mfloat-abi=hard)
target_compile_options(cc3501e-bridge PRIVATE
    ${CC3501E_FPU_FLAGS}
    -ffunction-sections -fdata-sections
    -Wall -Wextra -Wshadow -Wpedantic)
target_link_options(cc3501e-bridge PRIVATE
    ${CC3501E_FPU_FLAGS}
    -Wl,--gc-sections -nostartfiles)

if(CC3501E_HAL_BACKEND STREQUAL "ti")
    target_link_libraries(cc3501e-bridge PRIVATE simplelink_cc33xx)
    set(_bin ${CMAKE_BINARY_DIR}/cc3501e-bridge)
    add_custom_command(TARGET cc3501e-bridge POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O ihex   ${_bin} ${_bin}.hex
        COMMAND ${CMAKE_OBJCOPY} -O binary ${_bin} ${_bin}.bin
        BYPRODUCTS ${_bin}.hex ${_bin}.bin)
endif()
