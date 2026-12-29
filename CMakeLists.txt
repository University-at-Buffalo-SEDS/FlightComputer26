cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME FlightComputer26)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)
# Simulator-only clock-error probe (never in release images): records a
# (board microseconds, network microseconds) pair each telemetry loop.
option(TELEMETRY_TIMESYNC_PROBE "Simulator-only time sync error probe" OFF)
if(TELEMETRY_TIMESYNC_PROBE)
    add_compile_definitions(TELEMETRY_TIMESYNC_PROBE=1)
endif()
option(SEDS_FIRMWARE_SIM_TEST "Enable simulator-only network observability" OFF)
if(SEDS_FIRMWARE_SIM_TEST)
    add_compile_definitions(SEDS_FIRMWARE_SIM_TEST=1)
endif()

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})
# Simulator builds only: a "never flash" marker string that build.py looks for
# before it flashes or packages an image (flight images carry nothing extra).
if(SEDS_FIRMWARE_SIM_TEST)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE Core/Src/sim_image_marker.c)
    target_link_options(${CMAKE_PROJECT_NAME} PRIVATE -Wl,--undefined=seds_sim_test_image_marker)
endif()
target_sources(${CMAKE_PROJECT_NAME} PRIVATE Core/Src/fc_monitor_bench.c)
include(cmake/packet_store.cmake)
option(SEDSNET_COMPACT_PACKET_STORE "Use bounded SEDSnet packet stores" ON)
include(cmake/tlsf_allocator.cmake)
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE
    -T "${CMAKE_SOURCE_DIR}/STM32H523xx_FLASH.ld")

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)
# Use the scheduler's built-in idle wait; peripheral clocks stay running.
# The Cortex-M4 assembly does not include tx_user.h, so set this on ThreadX.
target_compile_definitions(ThreadX PRIVATE TX_ENABLE_WFI)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# The SD pipeline needs the on-board logger (ONBOARD_SD, defined below; the
# build script always passes it). Without it, a stub keeps the producers'
# entry points and health counters.
if(DEFINED ONBOARD_SD AND NOT ONBOARD_SD)
    set(FC_SD_PIPELINE_SOURCE ${CMAKE_SOURCE_DIR}/Core/Src/sdpipeline_off.c)
else()
    set(FC_SD_PIPELINE_SOURCE ${CMAKE_SOURCE_DIR}/Core/Src/sdpipeline.c)
endif()

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here

    ${CMAKE_SOURCE_DIR}/Core/Src/main.c
    ${CMAKE_SOURCE_DIR}/Core/Src/board_rcc_periph.c
    ${CMAKE_SOURCE_DIR}/Core/Src/barometer.c
    ${CMAKE_SOURCE_DIR}/Core/Src/baro_reference.c
    ${CMAKE_SOURCE_DIR}/Core/Src/gyroscope.c
    ${CMAKE_SOURCE_DIR}/Core/Src/accelerometer.c
    ${CMAKE_SOURCE_DIR}/Core/Src/sensor_dma.c
    ${CMAKE_SOURCE_DIR}/Core/Src/sensor_thread.c
    ${CMAKE_SOURCE_DIR}/Core/Src/estimator_thread.c
    ${CMAKE_SOURCE_DIR}/Core/Src/ground_test.c
    ${CMAKE_SOURCE_DIR}/Core/Src/ground_test_thrust.c
    ${CMAKE_SOURCE_DIR}/Core/Src/kalman.c
    ${CMAKE_SOURCE_DIR}/Core/Src/control_thread.c
    ${CMAKE_SOURCE_DIR}/Core/Src/thread_comm.c
    ${CMAKE_SOURCE_DIR}/Core/Src/rud_detect.c
    ${CMAKE_SOURCE_DIR}/Core/Src/sensor_plausibility.c
    ${CMAKE_SOURCE_DIR}/Core/Src/deploy_backup.c
    ${CMAKE_SOURCE_DIR}/Core/Src/resume_check.c
    ${CMAKE_SOURCE_DIR}/Core/Src/cold_boot_rule.c
    ${CMAKE_SOURCE_DIR}/Core/Src/cold_ref_record.c
    ${CMAKE_SOURCE_DIR}/Core/Src/cold_ref.c
    ${CMAKE_SOURCE_DIR}/Core/Src/fc_recovery_owner.c
    ${CMAKE_SOURCE_DIR}/Core/Src/deployment_pulse.c
    ${CMAKE_SOURCE_DIR}/Core/Src/can_bus.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/can_tx_queue.c
    ${CMAKE_SOURCE_DIR}/Core/Src/fchooks.c
    ${CMAKE_SOURCE_DIR}/Core/Src/abort_unwind.c
    ${CMAKE_SOURCE_DIR}/Core/Src/panic_match.c
    ${CMAKE_SOURCE_DIR}/Core/Src/resilient_storage.c
    # Local durable state and recovery ownership do not depend on networking.
    ${CMAKE_SOURCE_DIR}/Core/Src/flight_state_cache.c
    ${CMAKE_SOURCE_DIR}/Core/Src/persistent_store.c
    ${CMAKE_SOURCE_DIR}/Core/Src/board_commissioning.c
    ${FC_SD_PIPELINE_SOURCE}

    ${CMAKE_SOURCE_DIR}/Drivers/CMSIS/DSP/Source/FastMathFunctions/arm_atan2_f32.c
    ${CMAKE_SOURCE_DIR}/Drivers/CMSIS/DSP/Source/FastMathFunctions/arm_cos_f32.c
    ${CMAKE_SOURCE_DIR}/Drivers/CMSIS/DSP/Source/FastMathFunctions/arm_sin_f32.c
    ${CMAKE_SOURCE_DIR}/Drivers/CMSIS/DSP/Source/CommonTables/arm_common_tables.c
    ${CMAKE_SOURCE_DIR}/Drivers/CMSIS/DSP/Source/MatrixFunctions/arm_mat_cholesky_f32.c
    ${CMAKE_SOURCE_DIR}/Drivers/CMSIS/DSP/Source/MatrixFunctions/arm_mat_trans_f32.c
    ${CMAKE_SOURCE_DIR}/Drivers/CMSIS/DSP/Source/MatrixFunctions/arm_mat_mult_f32.c
    ${CMAKE_SOURCE_DIR}/Drivers/CMSIS/DSP/Source/MatrixFunctions/arm_mat_add_f32.c
    ${CMAKE_SOURCE_DIR}/Drivers/CMSIS/DSP/Source/MatrixFunctions/arm_mat_sub_f32.c
    ${CMAKE_SOURCE_DIR}/Drivers/CMSIS/DSP/Source/MatrixFunctions/arm_mat_inverse_f32.c
    ${CMAKE_SOURCE_DIR}/Drivers/CMSIS/DSP/Source/MatrixFunctions/arm_mat_scale_f32.c
    ${CMAKE_SOURCE_DIR}/Drivers/CMSIS/DSP/Source/MatrixFunctions/arm_mat_vec_mult_f32.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_SOURCE_DIR}/Drivers/CMSIS/DSP/Include
    ${CMAKE_SOURCE_DIR}/Core/Test
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# SD format block firmware= field (informational only, never used for
# acceptance). Only sdpipeline.c sees it, so a new commit rebuilds one file.
execute_process(COMMAND git rev-parse --short=12 HEAD
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    OUTPUT_VARIABLE FC_FIRMWARE_REV OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET RESULT_VARIABLE FC_FIRMWARE_REV_RESULT)
if(NOT FC_FIRMWARE_REV_RESULT EQUAL 0 OR NOT FC_FIRMWARE_REV MATCHES "^[0-9a-f]+$")
    set(FC_FIRMWARE_REV "unknown")
endif()
set_property(SOURCE ${CMAKE_SOURCE_DIR}/Core/Src/sdpipeline.c APPEND PROPERTY
    COMPILE_DEFINITIONS FC_FIRMWARE_REV="${FC_FIRMWARE_REV}")
message(STATUS "SD firmware revision:   ${FC_FIRMWARE_REV}")

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

# Telemetry library

# Option defaults to ON
option(ENABLE_TELEMETRY "Enable the telemetry subsystem" OFF)

# Print its state for debugging
message(STATUS "Telemetry enabled:      ${ENABLE_TELEMETRY}")

if (ENABLE_TELEMETRY)
    # Define or undefine the macro globally
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE TELEMETRY_ENABLED)

    set(SEDSNET_DEVICE_IDENTIFIER "FC" CACHE STRING "" FORCE)
    # Match the CAN-connected avionics peers. Eight bytes forced SEDSNet v4
    # discovery/control packets into bursts that could fill the H5's fixed
    # three-entry FDCAN TX FIFO before any peer made progress.
    set(SEDSNET_MAX_STACK_PAYLOAD "128" CACHE STRING "" FORCE)
    set(SEDSNET_MAX_QUEUE_BUDGET "8192" CACHE STRING
        "Bound transient network storage during multi-board discovery" FORCE)
    set(SEDSNET_MAX_RECENT_RX_IDS "16" CACHE STRING "" FORCE)
    # SEDSnet 10 per-source anti-replay window for a leaf board's sources
    # (256: about 32 frames/s per source for 6 s, 72 B per source).
    set(SEDSNET_ENV_RX_REPLAY_WINDOW "256" CACHE STRING "" FORCE)
    set(SEDSNET_ENV_STARTING_QUEUE_SIZE "512" CACHE STRING "" FORCE)
    set(SEDSNET_ENV_QUEUE_GROW_STEP "1.25" CACHE STRING "" FORCE)
    # Radio startup ACK measured at 2.820 s, beyond the default retry window.
    # Keep 200 ms resend timing and existing bounded pending/queue capacities.
    set(SEDSNET_ENV_RELIABLE_MAX_RETRIES "24" CACHE STRING
        "Allow bounded radio startup receipt latency" FORCE)
    set(SEDSNET_ENV_PAYLOAD_COMPRESS_THRESHOLD "30" CACHE STRING "" FORCE)
    set(SEDSNET_TARGET "thumbv8m.main-none-eabihf" CACHE STRING "" FORCE)
    # SEDSnet compresses only at zstd level 1, without long-distance matching
    # or a target block size. Let the SDK leave that unreachable zstd code out;
    # frames are byte-identical. SDKs older than 6.0.2 ignore the setting.
    set(SEDSNET_ZSTD_LEAN ON CACHE BOOL
        "Omit zstd LDM/target-block-size code SEDSnet never uses" FORCE)
    # The release link uses -flto: the SDK compiles zstd as fat LTO objects
    # with this firmware's GCC, so the link optimises zstd with its callers;
    # frames are unchanged. SDKs older than 6.0.2 ignore the setting.
    set(SEDSNET_ZSTD_LTO ON CACHE BOOL
        "Compile SEDSnet's zstd for the firmware's LTO link" FORCE)
    # SEDSnet 11 delta batching stays off on this board: the SDK is built
    # without it and the runtime tuning sets batch_max_delay_ms = 0, so every
    # frame leaves at once, as with SEDSnet 10.
    set(SEDSNET_BATCH_DELTA OFF CACHE BOOL "Keep SEDSnet delta batching out" FORCE)
    set(SEDSNET_BATCH_ZSTD OFF CACHE BOOL "Keep SEDSnet zstd batches out" FORCE)
    # zstd payload decoding. SEDSnet's decoder context is about 31 KB of RAM,
    # which the H523 does not have, so this FC neither decodes zstd nor
    # advertises SEDSnet's PAYLOAD_COMPRESSION capability, and peers send it
    # plain payloads. A board with the RAM (the 64 MB FC) sets this ON: the
    # decoder is linked and telemetry.c reserves its context at start-up.
    option(FC_ZSTD_DECODE
        "Decode zstd SEDSnet payloads and advertise it (needs ~31 KB of SEDSnet heap)" OFF)
    message(STATUS "zstd payload decoding:  ${FC_ZSTD_DECODE}")
    # SEDSnet advertises zstd decoding only once seds_init_zstd_workspace has
    # reserved a decoder context (its honest link capabilities); without this
    # an embedded SEDSnet always advertises it.
    set(SEDSNET_ZSTD_WORKSPACE ON CACHE BOOL
        "zstd contexts from SEDSnet's allocator; decode advertised only when reserved" FORCE)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
        FC_ZSTD_DECODE=$<BOOL:${FC_ZSTD_DECODE}>)
    if (NOT FC_ZSTD_DECODE)
        target_sources(${PROJECT_NAME} PRIVATE
            ${CMAKE_SOURCE_DIR}/Core/Src/zstd_decode_stub.c)
    endif()

    target_sources(${PROJECT_NAME} PRIVATE
        ${CMAKE_SOURCE_DIR}/Core/Src/telemetry.c
        ${CMAKE_SOURCE_DIR}/Core/Src/zstd_compress_stub.c
        ${CMAKE_SOURCE_DIR}/Core/Src/board_crc32.c
        ${CMAKE_SOURCE_DIR}/Core/Src/telemetry_rate.c
        ${CMAKE_SOURCE_DIR}/Core/Src/av_bay_underglow.c
        ${CMAKE_SOURCE_DIR}/Core/Src/flight_buzzer.c
        ${CMAKE_SOURCE_DIR}/Core/Src/pad_compact.c
    )

    include(cmake/sedsnet_fetch.cmake)
endif()


# Flight Computer options

option(TELEMETRY_COMPAT "Byte payload compatibility"    ON)
option(EXTERNAL_GPS     "GPS board availability"        ON)
option(ONBOARD_SD       "On-board logger storage"       ON)
option(ENABLE_BOARD_WATCHDOG "Board-owned hardware watchdog and FC flight recovery" ON)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    Core/Src/board_watchdog.c Core/Src/fc_watchdog_recovery.c)
if(ENABLE_TELEMETRY)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${CMAKE_SOURCE_DIR}/Core/Src/board_health.c)
endif()
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    BOARD_WATCHDOG_ENABLE=$<BOOL:${ENABLE_BOARD_WATCHDOG}>)

option(CUSTOM_FLAGS     "User-defined flags"            ON)
option(FC_BENCH         "Project-wide benchmark"        OFF)
option(MANUAL_CONFIRM   "Request confirm critical cmd"  OFF)
option(SENSOR_TESTS     "Synchronous sensor tests"      OFF)
option(USB_ENUM         "Assume USB for IO functions"   OFF)
if(NOT USB_ENUM)
    set_source_files_properties(third_party/tlsf/tlsf.c PROPERTIES
        COMPILE_DEFINITIONS TLSF_NO_STDIO)
endif()
option(DEBUG_MATH       "Report failures of math fns"   OFF)
option(IGNORE_STATES    "Disable recovery state checks" OFF)
option(SWAP_CONFIG      "Use simulation user config"    OFF)
option(EXPORT_SPINLOCK  "Use spinlock in hooked libs"   OFF)
if(ENABLE_TELEMETRY AND EXPORT_SPINLOCK)
    message(FATAL_ERROR "Telemetry requires the recursive ThreadX mutex. EXPORT_SPINLOCK is unsupported with ENABLE_TELEMETRY=ON; set EXPORT_SPINLOCK=OFF (default), or disable telemetry for legacy non-telemetry experiments.")
endif()

option(ALLOC_TEST       "Test exported allocator."      OFF)
option(TEST_DESCENT     "Start at Apogee."              OFF)
# Integrated ground test (GroundStation26 docs/integrated-ground-test.md):
# replays SD-card CSVs into the estimator after a real Launch on the stand.
# Never ON in a flight image; ground_test.h compiles every hook out when OFF.
option(INTEGRATED_GROUND_TEST "Ground-test CSV replay image" OFF)

option(FAKESTATION      "Emulate GS commands."          OFF)
if(FAKESTATION AND NOT ENABLE_TELEMETRY)
    message(FATAL_ERROR
        "FAKESTATION requires ENABLE_TELEMETRY=ON and the real SDK packet ABI. "
        "For SDK-free hardware/sensor Debug builds, leave FAKESTATION=OFF. "
        "This legacy fixture does not grant trusted GS command authority.")
endif()

message(STATUS "Command compatibility:  ${TELEMETRY_COMPAT}")
message(STATUS "External GPS:           ${EXTERNAL_GPS}")
message(STATUS "SD card:                ${ONBOARD_SD}")
message(STATUS "Custom flags:           ${CUSTOM_FLAGS}")
message(STATUS "Benchmarks:             ${FC_BENCH}")
message(STATUS "Manual confirms:        ${MANUAL_CONFIRM}")
message(STATUS "Sensor tests:           ${SENSOR_TESTS}")
message(STATUS "USB enumeration:        ${USB_ENUM}")
message(STATUS "Math debugging:         ${DEBUG_MATH}")
message(STATUS "Ignore states:          ${IGNORE_STATES}")
message(STATUS "Simulator instrumentation: ${SEDS_FIRMWARE_SIM_TEST}")
message(STATUS "Simulation user config:    ${SWAP_CONFIG}")
message(STATUS "Export spinlock:        ${EXPORT_SPINLOCK}")
message(STATUS "Test allocator:         ${ALLOC_TEST}")
message(STATUS "Start at Apogee:        ${TEST_DESCENT}")
message(STATUS "Integrated ground test: ${INTEGRATED_GROUND_TEST}")
message(STATUS "Emulate GS commands:    ${FAKESTATION}")

if (TELEMETRY_COMPAT)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE TELEMETRY_CMD_COMPAT)
endif()

if (MANUAL_CONFIRM)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE USER_CONFIRMATION)
endif()

if (EXTERNAL_GPS)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE GPS_AVAILABLE)
endif()

if (ONBOARD_SD)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE SD_AVAILABLE)
endif()

if (FC_BENCH)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE FC_BENCHMARK)
endif()

if (SENSOR_TESTS)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE TEST_SENSORS)
    target_sources(${PROJECT_NAME} PRIVATE
        ${CMAKE_SOURCE_DIR}/Core/Test/sensors.c
    )
endif()

if (USB_ENUM)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE USB_ENUMERATES)
endif()

if (DEBUG_MATH)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE MATH_FN_DEBUG)
    target_sources(${PROJECT_NAME} PRIVATE
        ${CMAKE_SOURCE_DIR}/Core/Test/kalmanpill.c
    )
endif()

if (IGNORE_STATES)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE LUNATIC_STATE)
endif()

if (SWAP_CONFIG)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE SIMULATION_CONFIG)
endif()

if (EXPORT_SPINLOCK)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE EXPORT_SPINLOCK)
endif()

if (ALLOC_TEST)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE TEST_ALLOC)
endif()

if (INTEGRATED_GROUND_TEST)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE FC_GROUND_TEST=1)
endif()

# SD transfer service v2 on SEDSnet P2P port 4511 (GS/RRLS fetch the card
# after landing; GroundStation26 docs/backend/sd-transfer.md). Flight and
# ground-test images. Needs telemetry, the SD logger and the TLSF heap (it
# borrows its block, read handle and transfer workspace there while a station
# session exists). SHA-256 for the HASH answer is LaunchCore's
# (cmake/launchcore_stm32.cmake). In the ground-test image it shares the SD
# thread with the IGT CSV replay and also lists /IGT read-only (directory 1).
option(FC_SD_SERVICE "Serve SD log files over SEDSnet P2P port 4511" ON)
set(FC_SD_SERVICE_ACTIVE OFF)
if (FC_SD_SERVICE AND ENABLE_TELEMETRY AND ONBOARD_SD AND TELEMETRY_USE_TLSF)
    message(STATUS "SD read service:        ON (P2P port 4511, transfer v2)")
    set(FC_SD_SERVICE_ACTIVE ON)
    # 64 SDX token contexts and 512-byte DATA messages keep the borrowed
    # workspace near 4.7 KiB; the radio uses ~460-byte messages anyway.
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE FC_SD_SERVICE=1
        SDX_CTX_ENTRIES=64U SD_XFER_MSG_MAX=512U)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        ${CMAKE_SOURCE_DIR}/Core/Src/sd_file_stream.c
        ${CMAKE_SOURCE_DIR}/Core/Src/sd_xfer.c
        ${CMAKE_SOURCE_DIR}/Core/Src/sd_xfer_codec.c)
else()
    message(STATUS "SD read service:        OFF")
endif()

if (TEST_DESCENT)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE DESCENT_TEST)
endif()

if (FAKESTATION)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE FAKESTATION)
    target_sources(${PROJECT_NAME} PRIVATE
        ${CMAKE_SOURCE_DIR}/Core/Src/telemetry.c
        ${CMAKE_SOURCE_DIR}/Core/Test/fakestation.c
    )
endif()

if (CUSTOM_FLAGS)
    set(FC_COMMON   "-mcpu=cortex-m33" "-mfpu=fpv4-sp-d16" "-mfloat-abi=hard")

    set(COMP_DEBUG    "-Og" "-g")
    # The H523 application partition is intentionally tight once LaunchCore's
    # metadata/recovery area is reserved. GCC 13's -Oz keeps the same release
    # semantics as -Os while preferring the smaller form when size and speed
    # trade off, leaving margin for pinned networking-library updates.
    set(COMP_RELEASE  "-Oz" "-fno-partial-inlining" "-flto" "-ffast-math" "-DNDEBUG" "-g0")

    set(LINK_DEBUG    )
    # Group input sections by required alignment to avoid padding waste in
    # the tight application partition; retain every section's alignment.
    set(LINK_RELEASE  "-flto" "-fno-partial-inlining" "-flto-partition=one" "-Wl,--sort-section=alignment")

    # Include vendor C objects in release link-time optimization as well as
    # application C. Keep this outside CubeMX-generated files so regeneration
    # preserves the setting. Debug builds retain their normal code generation.
    foreach(FC_VENDOR_TARGET STM32_Drivers FileX ThreadX)
        target_compile_options(${FC_VENDOR_TARGET} PRIVATE
            $<$<AND:$<CONFIG:Release>,$<COMPILE_LANGUAGE:C>>:-flto;-fno-partial-inlining>)
    endforeach()

    target_compile_options(${CMAKE_PROJECT_NAME} PRIVATE
        ${FC_COMMON}
        $<$<CONFIG:Debug>:${COMP_DEBUG}>
        $<$<CONFIG:Release>:${COMP_RELEASE}>
    )

    target_link_options(${CMAKE_PROJECT_NAME} PRIVATE
        ${FC_COMMON}
        $<$<CONFIG:Debug>:${LINK_DEBUG}>
        $<$<CONFIG:Release>:${LINK_RELEASE}>
    )

    # Newlib is compiled without LTO; we must preserve this for syscall
    # wrappers that CubeMX generated.
    set_source_files_properties(${CMAKE_SOURCE_DIR}/Core/Src/syscalls.c
                                PROPERTIES COMPILE_OPTIONS "-fno-lto")
endif()

set(LAUNCHCORE_DEVICE_DEFINE STM32H523xx)
set(LAUNCHCORE_CMSIS_DEVICE_DIR "${CMAKE_SOURCE_DIR}/Drivers/CMSIS/Device/ST/STM32H5xx/Include")
set(LAUNCHCORE_HAL_INCLUDE_DIR "${CMAKE_SOURCE_DIR}/Drivers/STM32H5xx_HAL_Driver/Inc")
set(LAUNCHCORE_SYSTEM_SOURCE "${CMAKE_SOURCE_DIR}/Core/Src/system_stm32h5xx.c")
set(LAUNCHCORE_STARTUP_SOURCE "${CMAKE_SOURCE_DIR}/startup_stm32h523xx.s")
set(LAUNCHCORE_FLASH_SOURCES
    "${CMAKE_SOURCE_DIR}/Drivers/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal_icache.c"
    "${CMAKE_SOURCE_DIR}/Drivers/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal_flash.c"
    "${CMAKE_SOURCE_DIR}/Drivers/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal_flash_ex.c"
    "${CMAKE_SOURCE_DIR}/Drivers/STM32H5xx_HAL_Driver/Src/stm32h5xx_hal_hash.c")
# The bootloader hashes images with LaunchCore's STM32 HASH-peripheral SHA-256
# (sha256_stm32_hal.c) instead of the software sha256.c. It is single-threaded,
# so the backend's default no-op lock hooks apply.
set(LAUNCHCORE_HARDWARE_SHA256 ON)
# The H523 vector table has 149 entries; VTOR needs it 0x400-aligned, so the
# LaunchCore image header is 0x400 bytes.
set(LAUNCHCORE_APP_SLOT_BASE 0x08004000)
set(LAUNCHCORE_APP_VECTOR_TABLE 0x08004400)
set(LAUNCHCORE_METADATA0_BASE 0x08078000)
math(EXPR FLIGHT_APP_VECTOR_OFFSET
    "${LAUNCHCORE_APP_VECTOR_TABLE} - 0x08000000"
    OUTPUT_FORMAT HEXADECIMAL)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    VECT_TAB_OFFSET=${FLIGHT_APP_VECTOR_OFFSET}U
    HAL_HASH_MODULE_ENABLED)
target_compile_definitions(STM32_Drivers PRIVATE
    VECT_TAB_OFFSET=${FLIGHT_APP_VECTOR_OFFSET}U)
include(cmake/launchcore_stm32.cmake)

# Low-rate internal die temperature; no separate telemetry stream.
target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${CMAKE_SOURCE_DIR}/Core/Src/board_temperature.c)

# Read-only application state query; reset/recovery is explicitly unsupported
# until an actual board control-owner adapter is qualified.
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_SOURCE_DIR}/Core/Src/board_recovery_query.c
    ${CMAKE_SOURCE_DIR}/Core/Src/board_recovery_wire.c
    ${CMAKE_SOURCE_DIR}/Core/Src/board_recovery_boot.c
    ${CMAKE_SOURCE_DIR}/Core/Src/board_recovery_floor.c
    "$<$<BOOL:${ENABLE_TELEMETRY}>:${CMAKE_SOURCE_DIR}/Core/Src/board_recovery_transport.c>")

# Simulator-only probe (TELEMETRY_TIMESYNC_PROBE): probe names for the ThreadX
# tick and the SysTick current value on the firmware image only, read at the
# simulator's paused checkpoints together with the (board, network) pair.
if(TELEMETRY_TIMESYNC_PROBE)
    target_link_options(${CMAKE_PROJECT_NAME} PRIVATE
        "-Wl,--defsym=g_telemetry_timesync_probe_tick=_tx_timer_system_clock"
        "-Wl,--defsym=g_telemetry_timesync_probe_systick_val=0xE000E018")
endif()
