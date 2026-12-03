enable_testing()
add_executable(host_test main.cc)
add_executable(host_test_fpu main.cc)

find_package(Threads REQUIRED)

set(CMAKE_BUILD_TYPE "Debug") # Now that we've identified we're running tests, revert to an actual build config.

add_compile_options(
    -Wall                # Include all warnings.
    -Wno-format          # int != int32_t as far as the compiler is concerned because gcc has int32_t as long int
    -Wno-unused-function # we have some for the docs that aren't called
    -Wno-maybe-uninitialized
    -ftrapv # Trap on signed integer overflow (undefined behavior).
)

# Test: Pull in google test library
add_library(libgtest SHARED IMPORTED)
set_target_properties(libgtest PROPERTIES IMPORTED_LOCATION ${CMAKE_SOURCE_DIR}/../../modules/googletest/build/lib/libgtest.so)
target_link_libraries(host_test PRIVATE libgtest Threads::Threads)
target_link_libraries(host_test_fpu PRIVATE libgtest Threads::Threads)
target_compile_definitions(host_test_fpu PRIVATE HAS_FPU)
# Dictionary size per processor: RP2040 (no FPU) 400, ESP32 (FPU) 200.
target_compile_definitions(host_test PRIVATE AIRCRAFT_DICTIONARY_MAX_NUM_AIRCRAFT=400)
target_compile_definitions(host_test PRIVATE SWARM_RECORDING)
target_compile_definitions(host_test_fpu PRIVATE SWARM_RECORDING)
# The second test binary also runs the geo math with the multiply the RP2040 (Cortex-M0+) uses.
target_compile_definitions(host_test_fpu PRIVATE GEO_UTILS_SPLIT_MULTIPLY)
target_compile_definitions(host_test PRIVATE SETTINGS_BLOBS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/settings_blobs")
target_compile_definitions(host_test_fpu PRIVATE SETTINGS_BLOBS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/settings_blobs")
# Swarm report bodies as main sent them before the protocol registry (cases A-F).
target_compile_definitions(host_test PRIVATE SWARM_BODIES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/swarm_bodies")
target_compile_definitions(host_test_fpu PRIVATE SWARM_BODIES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/swarm_bodies")
# ADSBee Beast extensions (2026-11-06) golden vectors (readsbee_vectors/readsbee_proto.py checks and regenerates them).
foreach(_test_tgt IN ITEMS host_test host_test_fpu)
    target_compile_definitions(${_test_tgt} PRIVATE READSBEE_VECTORS_JSON="${CMAKE_CURRENT_SOURCE_DIR}/readsbee_vectors/vectors.json")
endforeach()
# MAVLink send helpers need the firmware's comms_manager; tests only exercise message packing.
target_compile_definitions(host_test PRIVATE MAVLINK_NO_CONVENIENCE_FUNCTIONS)
target_compile_definitions(host_test_fpu PRIVATE MAVLINK_NO_CONVENIENCE_FUNCTIONS)

add_subdirectory(${ADSBEE_COMMON_DIR} ${CMAKE_BINARY_DIR}/adsbee_common)
add_subdirectory(${CMAKE_SOURCE_DIR}/bootloader ${CMAKE_BINARY_DIR}/bootloader)
add_subdirectory(${CMAKE_SOURCE_DIR}/application ${CMAKE_BINARY_DIR}/application)

foreach(_test_tgt IN ITEMS host_test host_test_fpu)
    target_sources(${_test_tgt} PRIVATE
        ${ADSBEE_MODULES_DIR}/cppAT/src/cpp_at.cc
        ${ADSBEE_MODULES_DIR}/cppAT/test/test_cpp_at.cc
        hal.cc
        main.cc
        settings.cc
        # test_ads_b_decoder.cc
        test_aircraft_dictionary_contact_modes.cc
        test_aircraft_dictionary_corrections.cc
        test_aircraft_dictionary_mode_s.cc
        test_aircraft_dictionary_air_ground.cc
        test_aircraft_dictionary_allocator.cc
        test_ble_adv_watchdog.cc
        test_ble_output_status.cc
        test_ble_scan_watchdog.cc
        test_broadcast_ring.cc
        test_buffer_utils.cc
        # test_adsbee.cc
        test_composite_array.cc
        test_esp32_firmware_check.cc
        test_fault_record.cc
        test_gdl90_ble_stream.cc
        test_ble_output_buffers.cc
        test_cpu_utils.cc
        test_crc.cc
        test_mlat_time_sync.cc
        test_pps_clock.cc
        test_pps_labeling_replay.cc
        test_sync_pulse_service.cc
        test_data_structures.cc
        test_decode_utils.cc
        test_fixedmath.cc
        test_geo_utils.cc
        test_awb_positions.cc
        test_idle_session_tracker.cc
        test_ipv4_config.cc
        test_ipv6_config.cc
        test_static_ip_config.cc
        test_nasa_cpr.cc
        test_mode_s_packet_decoder.cc
        test_mode_s_single_bit_correction.cc
        test_mode_s_bit_error_correction.cc
        test_mode_s_single_bit_filter.cc
        test_nmea_parser.cc
        test_ownship.cc
        test_ubx_parser.cc
        ${CMAKE_SOURCE_DIR}/application/peripherals/gnss/ubx_parser.cc
        test_m10_diagnostics.cc
        ${CMAKE_SOURCE_DIR}/application/peripherals/gnss/ublox_max_m10_diagnostics.cc
        test_m10_telemetry.cc
        ${CMAKE_SOURCE_DIR}/application/peripherals/gnss/ublox_max_m10_telemetry.cc
        test_airgrep_gnss_frame.cc
        ${CMAKE_SOURCE_DIR}/application/peripherals/gnss/airgrep_gnss_frame.cc
        test_flarm.cc
        ${CMAKE_SOURCE_DIR}/application/peripherals/gnss/nmea_parser.cc
        test_platform.cc
        test_reporting_aircraftjson.cc
        test_reporting_asterix.cc
        test_reporting_beast.cc
        test_reporting_beast_caps.cc
        test_beast_gps_time.cc
        test_reporting_csbee.cc
        test_reporting_gdl90.cc
        test_reporting_mavlink.cc
        test_reporting_raw.cc
        test_remote_id_guard.cc
        test_settings.cc
        test_settings_hash.cc
        test_settings_release_blobs.cc
        test_spi_coprocessor.cc
        test_spi_link_gate.cc
        test_at_console_guard.cc
        test_at_console_input.cc
        test_auto_update.cc
        test_wifi_network_selector.cc
        test_feed_datagram.cc
        test_flarm_nmea.cc
        test_swarm.cc
        test_feed_send_buffer.cc
        test_feed_receiver_id.cc
        test_log_category_filter.cc
        test_log_message.cc
        test_squitter_packets.cc
        test_transponder_packet.cc
        test_uat_uplink_utils.cc
        test_websocket_frame_writer.cc
        test_unit_conversions.cc
        test_pfb_queue_thread_safety.cc
        test_mode_s_soft_demod.cc
        ${CMAKE_SOURCE_DIR}/application/mode_s_soft_demod.cc
        test_r1090_rssi.cc
        test_tl_learner.cc
        ${CMAKE_SOURCE_DIR}/application/tl_learner.cc
    )

    target_include_directories(${_test_tgt} PRIVATE
        ${ADSBEE_COMMON_DIR}
        ${ADSBEE_MODULES_DIR}/googletest
        ${ADSBEE_MODULES_DIR}/cppAT/settings # use default settings for testing
        ${ADSBEE_MODULES_DIR}/cppAT/src
        ${CMAKE_SOURCE_DIR}/application/peripherals/gnss
        ${CMAKE_SOURCE_DIR}/../esp/main/remote_id # ble_adv_watchdog.hh, ble_scan_watchdog.hh
        ${CMAKE_SOURCE_DIR}/../esp/main/mlat_sync # esp32_clock_math.hh
        ${CMAKE_SOURCE_DIR}/application/peripherals # sync_pulse_service.hh
        ${CMAKE_SOURCE_DIR}/../esp/main/ble # gdl90_ble_stream.hh, ble_output_buffers.hh
        .
        mocks
    )
endforeach()

# Shared JSON must compile for products with no FLARM include path.
add_library(aircraftjson_header_check OBJECT test_aircraftjson_header.cc)
get_target_property(json_header_includes host_test INCLUDE_DIRECTORIES)
list(FILTER json_header_includes EXCLUDE REGEX "/flarm(/|$)")
target_include_directories(aircraftjson_header_check PRIVATE ${json_header_includes})
target_compile_definitions(aircraftjson_header_check PRIVATE ON_HOST)

add_subdirectory(uat)

# Make test runnable with "make test".
add_test(NAME build_profiles COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/profiles/test_profiles.py)

include(GoogleTest)
foreach(_test_tgt IN ITEMS host_test host_test_fpu)
    add_dependencies(${_test_tgt} aircraftjson_header_check)
    gtest_discover_tests(${_test_tgt}
        TEST_PREFIX "${_test_tgt}."
        WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
        PROPERTIES
            TIMEOUT 30
            DISCOVERY_TIMEOUT 10
    )
endforeach()
# Compile both translation units with the same real host mutex layout.
add_executable(flarm_snapshot_concurrency_test test_flarm_snapshot_concurrency.cc
    ${ADSBEE_COMMON_DIR}/flarm/flarm_snapshot.cpp)
target_include_directories(flarm_snapshot_concurrency_test PRIVATE
    ${ADSBEE_COMMON_DIR}/flarm ${ADSBEE_COMMON_DIR}/utils ${ADSBEE_MODULES_DIR}/googletest/googletest/include)
target_compile_options(flarm_snapshot_concurrency_test PRIVATE
    -include ${CMAKE_CURRENT_SOURCE_DIR}/mocks/flarm_test_mutex.hh)
target_link_libraries(flarm_snapshot_concurrency_test PRIVATE libgtest Threads::Threads)
add_dependencies(host_test flarm_snapshot_concurrency_test)
add_dependencies(host_test_fpu flarm_snapshot_concurrency_test)
gtest_discover_tests(flarm_snapshot_concurrency_test TEST_PREFIX "flarm_concurrency.")
