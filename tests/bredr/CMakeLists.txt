# BR/EDR tests.
#
# Each test is a small executable that returns 0 on success and non-zero
# on failure. They are registered with ctest via add_test() so the whole
# suite can be run with `ctest` (or `ctest --output-on-failure`).

add_executable(test_fec_2_3
    test_fec_2_3.c
)

target_link_libraries(test_fec_2_3
    supertooth_core
)

add_test(NAME test_fec_2_3 COMMAND test_fec_2_3)

add_executable(test_crc
    test_crc.c
)

target_link_libraries(test_crc
    supertooth_core
)

add_test(NAME test_crc COMMAND test_crc)

add_executable(test_recovery
    test_recovery.c
)

target_link_libraries(test_recovery
    supertooth_core
)

add_test(NAME test_recovery COMMAND test_recovery)

add_executable(test_capture_151FC475
    test_capture_151FC475.c
)

target_link_libraries(test_capture_151FC475
    supertooth_core
)

add_test(NAME test_capture_151FC475 COMMAND test_capture_151FC475)

add_executable(test_replay_frame_dump test_replay_frame_dump.c)
target_link_libraries(test_replay_frame_dump PRIVATE supertooth_core)
add_test(NAME test_replay_frame_dump COMMAND test_replay_frame_dump)

add_executable(test_drift_confirm
    test_drift_confirm.c
)

target_link_libraries(test_drift_confirm
    supertooth_core
)

add_test(NAME test_drift_confirm COMMAND test_drift_confirm)

add_executable(test_bredr_bitstream_decoder
    test_bredr_bitstream_decoder.c
)

target_link_libraries(test_bredr_bitstream_decoder
    supertooth_core
)

add_test(NAME test_bredr_bitstream_decoder COMMAND test_bredr_bitstream_decoder)

add_executable(test_bredr_registry
    test_bredr_registry.c
)

target_link_libraries(test_bredr_registry
    supertooth_core
)

add_test(NAME test_bredr_registry COMMAND test_bredr_registry)
