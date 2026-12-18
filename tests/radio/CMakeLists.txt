# Radio backend tests.
#
# Tests that need physical hardware skip gracefully (return 0) when no
# device is attached, so they remain safe to run in CI.

supertooth_add_test(test_radio_devices)
supertooth_add_test(test_wav_io)
supertooth_add_test(test_file_device)
supertooth_add_test(test_gain_spec)
supertooth_add_test(test_dispatcher_backpressure)
supertooth_add_test(test_reader_view)

# BirriaSDR: pure stream/gain/rate logic (every configuration), and the
# sysfs takeover + radio helper against a fake tree (Linux; the helper part
# only when -DENABLE_BIRRIASDR=ON builds it).
supertooth_add_test(test_birria_stream)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    if(TARGET supertooth-radio-helper)
        supertooth_add_test(test_birria_sysfs LIBS supertooth_birria_sysfs
            DEFINES RADIO_HELPER_PATH="$<TARGET_FILE:supertooth-radio-helper>")
        add_dependencies(test_birria_sysfs supertooth-radio-helper)
    else()
        supertooth_add_test(test_birria_sysfs LIBS supertooth_birria_sysfs)
    endif()
endif()
