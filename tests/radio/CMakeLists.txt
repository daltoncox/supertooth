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
