# Privileged helper for the BirriaSDR backend (see radio_helper_proto.h):
# unbinds the MT7921AU dongle's Wi-Fi/Bluetooth drivers for a session and
# binds them again afterwards (also when the session dies). Started via
# pkexec. Links only the small sysfs library.
add_executable(supertooth-radio-helper supertooth_radio_helper.c)
target_link_libraries(supertooth-radio-helper PRIVATE supertooth_birria_sysfs)

include(GNUInstallDirs)
install(TARGETS supertooth-radio-helper
    RUNTIME DESTINATION ${CMAKE_INSTALL_LIBEXECDIR}/supertooth)
