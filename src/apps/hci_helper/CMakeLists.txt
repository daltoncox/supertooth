# Privileged helper for Active Info Collection (see hci_backend.h): runs
# the HCI queries when the app itself lacks CAP_NET_RAW, started via pkexec
# or carrying file capabilities. Links only the HCI library.
add_executable(supertooth-hci-helper supertooth_hci_helper.c)
target_link_libraries(supertooth-hci-helper PRIVATE supertooth_hci)

include(GNUInstallDirs)
install(TARGETS supertooth-hci-helper
    RUNTIME DESTINATION ${CMAKE_INSTALL_LIBEXECDIR}/supertooth)
